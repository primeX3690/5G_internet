// Copyright (c) 2026 Raghavendra Pratap Singh. All rights reserved. Proprietary & confidential.
//! PRIME NTN core, Rust port of c_core/ (std; the fixed-point network needs no libm).
//! Observation/action contract must match src/ntn_engine/rl/obs.py and c_core/ntn_core.c.
pub mod weights;
#[cfg(feature = "ffi")]
pub mod ffi;
use weights::*;

pub const C_MPS: f64 = 299_792_458.0;
pub const MU: f64 = 3.986004418e14;
pub const RE: f64 = 6_371_000.0;
pub const OMEGA_E: f64 = 7.2921159e-5;
pub const MAX_DRONES: usize = 16;
pub const NF: usize = 6;
pub const OWN: usize = 10;
pub const ROW: usize = 15;
pub const POOL: usize = 25;
pub const MIN_SINR_DB: f32 = -6.0;

// ---------------------------------------------------------------- orbit / Doppler / timing
pub struct Orbit { a: f64, n: f64, phase: f64, q: [f64; 9] }

fn mat3_mul(a: &[f64; 9], b: &[f64; 9]) -> [f64; 9] {
    let mut c = [0.0; 9];
    for i in 0..3 { for j in 0..3 { c[3 * i + j] = a[3 * i] * b[j] + a[3 * i + 1] * b[3 + j] + a[3 * i + 2] * b[6 + j]; } }
    c
}
fn mat3_vec(m: &[f64; 9], v: &[f64; 3]) -> [f64; 3] {
    [m[0] * v[0] + m[1] * v[1] + m[2] * v[2], m[3] * v[0] + m[4] * v[1] + m[5] * v[2], m[6] * v[0] + m[7] * v[1] + m[8] * v[2]]
}

impl Orbit {
    pub fn new(alt_m: f64, inc_deg: f64, raan_deg: f64, phase_deg: f64) -> Self {
        let d2r = std::f64::consts::PI / 180.0;
        let (ci, si, cr, sr) = ((inc_deg * d2r).cos(), (inc_deg * d2r).sin(), (raan_deg * d2r).cos(), (raan_deg * d2r).sin());
        let rx = [1.0, 0.0, 0.0, 0.0, ci, -si, 0.0, si, ci];
        let rz = [cr, -sr, 0.0, sr, cr, 0.0, 0.0, 0.0, 1.0];
        let a = RE + alt_m;
        Orbit { a, n: (MU / (a * a * a)).sqrt(), phase: phase_deg * d2r, q: mat3_mul(&rz, &rx) }
    }
    pub fn pos_vel(&self, t: f64) -> ([f64; 3], [f64; 3]) {
        let u = self.phase + self.n * t;
        let ro = [self.a * u.cos(), self.a * u.sin(), 0.0];
        let vo = [-self.a * self.n * u.sin(), self.a * self.n * u.cos(), 0.0];
        let (re, ve) = (mat3_vec(&self.q, &ro), mat3_vec(&self.q, &vo));
        let th = OMEGA_E * t;
        let rot = [(-th).cos(), -(-th).sin(), 0.0, (-th).sin(), (-th).cos(), 0.0, 0.0, 0.0, 1.0];
        let pos = mat3_vec(&rot, &re);
        let mut vel = mat3_vec(&rot, &ve);
        vel[0] -= -OMEGA_E * pos[1];
        vel[1] -= OMEGA_E * pos[0];
        (pos, vel)
    }
}

pub fn range_rate(ue: &[f64; 3], ue_v: &[f64; 3], p: &[f64; 3], pv: &[f64; 3]) -> (f64, f64) {
    let d = [p[0] - ue[0], p[1] - ue[1], p[2] - ue[2]];
    let r = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();
    ((d[0] * (pv[0] - ue_v[0]) + d[1] * (pv[1] - ue_v[1]) + d[2] * (pv[2] - ue_v[2])) / r, r)
}
pub fn doppler_hz(fc_hz: f64, rr: f64) -> f64 { -fc_hz * rr / C_MPS }

#[derive(Debug, Clone, Copy)]
pub struct Comp { pub doppler_ue_hz: f64, pub doppler_ref_hz: f64, pub residual_hz: f64, pub delay_ue_s: f64, pub delay_ref_s: f64,
                  pub ta_ue_s: f64, pub ta_common_s: f64, pub diff_delay_s: f64 }

pub fn compensation(fc: f64, ue: &[f64; 3], p: &[f64; 3], pv: &[f64; 3], rf: &[f64; 3], feeder_s: f64) -> Comp {
    let z = [0.0; 3];
    let ((rru, du), (rrr, dr)) = (range_rate(ue, &z, p, pv), range_rate(rf, &z, p, pv));
    let (a, b) = (doppler_hz(fc, rru), doppler_hz(fc, rrr));
    Comp { doppler_ue_hz: a, doppler_ref_hz: b, residual_hz: a - b, delay_ue_s: du / C_MPS, delay_ref_s: dr / C_MPS,
           ta_ue_s: 2.0 * du / C_MPS, ta_common_s: 2.0 * feeder_s, diff_delay_s: (du - dr) / C_MPS }
}
/// Cell-specific K_offset in slots of 15 kHz SCS (= 1 ms).
pub fn k_offset_slots(max_ta_ue_s: f64) -> i32 {
    let x = max_ta_ue_s / 1e-3 - 1e-12; let k = x as i32;
    if x > k as f64 { k + 1 } else { k }
}

// ---------------------------------------------------------------- observation
#[derive(Debug, Clone, Copy, Default)]
pub struct Drone { pub sinr_raw_db: f32, pub sinr_filt_db: f32, pub feat: [f32; NF], pub online: bool }
#[derive(Debug, Clone, Copy)]
pub struct Ctx { pub serving: i32, pub prev: i32, pub since_ho_s: f32 }
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Decision { pub target: i32, pub mode: i32 }   // mode: 0 none, 1 conditional, 2 hard

fn clampf(x: f32, lo: f32, hi: f32) -> f32 { if x < lo { lo } else if x > hi { hi } else { x } }
fn normf(s: f32) -> f32 { (clampf(s, -30.0, 40.0) + 30.0) / 70.0 }

pub fn build_obs(d: &[Drone], c: &Ctx) -> (Vec<[f32; ROW]>, [f32; POOL]) {
    let n = d.len();
    let mut own = vec![[0f32; OWN]; n];
    let mut wind = 0f32;
    for (i, dr) in d.iter().enumerate() {
        let on = if dr.online { 1.0 } else { 0.0 };
        let f = &dr.feat; let dn = f[1] / 0.2;
        own[i] = [normf(dr.sinr_raw_db) * on, normf(dr.sinr_filt_db) * on, f[0] * on, f[2] * on, on,
                  if i as i32 == c.serving { 1.0 } else { 0.0 },
                  if i as i32 == c.prev && c.since_ho_s < 10.0 { 1.0 } else { 0.0 },
                  (if dn > 2.0 { 2.0 } else { dn }) * on, f[5] * on, clampf(f[3], -1.0, 1.0) * on];
        wind += f[4];
    }
    let mut ctx3 = [0f32; 3];
    if c.serving >= 0 && (c.serving as usize) < n { let s = &own[c.serving as usize]; ctx3 = [s[1], s[2], s[3]]; }
    let (g0, g1) = ((wind / n as f32) / 15.0, clampf(c.since_ho_s, 0.0, 20.0) / 20.0);
    let mut rows = vec![[0f32; ROW]; n];
    let (mut mean, mut mx) = ([0f32; OWN], own[0]);
    for o in &own { for k in 0..OWN { mean[k] += o[k]; if o[k] > mx[k] { mx[k] = o[k]; } } }
    for (i, o) in own.iter().enumerate() {
        rows[i][..OWN].copy_from_slice(o); rows[i][OWN..OWN + 3].copy_from_slice(&ctx3); rows[i][13] = g0; rows[i][14] = g1;
    }
    let mut pool = [0f32; POOL];
    for k in 0..OWN { pool[k] = mean[k] / n as f32; pool[OWN + k] = mx[k]; }
    pool[20..23].copy_from_slice(&ctx3); pool[23] = g0; pool[24] = g1;
    (rows, pool)
}

// ---------------------------------------------------------------- float network
fn dense_f(a: &[f32], w: &[&[f32]], b: &[f32], tanh: bool) -> Vec<f32> {
    (0..b.len()).map(|j| { let mut s = b[j]; for i in 0..a.len() { s += a[i] * w[i][j]; } if tanh { s.tanh() } else { s } }).collect()
}
pub fn set_act(rows: &[[f32; ROW]], pool: &[f32; POOL]) -> i32 {
    let (w0, w1): (Vec<&[f32]>, Vec<&[f32]>) = (SC_W0.iter().map(|r| &r[..]).collect(), SC_W1.iter().map(|r| &r[..]).collect());
    let (mut best, mut arg) = (-1e30f32, 0i32);
    for (i, r) in rows.iter().enumerate() {
        let h = dense_f(&dense_f(r, &w0, &SC_B0, true), &w1, &SC_B1, true);
        let mut o = SC_B2[0]; for j in 0..H1 { o += h[j] * SC_W2[j]; }
        if o > best { best = o; arg = i as i32; }
    }
    let mut hin = [0f32; ROW]; hin[..OWN].copy_from_slice(&pool[..OWN]); hin[OWN..].copy_from_slice(&pool[20..25]);
    let hw: Vec<&[f32]> = HD_W0.iter().map(|r| &r[..]).collect();
    let hh = dense_f(&hin, &hw, &HD_B0, true);
    let mut o = HD_B1[0]; for j in 0..HD { o += hh[j] * HD_W1[j]; }
    if o > best { arg = rows.len() as i32; }
    arg
}
pub fn risk_predict(f: &[f32; NF]) -> f32 {
    let x: Vec<f32> = (0..NF).map(|i| (f[i] - RISK_MU[i]) / RISK_SD[i]).collect();
    let w: Vec<&[f32]> = RISK_W1.iter().map(|r| &r[..]).collect();
    let h = dense_f(&x, &w, &RISK_B1, true);
    let mut z = RISK_B2[0]; for j in 0..RISK_H { z += h[j] * RISK_W2[j]; }
    1.0 / (1.0 + (-clampf(z, -30.0, 30.0)).exp())
}

// ---------------------------------------------------------------- fixed-point (Q12) network
fn q12f(x: f32) -> i16 { (x * 4096.0 + 0.5).floor().clamp(-32768.0, 32767.0) as i16 }
fn lut_eval(t: &[i16; 257], x: i32, lim: i32, shift: u32) -> i32 {
    if x >= lim { return t[256] as i32; }
    if x <= -lim { return t[0] as i32; }
    let (pos, ) = (x + lim, );
    let (idx, frac) = ((pos >> shift) as usize, pos & ((1 << shift) - 1));
    t[idx] as i32 + ((((t[idx + 1] as i32) - (t[idx] as i32)) * frac) >> shift)
}
fn tanh_fx(x: i32) -> i32 { lut_eval(&TANH_LUT, x, 4 * 4096, 7) }
fn sig_fx(x: i32) -> i32 { lut_eval(&SIG_LUT, x, 8 * 4096, 8) }
fn dense_fx(a: &[i16], w: &dyn Fn(usize, usize) -> i16, b: &[i16], act_tanh: bool) -> Vec<i16> {
    (0..b.len()).map(|j| {
        let mut acc = 0i32; for i in 0..a.len() { acc += ((w(i, j) as i32) * (a[i] as i32)) >> 4; }
        let z = (((acc + 128) >> 8) + b[j] as i32).clamp(-32768, 32767);
        (if act_tanh { tanh_fx(z) } else { z }) as i16
    }).collect()
}
pub fn set_logits_fx(rows: &[[f32; ROW]], pool: &[f32; POOL]) -> Vec<i32> {
    let mut lg = Vec::with_capacity(rows.len() + 1);
    for r in rows {
        let a: Vec<i16> = r.iter().map(|&x| q12f(x)).collect();
        let h1 = dense_fx(&a, &|i, j| Q_SC_W0[i][j], &Q_SC_B0, true);
        let h2 = dense_fx(&h1, &|i, j| Q_SC_W1[i][j], &Q_SC_B1, true);
        lg.push(dense_fx(&h2, &|i, _| Q_SC_W2[i], &Q_SC_B2, false)[0] as i32);
    }
    let mut hin = [0i16; ROW];
    for k in 0..OWN { hin[k] = q12f(pool[k]); } for k in 0..5 { hin[OWN + k] = q12f(pool[20 + k]); }
    let hh = dense_fx(&hin, &|i, j| Q_HD_W0[i][j], &Q_HD_B0, true);
    lg.push(dense_fx(&hh, &|i, _| Q_HD_W1[i], &Q_HD_B1, false)[0] as i32);
    lg
}
pub fn set_act_fx(rows: &[[f32; ROW]], pool: &[f32; POOL]) -> i32 {
    let lg = set_logits_fx(rows, pool); let mut arg = 0;
    for i in 1..lg.len() { if lg[i] > lg[arg] { arg = i; } }
    arg as i32
}
pub fn risk_q12_fx(f: &[f32; NF]) -> i32 {
    let x: Vec<i16> = (0..NF).map(|i| q12f((f[i] - RISK_MU[i]) / RISK_SD[i])).collect();
    let h = dense_fx(&x, &|i, j| Q_RISK_W1[i][j], &Q_RISK_B1, true);
    sig_fx(dense_fx(&h, &|i, _| Q_RISK_W2[i], &Q_RISK_B2, false)[0] as i32)
}

// ---------------------------------------------------------------- decisions
pub fn action_to_decision(a: i32, d: &[Drone], serving: i32) -> Decision {
    let n = d.len() as i32;
    if a < n { return if a != serving { Decision { target: a, mode: 1 } } else { Decision { target: -1, mode: 0 } }; }
    let (mut j, mut m) = (-1i32, -1e30f32);
    for (k, dr) in d.iter().enumerate() {
        if !dr.online || k as i32 == serving { continue; }
        if dr.sinr_filt_db > m { m = dr.sinr_filt_db; j = k as i32; }
    }
    if j >= 0 && m > MIN_SINR_DB { Decision { target: j, mode: 2 } } else { Decision { target: -1, mode: 0 } }
}
pub fn set_decide(d: &[Drone], c: &Ctx, use_fixed: bool) -> Decision {
    let (rows, pool) = build_obs(d, c);
    let a = if use_fixed { set_act_fx(&rows, &pool) } else { set_act(&rows, &pool) };
    action_to_decision(a, d, c.serving)
}
