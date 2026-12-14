// Copyright (c) 2026 Raghavendra Pratap Singh. All rights reserved. Proprietary & confidential.
//! Licensed C ABI of the Rust core (orbit Doppler). Every computing call needs a handle from `ntn_rs_open`.
use crate::Orbit;
use std::ffi::{c_char, c_int};

#[repr(C)]
struct License { customer: [u8; 64], issued: i64, expires: i64, features: u32 }

extern "C" {
    fn ntn_license_check(path: *const c_char, state: *const c_char, out: *mut License) -> c_int;
}

const FEAT_DOPPLER: u32 = 2;
const C_MPS: f64 = 299_792_458.0;

pub struct NtnRs { expires: i64 }

fn now() -> i64 {
    std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).map(|d| d.as_secs() as i64).unwrap_or(i64::MAX)
}

/// # Safety
/// `path` and `state` are NULL or NUL-terminated strings; `out` is a valid pointer.
#[no_mangle]
pub unsafe extern "C" fn ntn_rs_open(path: *const c_char, state: *const c_char, out: *mut *mut NtnRs) -> c_int {
    if out.is_null() { return -100; }
    *out = std::ptr::null_mut();
    let mut l = License { customer: [0; 64], issued: 0, expires: 0, features: 0 };
    let rc = ntn_license_check(path, state, &mut l);
    if rc != 0 { return rc; }
    if l.features & FEAT_DOPPLER == 0 { return -101; }
    *out = Box::into_raw(Box::new(NtnRs { expires: l.expires }));
    0
}

/// Doppler (Hz) and range (m) from a static UE (ECEF, m) to a circular-orbit satellite at time `t_s`.
/// # Safety
/// `h` comes from `ntn_rs_open`; `ue` points to 3 doubles; output pointers are valid.
#[no_mangle]
pub unsafe extern "C" fn ntn_rs_doppler(h: *const NtnRs, fc_hz: f64, ue: *const f64, alt_m: f64, inc_deg: f64,
                                        raan_deg: f64, phase_deg: f64, t_s: f64, doppler_hz: *mut f64,
                                        range_m: *mut f64) -> c_int {
    if h.is_null() || ue.is_null() || doppler_hz.is_null() || range_m.is_null() { return -100; }
    if now() > (*h).expires { return -5; }
    let ue = std::slice::from_raw_parts(ue, 3);
    let (p, v) = Orbit::new(alt_m, inc_deg, raan_deg, phase_deg).pos_vel(t_s);
    let d = [p[0] - ue[0], p[1] - ue[1], p[2] - ue[2]];
    let r = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();
    let rr = (d[0] * v[0] + d[1] * v[1] + d[2] * v[2]) / r;
    *doppler_hz = -fc_hz * rr / C_MPS;
    *range_m = r;
    0
}

/// # Safety
/// `h` comes from `ntn_rs_open` and is not used afterwards.
#[no_mangle]
pub unsafe extern "C" fn ntn_rs_close(h: *mut NtnRs) {
    if !h.is_null() { drop(Box::from_raw(h)); }
}
