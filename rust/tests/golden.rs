// Copyright (c) 2026 Raghavendra Pratap Singh. All rights reserved. Proprietary & confidential.
// Golden-vector test: Rust port vs Python reference (tests/golden/ntn_golden.txt).
use ntn_core::*;
use std::fs;

fn nums<T: std::str::FromStr>(s: &str) -> Vec<T> where T::Err: std::fmt::Debug { s.split_whitespace().map(|x| x.parse().unwrap()).collect() }
fn close(a: f64, b: f64, tol: f64) -> bool { (a - b).abs() <= tol * (1.0 + b.abs()) }

#[test]
fn golden() {
    let txt = fs::read_to_string("../tests/golden/ntn_golden.txt").expect("golden file");
    let (mut orb, mut comp, mut koff, mut risk, mut set, mut fl_ok, mut fl_n) = (0, 0, 0, 0, 0, 0, 0);
    for line in txt.lines() {
        let (tag, rest) = line.split_once(' ').unwrap();
        let parts: Vec<&str> = rest.split(" | ").collect();
        match tag {
            "ORBIT" => {
                let i: Vec<f64> = nums(parts[0]); let e: Vec<f64> = nums(parts[1]);
                let (p, v) = Orbit::new(i[0], i[1], i[2], i[3]).pos_vel(i[4]);
                for k in 0..3 { assert!((p[k] - e[k]).abs() < 1e-3, "pos"); assert!((v[k] - e[3 + k]).abs() < 1e-6, "vel"); }
                orb += 1;
            }
            "COMP" => {
                let i: Vec<f64> = nums(parts[0]); let e: Vec<f64> = nums(parts[1]);
                let c = compensation(i[0], &[i[1], i[2], i[3]], &[i[4], i[5], i[6]], &[i[7], i[8], i[9]], &[i[10], i[11], i[12]], i[13]);
                let g = [c.doppler_ue_hz, c.doppler_ref_hz, c.residual_hz, c.delay_ue_s, c.delay_ref_s, c.ta_ue_s, c.ta_common_s, c.diff_delay_s];
                for k in 0..8 { assert!(close(g[k], e[k], 1e-9) || (g[k] - e[k]).abs() < 1e-9, "comp[{}] {} vs {}", k, g[k], e[k]); }
                comp += 1;
            }
            "KOFF" => { let ta: f64 = parts[0].trim().parse().unwrap(); let k: i32 = parts[1].trim().parse().unwrap(); assert_eq!(k_offset_slots(ta), k); koff += 1; }
            "RISK" => {
                let f: Vec<f32> = nums(parts[0]); let e: Vec<f64> = nums(parts[1]);
                let fa: [f32; NF] = f.try_into().unwrap();
                assert!((risk_predict(&fa) as f64 - e[0]).abs() < 1e-4, "risk float");
                assert_eq!(risk_q12_fx(&fa) as i64, e[1] as i64, "risk q12 (bit-exact)");
                risk += 1;
            }
            "SET" => {
                let h: Vec<f64> = nums(parts[0]); let n = h[0] as usize;
                let c = Ctx { serving: h[1] as i32, prev: h[2] as i32, since_ho_s: h[3] as f32 };
                let dv: Vec<f32> = nums(parts[1]);
                let d: Vec<Drone> = (0..n).map(|i| { let b = i * 9; let mut f = [0f32; NF]; f.copy_from_slice(&dv[b + 2..b + 8]);
                    Drone { sinr_raw_db: dv[b], sinr_filt_db: dv[b + 1], feat: f, online: dv[b + 8] > 0.5 } }).collect();
                let (rows, pool) = build_obs(&d, &c);
                let er: Vec<f32> = nums(parts[2]); let ep: Vec<f32> = nums(parts[3]);
                for i in 0..n { for k in 0..ROW { assert!((rows[i][k] - er[i * ROW + k]).abs() < 1e-5, "rows"); } }
                for k in 0..POOL { assert!((pool[k] - ep[k]).abs() < 1e-5, "pool"); }
                let acts: Vec<i32> = nums(parts[4]); let lg: Vec<i32> = nums(parts[5]); let dec: Vec<i32> = nums(parts[6]);
                let got = set_logits_fx(&rows, &pool);
                assert_eq!(got, lg, "fixed-point logits must be bit-exact");
                assert_eq!(set_act_fx(&rows, &pool), acts[1]);
                if set_act(&rows, &pool) == acts[0] { fl_ok += 1; } fl_n += 1;
                assert_eq!(set_decide(&d, &c, false), Decision { target: dec[0], mode: dec[1] });
                assert_eq!(set_decide(&d, &c, true), Decision { target: dec[2], mode: dec[3] });
                set += 1;
            }
            _ => panic!("bad tag"),
        }
    }
    assert!(fl_ok as f64 / fl_n as f64 >= 0.98, "float action agreement {}/{}", fl_ok, fl_n);
    println!("rust golden OK: orbit {orb}, comp {comp}, koff {koff}, risk {risk}, set {set}; float agreement {fl_ok}/{fl_n}");
}
