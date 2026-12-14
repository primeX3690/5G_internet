// With --features ffi: compile the C licence checker (+ Monocypher) and link it in, so there is ONE implementation.
use std::{env, path::PathBuf, process::Command};

fn main() {
    println!("cargo:rerun-if-env-changed=NTN_PUBKEY_FILE");
    if env::var_os("CARGO_FEATURE_FFI").is_none() {
        return;
    }
    let out = PathBuf::from(env::var("OUT_DIR").unwrap());
    let c = PathBuf::from(env::var("CARGO_MANIFEST_DIR").unwrap()).join("../c_core");
    let target = env::var("TARGET").unwrap();
    let windows = target.contains("windows");
    let (cc, ar) = if target == "x86_64-pc-windows-gnu" {
        ("x86_64-w64-mingw32-gcc", "x86_64-w64-mingw32-ar")
    } else {
        ("gcc", "ar")
    };
    let pubkey = env::var("NTN_PUBKEY_FILE").map(PathBuf::from).unwrap_or_else(|_| c.join("license_pubkey.h"));
    println!("cargo:rerun-if-changed={}", pubkey.display());
    let mut objs = Vec::new();
    for src in ["license.c", "third_party/monocypher/monocypher.c", "third_party/monocypher/monocypher-ed25519.c"] {
        println!("cargo:rerun-if-changed={}", c.join(src).display());
        let obj = out.join(src.rsplit('/').next().unwrap()).with_extension("o");
        let mut cmd = Command::new(cc);
        cmd.args(["-std=c99", "-O2", "-fvisibility=hidden", "-c"]).arg(c.join(src)).arg("-o").arg(&obj);
        cmd.arg(format!("-DNTN_PUBKEY_FILE=\"{}\"", pubkey.display()));
        if !windows {
            cmd.arg("-fPIC");
        }
        assert!(cmd.status().expect("C compiler not found").success(), "compiling {src} failed");
        objs.push(obj);
    }
    let lib = out.join("libntnlic.a");
    let _ = std::fs::remove_file(&lib);
    assert!(Command::new(ar).arg("crs").arg(&lib).args(&objs).status().unwrap().success());
    println!("cargo:rustc-link-search=native={}", out.display());
    println!("cargo:rustc-link-lib=static=ntnlic");
    if windows {
        println!("cargo:rustc-link-lib=iphlpapi");
        println!("cargo:rustc-link-lib=advapi32");
    }
}
