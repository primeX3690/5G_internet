# Embedded C99 core (c_core/)

- `c_core/` (C99) and `rust/` (Rust port): orbit, Doppler/delay/TA/K_offset (Rel-17 audited), set-policy handover for 2..16 drones,
  risk MLP, observation builder. Same weights file for both (`scripts/export_weights.py`).
- **Two inference paths:** float (`tanhf/expf`) and **integer-only Q12** (int16 weights, int32 accumulators, 257-entry tanh/sigmoid LUTs; no libm in the NN path).
  Build `-DNTN_NO_FLOAT_WEIGHTS` for the integer-only image.
- Size on x86-64 -O2: float+fixed library 47.5 KB; **integer-only object 18.9 KB** (weights ~12 KB Q12 + LUTs). Stack: a few KB for 16 drones (rows 16x15 floats).
- No malloc, no recursion, no OS calls. Geometry in `double`, observation builder in `float` (cheap), network integer (fixed path).
- **Verification:** golden vectors from the Python reference (`scripts/gen_golden.py`): C and Rust agree on orbit (1 mm), Doppler/TA (1e-9), risk (1e-4),
  observation (1e-5), and the **fixed-point logits are bit-exact** in C, Rust and the Python fixed-point reference (125 policy cases, 40 risk cases).
  Float vs fixed network action agreement >= 95% on fresh rollouts (test). Quantisation is Q12, so near-ties can flip.
- Rust: `std` crate built here with plain `rustc` (cargo not installed in the sandbox; `Cargo.toml` provided). A `no_std` build needs libm for orbit/float paths;
  the fixed-point network itself needs none. Not built for an embedded target here.
- Cross-build examples are in `c_core/Makefile`. **Not tested on LEON/ARM/RISC-V hardware or QEMU** (no toolchain here).
- Radiation hardening is a system topic (EDAC memory, TMR/watchdog, safe-mode on invalid inputs); this core is a clean,
  deterministic building block, not a flight-qualified product. A Rust port is possible later.
- On FPU-less parts use the integer path; the float observation builder is ~100 flops per drone.
