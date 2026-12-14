# SITL -> HITL lab guide (v0.4)

Ubuntu 22.04/24.04. `pip install -e ".[lab]"`, then `make -C c_core chan daemon`.

## Verification status (read first)
| Part | Tested | NOT tested |
|---|---|---|
| MAVLink bridge | fake PX4 with real MAVLink frames over UDP | PX4 SITL, Pixhawk, QGroundControl |
| RAN hook | fake WebSocket gNB, ZeroMQ, gRPC | a real OCUDU gNB; the `ho` console command |
| RF emulator | sample-accurate tests, ZeroMQ REQ/REP loop | GNU Radio bridge, SDRs, UE attach |
| RT loop / daemon | unit tests, UDP end to end, ARM64 binary under QEMU | UART, Pi/Jetson, PREEMPT_RT |
| SDK / licence | Linux .so and Rust .so built; Linux licence tests | Windows DLL is cross-built only |

## 1. PX4 SITL
    make px4_sitl gz_x500                      # in PX4-Autopilot
    python -m ntn_engine.adapters.mavlink_live --fc udpin:0.0.0.0:14540 --gcs udpout:127.0.0.1:14550 \
           --zmq-pub tcp://127.0.0.1:5556 --log logs/sitl.jsonl
QGC: MAVLink Inspector shows NTN_SAT / NTN_DOPKHZ / NTN_TA_MS / NTN_ELEV / NTN_SINR; handovers appear as messages.
Pixhawk: `--fc /dev/ttyACM0` (user must be in group `dialout`). Remove propellers on the bench.

## 2. OCUDU (formerly srsRAN Project)
Follow https://docs.ocudu.org/tutorials/ntn/ and enable `remote_control` (port 8001), then add
`--ocudu-ws ws://127.0.0.1:8001 --plmn 00101 --nci <your NCI>` to the bridge.
* Runtime updates carry ephemeris + epoch only. `cell_specific_koffset` and `ta_common` are start-up YAML
  (`ocudu_ntn_yaml()` writes the block).
* Handover: the CU-CP normally decides from UE measurement reports. To force it, give `OcuduAdapter` a `console`
  writer (gNB stdin) and check `ho` syntax with `help` on your build. Disable measurement-triggered handover
  then, or the two will fight. The engine's satellite index is not a PCI: supply the `cell_pci` map.
* remote_control is unauthenticated plaintext: keep it on localhost or an isolated lab network.

## 3. RF channel emulator
    python scripts/rf_channel_emulator.py --srate 5.76e6                       # own LEO pass
    python scripts/rf_channel_emulator.py --follow tcp://127.0.0.1:5556 --fc-dl 2e9   # same satellite as the bridge
Set gNB `device_args` to tx :2000 / rx :2001 and the UE to rx :2100 / tx :2101.
* **Stock srsUE has no NTN (SIB19) support**; do not expect it to attach through real NTN delay. Use an NTN-capable UE
  (Amarisoft UE as in the OCUDU tutorial, or OAI nrUE in NTN mode). First prove the chain with `--delay-ms 0`.
* 600 km LEO service link is about 2-4 ms one way above 25 deg. 20-40 ms corresponds to longer paths or higher
  orbits; use `--delay-ms 30` or `--feeder-ms` when you want it.
* Two SDRs: `python scripts/sdr_zmq_bridge.py --kind usrp --a-args serial=... --b-args serial=...`
  (`--kind bladerf` needs SoapyBladeRF). COAX + 30-60 dB attenuators; no over-the-air without a WPC licence.

## 4-5. Edge daemon (Pi / Jetson)
    make -C c_core daemon          # on the board, or `make daemon-aarch64` to cross-build
    sudo ./c_core/ntn_hitl --fc /dev/ttyACM0 --cells 2 --log-dir logs --orbit 0,600000,53,0,0 --orbit 1,600000,53,5,10
Modem/SDR feed: UDP :5600 (localhost unless `--modem-bind`), one JSON object per line:
`{"cell":0,"rsrp_dbm":-95.0,"sinr_db":11.5}`. Send at 10 Hz or faster (stale after 100 ms, lost after 1 s).
Add `--modem-key modem.key` (`head -c 32 /dev/urandom > modem.key`) whenever the port is not localhost; the datagram is then
`ts=<unix>\n<json lines>\nmac=<keyed BLAKE2b-256 hex of everything before "\nmac=">` (NTP-synced clocks needed).
Install as a service: `make -C c_core daemon && sh packaging/build_deb.sh c_core/ntn_hitl arm64`, then
`sudo apt install ./ntn-hitl_0.4.0_arm64.deb`, edit `/etc/ntn-hitl.env`, `sudo systemctl enable --now ntn-hitl`. `sudo` enables SCHED_FIFO; for hard latency bounds use a
PREEMPT_RT kernel and check `late_max` in the exit summary.

Watchdog: missing data -> PREDICT (Kalman); serving signal older than 1 s -> hard fallback to the best live cell;
nothing alive -> LOST, no handover. The neural policy was trained on **simulated drone cells**, so it is fenced by
guard rails and an A3 backstop; `--no-policy` disables it.

## 6. SDK and licensing
    python scripts/license_tool.py keygen --private ~/prime_license.key --header c_core/license_pubkey.h
    make -C c_core sdk sdk-windows daemon-licensed
    ./c_core/ntn_hwid                                  # customer runs this
    python scripts/license_tool.py issue --private ~/prime_license.key --customer "Acme" --hwid <id> --days 30 --out ntn.lic
Ship only: `libntn_sdk.so` / `ntn_sdk.dll`, `ntn_sdk.h`, `ntn_hwid`, the `.lic`. Never the repo or the private key.
Rust: `NTN_PUBKEY_FILE=$PWD/c_core/license_pubkey.h cargo build --release --features ffi` (in `rust/`).

What this licence does NOT do: a determined customer can patch the binary, extract the embedded model weights,
spoof MAC/machine-id, or delete the state file to reset rollback memory. It deters casual copying; your signed
licence agreement is the real protection. Python modules are readable source, so they are not part of a closed SDK.

## Extras
* Real satellites: `mavlink_live --tle file.tle` (SGP4; get current TLEs from CelesTrak).
* Multipath: `rf_channel_emulator.py --taps 0:0,200:-9,500:-15` (static taps, not the TR 38.811 NTN-TDL profiles).
