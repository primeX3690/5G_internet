#!/usr/bin/env python3
# Copyright (c) 2026 Raghavendra Pratap Singh. All rights reserved. Proprietary & confidential.
"""GNU Radio bridge: physical SDR <-> ZeroMQ, so rf_channel_emulator.py can sit between two SDRs.

 A-side SDR RX -> REP sink :2000  (emulator --dl-in)     emulator --dl-out :2100 -> REQ source -> B-side SDR TX
 B-side SDR RX -> REP sink :2101  (emulator --ul-in)     emulator --ul-out :2001 -> REQ source -> A-side SDR TX

Needs gnuradio + gr-uhd (USRP) or gr-soapy (BladeRF, driver=bladerf). COAX + ATTENUATORS ONLY.
"""
import argparse


def make_radio(kind, args, rate, freq, gain, tx):
    from gnuradio import gr
    if kind == "usrp":
        from gnuradio import uhd
        cls = uhd.usrp_sink if tx else uhd.usrp_source
        u = cls(args, uhd.stream_args(cpu_format="fc32", channels=[0]))
        u.set_samp_rate(rate)
        u.set_center_freq(freq, 0)
        u.set_gain(gain, 0)
        return u
    from gnuradio import soapy
    cls = soapy.sink if tx else soapy.source
    s = cls(f"driver={kind}", "fc32", 1, args, "", [""], [""])
    s.set_sample_rate(0, rate)
    s.set_frequency(0, freq)
    s.set_gain(0, gain)
    return s


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--kind", default="usrp", help="usrp | bladerf | any SoapySDR driver")
    ap.add_argument("--a-args", default="", help="device string of SDR A, e.g. serial=30AB123")
    ap.add_argument("--b-args", default="", help="device string of SDR B")
    ap.add_argument("--srate", type=float, default=5.76e6)
    ap.add_argument("--fc-dl", type=float, default=2185e6)
    ap.add_argument("--fc-ul", type=float, default=1995e6)
    ap.add_argument("--rx-gain", type=float, default=20.0)
    ap.add_argument("--tx-gain", type=float, default=0.0)
    a = ap.parse_args()
    from gnuradio import gr, zeromq
    tb = gr.top_block("ntn_sdr_bridge")
    sz = gr.sizeof_gr_complex
    for dev, f, port in ((a.a_args, a.fc_dl, 2000), (a.b_args, a.fc_ul, 2101)):
        tb.connect(make_radio(a.kind, dev, a.srate, f, a.rx_gain, False), zeromq.rep_sink(sz, 1, f"tcp://127.0.0.1:{port}"))
    for dev, f, port in ((a.b_args, a.fc_dl, 2100), (a.a_args, a.fc_ul, 2001)):
        tb.connect(zeromq.req_source(sz, 1, f"tcp://127.0.0.1:{port}"), make_radio(a.kind, dev, a.srate, f, a.tx_gain, True))
    tb.start()
    try:
        input("bridge running - press Enter to stop\n")
    finally:
        tb.stop()
        tb.wait()


if __name__ == "__main__":
    main()
