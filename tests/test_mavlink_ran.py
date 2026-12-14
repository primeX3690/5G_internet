"""Module 1 + 2: fake PX4 over real MAVLink/UDP, fake OCUDU remote_control WebSocket, real gRPC stream."""
import json, socket, threading, time
import pytest

mavutil = pytest.importorskip("pymavlink.mavutil")
pytest.importorskip("zmq"); pytest.importorskip("websockets")
from ntn_engine.adapters.mavlink_live import LeoLinkEngine, MavlinkBridge, VehicleState
from ntn_engine.adapters.ran_adapter import (CommandBroker, OcuduAdapter, OcuduRemoteControl, RanError, RanFeeder,
                                             ZmqCommandBus, ntn_config_update_frame)


def free_port(kind=socket.SOCK_DGRAM):
    s = socket.socket(socket.AF_INET, kind); s.bind(("127.0.0.1", 0)); p = s.getsockname()[1]; s.close(); return p


def vs(**kw):
    a = dict(lat_deg=26.76, lon_deg=83.37, alt_m=120.0, v_north=0.0, v_east=0.0, v_down=0.0, t_rx=0.0)
    a.update(kw); return VehicleState(**a)


def test_engine_over_a_long_window():
    e = LeoLinkEngine()
    out = [e.step(vs(), 1_800_000_000.0 + t) for t in range(0, 1800, 2)]
    cov = [d for d in out if d.serving >= 0]
    assert len(cov) > 0.9 * len(out) and any(d.handover for d in cov)
    assert all(d.elevation_deg >= 25 and abs(d.doppler_hz) < 50e3 and 3.9 < d.ta_ue_ms < 10 for d in cov)


def test_vehicle_velocity_enters_doppler():
    a = LeoLinkEngine().step(vs(), 1_800_000_000.0)
    b = LeoLinkEngine().step(vs(v_east=250.0), 1_800_000_000.0)
    assert a.serving == b.serving and 1.0 < abs(a.doppler_hz - b.doppler_hz) < 250 / 3e8 * 2e9


class FakePX4:
    def __init__(self, port):
        self.m = mavutil.mavlink_connection(f"udpout:127.0.0.1:{port}", source_system=1, source_component=1)
        self.got = []

    def send(self, fix=3):
        self.m.mav.heartbeat_send(2, 12, 0, 0, 4)
        self.m.mav.gps_raw_int_send(0, fix, 267600000, 833700000, 120000, 0, 0, 0, 0, 12)
        self.m.mav.global_position_int_send(0, 267600000, 833700000, 120000, 100000, 1500, 0, 0, 0)

    def drain(self):
        while (x := self.m.recv_match(blocking=False)) is not None:
            self.got.append(x)


def spin(bridge, px, seconds, send=True, **kw):
    end, last = time.monotonic() + seconds, None
    while time.monotonic() < end:
        if send: px.send(**kw)
        time.sleep(0.02)
        last = bridge.tick(t_unix=1_800_000_000.0) or last
        px.drain()
    return last


def test_bridge_with_fake_px4():
    port = free_port()
    b = MavlinkBridge(f"udpin:127.0.0.1:{port}", stale_s=0.2, lost_s=0.6)
    px = FakePX4(port)
    assert spin(b, px, 0.3, fix=1) is None                     # no 3D fix -> no decision
    d = spin(b, px, 0.8)
    assert d.serving >= 0 and b.state.v_north == 15.0
    names = {x.name for x in px.got if x.get_type() == "NAMED_VALUE_FLOAT"}
    assert {"NTN_SAT", "NTN_DOPKHZ", "NTN_TA_MS"} <= names
    assert any(x.get_type() == "COMMAND_LONG" and x.command == 511 for x in px.got)
    assert spin(b, px, 0.4, send=False).predicted
    spin(b, px, 0.5, send=False)
    assert b.link_status == "LOST" and b.tick(t_unix=1_800_000_000.0) is None


def fake_gnb(reply):
    from websockets.sync.server import serve
    got = []

    def handler(ws):
        got.append(json.loads(ws.recv())); ws.send(json.dumps(reply))

    srv = serve(handler, "127.0.0.1", 0)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    return srv, f"ws://127.0.0.1:{srv.socket.getsockname()[1]}", got


def test_feeder_pushes_ocudu_ephemeris_and_zmq_commands():
    import zmq
    srv, url, got = fake_gnb({"cmd": "ntn_config_update"})
    ep = f"tcp://127.0.0.1:{free_port(socket.SOCK_STREAM)}"
    bus = ZmqCommandBus(ep)
    sub = zmq.Context.instance().socket(zmq.SUB); sub.setsockopt(zmq.SUBSCRIBE, b""); sub.connect(ep); time.sleep(0.3)
    engine = LeoLinkEngine()
    feeder = RanFeeder(engine, bus=bus, remote=OcuduRemoteControl(url), nci=0x19B0)
    d = engine.step(vs(), 1_800_000_000.0)
    feeder.on_decision(d); feeder.flush(); srv.shutdown()
    cell = got[0]["cells"][0]
    assert got[0]["cmd"] == "ntn_config_update" and cell["nci"] == 0x19B0 and cell["plmn"] == "00101"
    assert cell["epoch_timestamp"] == 1_800_000_002_000                       # in the future
    assert set(cell["ephemeris_info"]["ecef"]) == {f"position_{a}" for a in "xyz"} | {f"velocity_v{a}" for a in "xyz"}
    assert sub.poll(2000)
    msg = sub.recv_json()
    assert msg["type"] == "doppler" and msg["precomp_hz"] == -d.doppler_hz
    sub.close(linger=0); bus.close()


def test_gnb_errors_and_handover_console():
    srv, url, _ = fake_gnb({"error": "unknown cell"})
    with pytest.raises(RanError, match="unknown cell"):
        OcuduRemoteControl(url).send(ntn_config_update_frame("00101", 1, 1, [1, 2, 3], [4, 5, 6]))
    srv.shutdown()
    lines = []
    a = OcuduAdapter(console=lines.append, cell_pci={0: 1, 1: 2}, ue_rnti={7: "0x4601"})
    a.serving_cell[7] = 0
    a.trigger_handover(7, 1, False)
    assert lines == ["ho 1 0x4601 2"]
    with pytest.raises(RanError):
        a.trigger_handover(8, 1, False)
    with pytest.raises(ValueError):
        ntn_config_update_frame("00101", 1, 1, [0] * 3, [0] * 3, validity_s=7)


def test_grpc_ran_stream_and_scope():
    import grpc
    from ntn_engine.rpc import ntn_engine_pb2 as pb, ntn_engine_pb2_grpc as pbg
    from ntn_engine.rpc.security import TokenInfo, TokenStore, generate_token
    from ntn_engine.rpc.server import build_server
    broker = CommandBroker()
    tok, dig = generate_token()
    for scopes, allowed in ((frozenset({"ran"}), True), (TokenInfo("x", "y").scopes, False)):
        srv, port = build_server(0, ran_broker=broker, tokens=TokenStore([TokenInfo("g", dig, scopes)]),
                                 allow_insecure_auth=True)
        srv.start()
        with grpc.insecure_channel(f"127.0.0.1:{port}") as ch:
            stream = pbg.NtnRanControlStub(ch).StreamRanCommands(
                pb.RanSubscribe(), metadata=(("authorization", f"Bearer {tok}"),), timeout=5)
            if allowed:
                stream.initial_metadata()
                broker.publish({"type": "handover", "ue_id": 1, "target_cell": 9, "conditional": False, "t_unix": 1.0})
                assert next(stream).handover.target_cell_id == 9
                stream.cancel()
            else:
                with pytest.raises(grpc.RpcError) as e:
                    next(stream)
                assert e.value.code() == grpc.StatusCode.PERMISSION_DENIED
        srv.stop(0)
