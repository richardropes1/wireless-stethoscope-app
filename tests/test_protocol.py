#!/usr/bin/env python3
"""Headless tests for protocol.py and recorder.py (no Qt needed).

Run:  python tests/test_protocol.py
"""
import os
import sys
import tempfile
import time
import wave

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "app"))

from protocol import FrameParser, ChannelState, SAMPLE_RATE
from recorder import Recorder


def make_frame(pod, seq, fill=128):
    return b"\xaa\x55" + bytes([pod, seq]) + bytes([fill] * 200)


def test_parser_single_frame():
    p = FrameParser()
    pkts = p.feed(make_frame(2, 7, fill=200))
    assert len(pkts) == 1, pkts
    pod, seq, payload = pkts[0]
    assert (pod, seq) == (2, 7)
    assert payload == bytes([200] * 200)
    print("ok: single frame")


def test_parser_garbage_and_ready_line():
    p = FrameParser()
    stream = (b"BRIDGE READY\r\n" + b"\x00\xffgarbage"
              + make_frame(1, 0) + make_frame(3, 5))
    pkts = p.feed(stream)
    assert len(pkts) == 2, pkts
    assert pkts[0][0] == 1 and pkts[1][0] == 3
    print("ok: garbage + BRIDGE READY line skipped")


def test_parser_split_magic():
    p = FrameParser()
    frame = make_frame(4, 3)
    assert p.feed(frame[:100]) == []
    assert p.feed(frame[100:101]) == []  # magic split across feeds
    pkts = p.feed(frame[101:])
    assert len(pkts) == 1 and pkts[0][0] == 4
    print("ok: magic split across feeds")


def test_parser_bad_pod_resync():
    p = FrameParser()
    bad = b"\xaa\x55" + bytes([9, 0]) + bytes(200)
    pkts = p.feed(bad + make_frame(2, 1))
    assert len(pkts) == 1 and pkts[0][0] == 2, pkts
    assert p.malformed >= 1
    print("ok: bad pod id rejected, stream resyncs")


def test_parser_false_magic_in_payload():
    p = FrameParser()
    payload = bytearray([128] * 200)
    payload[10:12] = b"\xaa\x55"  # magic bytes inside audio data
    frame = b"\xaa\x55" + bytes([1, 9]) + bytes(payload)
    pkts = p.feed(frame + make_frame(2, 10))
    assert len(pkts) == 2, pkts
    assert pkts[0][2] == bytes(payload)
    print("ok: magic inside payload does not confuse parser")


def test_channel_state_dropouts_and_levels():
    ch = ChannelState(1)
    now = 1000.0
    ch.add_packet(0, bytes([128] * 200), now)
    ch.add_packet(1, bytes([255] * 200), now + 0.01)  # full scale
    assert ch.level_peak == 100.0, ch.level_peak
    ch.add_packet(2, bytes([0] * 200), now + 0.015)  # low rail: -128/127
    assert ch.level_peak == 100.0, ch.level_peak  # clamped, not 100.8%
    ch.add_packet(5, bytes([128] * 200), now + 0.02)  # seq 3,4 missing
    assert ch.dropouts == 2, ch.dropouts
    assert ch.packets_per_second(now + 0.02) == 4
    assert ch.packets_total == 4
    assert len(ch.samples) == 800
    print("ok: dropout counting, levels, packet rate")


def test_recorder_wav_files():
    with tempfile.TemporaryDirectory() as tmp:
        rec = Recorder(tmp)
        session = rec.start({1: "FL hub", 2: "Alternator", 3: "Pod 3",
                             4: "Pod 4"})
        assert rec.active
        assert os.path.isdir(session)
        assert os.path.isfile(os.path.join(session, "events.txt"))
        with open(os.path.join(session, "events.txt")) as fh:
            assert "Recording started" in fh.read()
        # 10 packets on CH1, 5 on CH3, none on CH2/CH4
        for _ in range(10):
            rec.write(1, bytes([200] * 200))
        for _ in range(5):
            rec.write(3, bytes([100] * 200))
        rec.log_event("21:14:32 — CH1 peak 87%")
        rec.stop()
        assert not rec.active
        ch1 = os.path.join(session, "CH1_FL_hub.wav")
        ch3 = os.path.join(session, "CH3_Pod_3.wav")
        assert os.path.isfile(ch1), os.listdir(session)
        assert os.path.isfile(ch3)
        assert not os.path.exists(os.path.join(session, "CH2_Alternator.wav"))
        assert not os.path.exists(os.path.join(session, "CH4_Pod_4.wav"))
        with wave.open(ch1, "rb") as wf:
            assert wf.getframerate() == SAMPLE_RATE
            assert wf.getnchannels() == 1
            assert wf.getsampwidth() == 2
            assert wf.getnframes() == 10 * 200, wf.getnframes()
        with open(os.path.join(session, "events.txt")) as fh:
            assert "CH1 peak 87%" in fh.read()
        print("ok: recorder writes WAVs, drops empty channels, logs events")


def test_obd_line_parsing():
    from protocol import parse_obd_line
    # Full line, all nine keys (raw ELM327 units).
    values = parse_obd_line(
        "#OBD RPM=2400 SPD=62 CLT=92 IAT=21 TPS=34 LOAD=45 FP=380 MAP=98 MAF=12.3")
    assert values == {"rpm": 2400.0, "speed": 62.0, "coolant": 92.0,
                      "intake": 21.0, "throttle": 34.0, "load": 45.0,
                      "fuel_pressure": 380.0, "manifold_pressure": 98.0,
                      "maf": 12.3}, values
    # Partial line: only the keys it carries.
    assert parse_obd_line("#OBD RPM=1800 SPD=40") == {
        "rpm": 1800.0, "speed": 40.0}
    # Unknown keys and malformed values are ignored, not fatal.
    assert parse_obd_line("#OBD RPM=abc FOO=12 CLT=90") == {"coolant": 90.0}
    # Not an OBD line at all.
    assert parse_obd_line("BRIDGE READY") is None
    assert parse_obd_line("#OBDSTAT CONNECTED") is None
    assert parse_obd_line("#OBD") is None
    assert parse_obd_line("#OBD ") is None
    print("ok: OBD line parsing (full, partial, unknown keys)")


def test_obd_status_lines():
    from protocol import parse_obd_status
    assert parse_obd_status("#OBDSTAT SEARCHING") == "SEARCHING"
    assert parse_obd_status("#OBDSTAT CONNECTED") == "CONNECTED"
    assert parse_obd_status("#OBDSTAT NO_DONGLE") == "NO_DONGLE"
    assert parse_obd_status("#OBDSTAT ERROR") == "ERROR"
    assert parse_obd_status("#OBDSTAT BOGUS") is None
    assert parse_obd_status("#OBD RPM=2400") is None
    assert parse_obd_status("BRIDGE READY") is None
    print("ok: OBD status parsing")


def test_obd_lines_between_frames():
    from protocol import parse_obd_line, parse_obd_status
    p = FrameParser()
    stream = (make_frame(1, 0) + b"#OBD RPM=2400 SPD=62 CLT=92\r\n"
              + make_frame(2, 0) + b"#OBDSTAT CONNECTED\r\n"
              + make_frame(1, 1))
    pkts = p.feed(stream)
    assert [k[0] for k in pkts] == [1, 2, 1], pkts
    lines = p.take_lines()
    assert lines == ["#OBD RPM=2400 SPD=62 CLT=92",
                     "#OBDSTAT CONNECTED"], lines
    assert parse_obd_line(lines[0])["rpm"] == 2400.0
    assert parse_obd_status(lines[1]) == "CONNECTED"
    assert p.take_lines() == []
    # A line split across two feeds still arrives whole. (The parser only
    # flushes a line's newline when the next bytes arrive — in practice
    # the next audio frame, 12.5 ms later — so feed a frame after it.)
    p.feed(b"#OBD RPM=21")
    assert p.take_lines() == []
    pkts = p.feed(b"00 SPD=55\r\n" + make_frame(1, 2))
    assert pkts and pkts[0][0] == 1, pkts
    assert p.take_lines() == ["#OBD RPM=2100 SPD=55"]
    print("ok: OBD lines interleaved with audio frames, split lines")


def test_obd_state_snapshot():
    from protocol import ObdState
    s = ObdState()
    assert s.snapshot(1000.0) == {}
    assert not s.connected(1000.0)
    s.update({"rpm": 2400, "coolant": 92, "speed": 62}, 1000.0)
    s.set_status("CONNECTED", 1000.0)
    snap = s.snapshot(1001.0)
    assert snap == {"rpm": 2400, "coolant": 92, "speed": 62}, snap
    assert s.connected(1001.0)
    # Partial update keeps the other keys fresh.
    s.update({"rpm": 1800}, 1002.0)
    snap = s.snapshot(1002.0)
    assert snap["rpm"] == 1800 and snap["coolant"] == 92
    # Readings older than 5 s drop out of the snapshot.
    assert s.snapshot(1008.0) == {}
    assert not s.connected(1008.0)
    # Status is tracked even with no readings.
    assert s.status == "CONNECTED"
    s.set_status("NO_DONGLE", 1009.0)
    assert s.status == "NO_DONGLE"
    # Fresh data alone counts as connected — the bridge only sends
    # #OBDSTAT on a transition, so an app that connects after the
    # dongle did never sees the CONNECTED line.
    s2 = ObdState()
    s2.update({"rpm": 2000}, 2000.0)
    assert s2.status == "unknown"
    assert s2.connected(2001.0)
    print("ok: ObdState snapshot, freshness expiry, status")


def test_parse_pid_reply():
    from protocol import parse_pid_reply
    assert parse_pid_reply("41 0C 25 80", 0x0C) == 2400.0
    assert parse_pid_reply("41 0D 3E", 0x0D) == 62.0
    assert parse_pid_reply("41 05 84", 0x05) == 92.0
    assert parse_pid_reply("41 0F 3D", 0x0F) == 21.0
    assert parse_pid_reply("41 0B 62", 0x0B) == 98.0
    assert parse_pid_reply("41 10 04 CE", 0x10) == 12.3
    assert abs(parse_pid_reply("41 11 59", 0x11) - 34.9) < 0.2
    assert parse_pid_reply("NO DATA", 0x1F) is None
    assert parse_pid_reply("?", 0x0C) is None
    assert parse_pid_reply("41 0D 3E", 0x0C) is None  # wrong PID in reply
    assert parse_pid_reply("41 0C 25", 0x0C) is None  # truncated
    print("ok: Mode 01 reply parsing (mirrors firmware obdParse)")


def test_recorder_obd_csv():
    with tempfile.TemporaryDirectory() as tmp:
        rec = Recorder(tmp)
        session = rec.start({1: "FL hub", 2: "Alternator", 3: "Pod 3",
                             4: "Pod 4"})
        csv_path = os.path.join(session, "obd.csv")
        assert os.path.isfile(csv_path)
        t0 = time.time()
        rec.write_obd({"rpm": 2400, "speed": 62, "coolant": 92, "intake": 21,
                       "throttle": 34, "load": 45, "fuel_pressure": 380,
                       "manifold_pressure": 98, "maf": 12.3}, t0)
        rec.write_obd({"rpm": 2500, "speed": 65}, t0 + 1.0)
        rec.write(1, bytes([200] * 200))
        rec.stop()
        with open(csv_path) as fh:
            rows = fh.read().strip().splitlines()
        assert rows[0] == ("wall_time,elapsed_s,rpm,speed_kmh,coolant_c,"
                           "intake_c,throttle_pct,load_pct,"
                           "fuel_pressure_kpa,manifold_kpa,maf_gps"), rows[0]
        assert len(rows) == 3, rows
        assert "2400,62,92,21,34,45,380,98,12.3" in rows[1], rows[1]
        assert rows[1].split(",")[1] == "0.00", rows[1]  # elapsed clock
        assert rows[2].split(",")[1] == "1.00", rows[2]
        assert ",2500,65,,,,,,," in rows[2], rows[2]  # missing keys blank
        print("ok: recorder writes OBD CSV alongside WAVs")


if __name__ == "__main__":
    test_parser_single_frame()
    test_parser_garbage_and_ready_line()
    test_parser_split_magic()
    test_parser_bad_pod_resync()
    test_parser_false_magic_in_payload()
    test_channel_state_dropouts_and_levels()
    test_recorder_wav_files()
    test_obd_line_parsing()
    test_obd_status_lines()
    test_obd_lines_between_frames()
    test_obd_state_snapshot()
    test_parse_pid_reply()
    test_recorder_obd_csv()
    print("ALL PROTOCOL/RECORDER TESTS PASSED")
