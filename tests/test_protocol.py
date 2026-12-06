#!/usr/bin/env python3
"""Headless tests for protocol.py and recorder.py (no Qt needed).

Run:  python tests/test_protocol.py
"""
import os
import sys
import tempfile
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
    ch.add_packet(4, bytes([128] * 200), now + 0.02)  # seq 2,3 missing
    assert ch.dropouts == 2, ch.dropouts
    assert ch.packets_per_second(now + 0.02) == 3
    assert ch.packets_total == 3
    assert len(ch.samples) == 600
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


if __name__ == "__main__":
    test_parser_single_frame()
    test_parser_garbage_and_ready_line()
    test_parser_split_magic()
    test_parser_bad_pod_resync()
    test_parser_false_magic_in_payload()
    test_channel_state_dropouts_and_levels()
    test_recorder_wav_files()
    print("ALL PROTOCOL/RECORDER TESTS PASSED")
