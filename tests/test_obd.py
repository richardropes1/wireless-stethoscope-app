#!/usr/bin/env python3
"""End-to-end OBD test against the mock ELM327 (tools/mock_elm327.py).

Acts the way the bridge firmware does: AT init, then poll the same
Mode 01 PIDs in rotation, and parse the replies with protocol.py's
parse_pid_reply() — the Python mirror of the firmware's obdParse().
Proves the mock answers like a real dongle and the parsing the app
relies on is right.

Run:  python tests/test_obd.py   (needs pyserial)
"""
import os
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(HERE)
APP_DIR = os.path.join(REPO, "app")
sys.path.insert(0, APP_DIR)

import serial  # noqa: E402

from protocol import parse_pid_reply  # noqa: E402

# (pid, low, high) — expected physical range for each polled PID.
PIDS = [
    (0x0C, 1800, 3000),    # RPM
    (0x0D, 40, 90),        # speed km/h
    (0x05, 85, 100),       # coolant degC
    (0x0F, 15, 30),        # intake degC
    (0x11, 20, 50),        # throttle %
    (0x04, 30, 60),        # load %
    (0x0A, 350, 410),      # fuel pressure kPa
    (0x0B, 90, 110),       # manifold pressure kPa
    (0x10, 10.0, 15.0),    # MAF g/s
]


def read_reply(ser: serial.Serial, timeout: float = 3.0) -> str:
    """Read until the ELM327 '>' prompt (or timeout); return the text."""
    buf = b""
    deadline = time.time() + timeout
    while time.time() < deadline:
        chunk = ser.read(64)
        if chunk:
            buf += chunk
            if b">" in buf:
                break
        else:
            time.sleep(0.02)
    return buf.decode("ascii", "replace")


def cmd(ser: serial.Serial, text: str) -> str:
    ser.write((text + "\r").encode())
    return read_reply(ser)


def main():
    mock = subprocess.Popen(
        [sys.executable, os.path.join(REPO, "tools", "mock_elm327.py")],
        stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
        bufsize=1)
    try:
        line = mock.stdout.readline()
        assert "Mock ELM327 on" in line, line
        pty_path = line.strip().split()[-1]
        print(f"mock ELM327 pty: {pty_path}")
        time.sleep(0.3)
        ser = serial.Serial(pty_path, 115200, timeout=0.2)

        # --- AT init, exactly as the bridge firmware sends it ---
        reply = cmd(ser, "ATZ")
        assert "ELM327" in reply, reply
        print("ok: ATZ -> ELM327 v2.1")
        for at in ("ATE0", "ATL0", "ATSP0"):
            reply = cmd(ser, at)
            assert "OK" in reply, (at, reply)
        print("ok: ATE0 / ATL0 / ATSP0 -> OK")

        # --- Poll every PID twice; values must parse and stay in range ---
        for round_no in (1, 2):
            for pid, low, high in PIDS:
                reply = cmd(ser, "01 %02X" % pid)
                assert "41 %02X" % pid in reply, (pid, reply)
                value = parse_pid_reply(reply, pid)
                assert value is not None, (pid, reply)
                assert low <= value <= high, (pid, value, reply)
            print(f"ok: poll round {round_no} — all 9 PIDs parse, in range")

        # RPM varies between rounds (the mock oscillates it).
        r1 = parse_pid_reply(cmd(ser, "01 0C"), 0x0C)
        time.sleep(1.5)
        r2 = parse_pid_reply(cmd(ser, "01 0C"), 0x0C)
        assert r1 != r2, (r1, r2)
        print(f"ok: RPM varies over time ({r1:.0f} -> {r2:.0f})")

        # --- Unsupported PID and garbage ---
        reply = cmd(ser, "01 1F")
        assert "NO DATA" in reply, reply
        assert parse_pid_reply(reply, 0x1F) is None
        print("ok: unsupported PID -> NO DATA")
        reply = cmd(ser, "GARBAGE")
        assert "?" in reply, reply
        print("ok: unknown command -> ?")

        ser.close()
        print("ALL MOCK ELM327 TESTS PASSED")
        return 0
    finally:
        mock.terminate()
        try:
            mock.wait(timeout=5)
        except subprocess.TimeoutExpired:
            mock.kill()


if __name__ == "__main__":
    sys.exit(main())
