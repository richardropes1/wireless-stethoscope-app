#!/usr/bin/env python3
"""
Mock ELM327 — a fake Vgate iCar2 dongle on a virtual serial port, for
testing the bridge/app OBD path end to end with no car and no Bluetooth.

Usage:
    python tools/mock_elm327.py
        Creates a virtual serial port pair and prints the slave device
        (e.g. /dev/pts/5). Point a serial terminal (or the reference
        client in tests/test_obd.py) at that port and talk to it like an
        ELM327: ATZ, ATE0, ATL0, ATSP0, then "01 0C" etc.

Behaviour mirrors a real ELM327 (spaces on, echo on until ATE0, '>'
prompt after every reply, ATZ resets):
  - ATZ          -> "ELM327 v2.1"
  - ATE0 / ATL0 / ATS0 / ATSP0 -> "OK"
  - "01 0C" RPM  -> "41 0C 25 80" style, RPM slowly varying around 2400
  - "01 0D" speed, "01 05" coolant, "01 0F" intake, "01 11" throttle,
    "01 04" load, "01 0A" fuel pressure, "01 0B" manifold pressure,
    "01 10" MAF — all realistic, slowly varying values
  - "01 1F" (unsupported) -> "NO DATA"
  - anything else -> "?"
"""

import math
import os
import pty
import sys
import time

# PID -> (function of time t returning the physical value, encoder)
# Encoders turn a physical value into the raw reply bytes, as the ELM327 does.
def _rpm(t):
    return 2400 + 400 * math.sin(t / 3.0)

def _spd(t):
    return 62 + 8 * math.sin(t / 5.0)

def _clt(t):
    return 92.0

def _iat(t):
    return 21.0

def _tps(t):
    return 34 + 6 * math.sin(t / 2.0)

def _load(t):
    return 45 + 5 * math.sin(t / 4.0)

def _fp(t):
    return 380.0

def _map(t):
    return 98.0

def _maf(t):
    return 12.3 + 0.4 * math.sin(t / 3.0)

# pid: (value function, encode function value -> list of data bytes)
PIDS = {
    0x0C: (_rpm, lambda v: [int(v * 4) >> 8 & 0xFF, int(v * 4) & 0xFF]),
    0x0D: (_spd, lambda v: [int(v) & 0xFF]),
    0x05: (_clt, lambda v: [int(v + 40) & 0xFF]),
    0x0F: (_iat, lambda v: [int(v + 40) & 0xFF]),
    0x11: (_tps, lambda v: [int(v * 255 / 100) & 0xFF]),
    0x04: (_load, lambda v: [int(v * 255 / 100) & 0xFF]),
    0x0A: (_fp, lambda v: [int(v / 3) & 0xFF]),
    0x0B: (_map, lambda v: [int(v) & 0xFF]),
    0x10: (_maf, lambda v: [int(v * 100) >> 8 & 0xFF, int(v * 100) & 0xFF]),
}


def handle(cmd: str, t: float, echo: bool) -> str:
    """One ELM327 reply (without the trailing '>' — added by the caller)."""
    cmd = cmd.strip().upper()
    if cmd == "ATZ":
        return "ELM327 v2.1"
    if cmd in ("ATE0", "ATL0", "ATS0", "ATSP0", "ATSP6", "ATI", "ATDP"):
        if cmd == "ATI":
            return "ELM327 v2.1"
        if cmd == "ATDP":
            return "AUTO, ISO 15765-4 (CAN 11/500)"
        return "OK"
    if cmd.startswith("AT"):
        return "OK"
    if cmd.startswith("01 "):
        try:
            pid = int(cmd[3:5], 16)
        except ValueError:
            return "?"
        if pid not in PIDS:
            return "NO DATA"
        value_fn, encode = PIDS[pid]
        data = encode(value_fn(t))
        return "41 %02X %s" % (pid, " ".join("%02X" % b for b in data))
    return "?"


def main():
    master, slave = pty.openpty()
    print(f"Mock ELM327 on {os.ttyname(slave)}", flush=True)
    print("Talk to it like an ELM327: ATZ, ATE0, ATL0, ATSP0, then 01 0C ...",
          flush=True)
    echo = True
    buf = b""
    t0 = time.monotonic()
    try:
        while True:
            try:
                chunk = os.read(master, 256)
            except OSError:
                break
            if not chunk:
                break
            buf += chunk
            while b"\r" in buf or b"\n" in buf:
                idx_r = buf.find(b"\r")
                idx_n = buf.find(b"\n")
                idx = idx_r if idx_n < 0 else (idx_n if idx_r < 0 else min(idx_r, idx_n))
                line = buf[:idx]
                buf = buf[idx + 1:]
                cmd = line.decode("ascii", "replace")
                if not cmd.strip():
                    continue
                t = time.monotonic() - t0
                reply = handle(cmd, t, echo)
                out = b""
                if echo:
                    out += cmd.encode() + b"\r"
                if cmd.strip().upper() == "ATZ":
                    time.sleep(0.2)
                    echo = True
                if cmd.strip().upper() == "ATE0":
                    echo = False
                out += reply.encode() + b"\r\r>"
                os.write(master, out)
    except KeyboardInterrupt:
        pass
    finally:
        os.close(master)
        os.close(slave)


if __name__ == "__main__":
    main()
