#!/usr/bin/env python3
"""
Simulated bridge — lets you run the Wireless Stethoscope app with no
hardware attached, to see the spectra, waveform and peak marking work.

Usage:
    python tools/simulate_bridge.py --pty
        Creates a virtual serial port pair and prints the slave device
        (e.g. /dev/pts/3). Point the app at that port and press Connect.

    python tools/simulate_bridge.py --port /dev/ttyUSB0
        Writes frames to a real serial port (e.g. looped back to the app).

Each of the four pods is a different signal: CH1 a low bearing growl,
CH2 a whine that slowly rises in pitch, CH3 a regular tick train,
CH4 broadband noise. Every few seconds one pod emits a loud burst,
which should trip the app's peak marking.
"""

import argparse
import math
import os
import pty
import random
import sys
import threading
import time

SAMPLE_RATE = 16000
PACKET_SAMPLES = 200
PACKET_INTERVAL = PACKET_SAMPLES / SAMPLE_RATE  # 12.5 ms


def make_pod_samples(pod: int, phase: float, burst: float):
    """One packet of 8-bit samples for a pod. Returns (bytes, new_phase)."""
    out = bytearray()
    if pod == 1:
        freq, amp = 120.0, 0.35
    elif pod == 2:
        freq, amp = 900.0, 0.30
    elif pod == 3:
        freq, amp = 2400.0, 0.25
    else:
        freq, amp = 0.0, 0.20
    for i in range(PACKET_SAMPLES):
        if pod == 3:
            # tick train: short pulse every 40 ms
            t = (phase / (2 * math.pi * 2400.0)) if freq else 0.0
            v = 0.9 if (i % 640) < 24 else 0.0
            sample = v * amp
        elif pod == 4:
            sample = random.uniform(-1, 1) * amp
        else:
            sample = math.sin(phase) * amp
            sample += math.sin(phase * 2.7) * amp * 0.3
        if burst > 0:
            sample += math.sin(phase * 3.1) * burst
        value = int(max(0, min(255, 128 + sample * 127)))
        out.append(value)
        phase += (2 * math.pi * freq / SAMPLE_RATE) if freq else 0.0
    return bytes(out), phase


class PodThread(threading.Thread):
    def __init__(self, pod: int, write_fn, stop_event):
        super().__init__(daemon=True)
        self.pod = pod
        self.write_fn = write_fn
        self.stop_event = stop_event
        self.seq = 0
        self.phase = 0.0
        self.burst_until = 0.0

    def run(self):
        next_time = time.monotonic()
        while not self.stop_event.is_set():
            burst = 0.9 if time.monotonic() < self.burst_until else 0.0
            samples, self.phase = make_pod_samples(
                self.pod, self.phase, burst)
            frame = (b"\xaa\x55" + bytes([self.pod, self.seq & 0xFF])
                     + samples)
            self.seq += 1
            try:
                self.write_fn(frame)
            except OSError:
                break
            next_time += PACKET_INTERVAL
            delay = next_time - time.monotonic()
            if delay > 0:
                time.sleep(delay)
            else:
                next_time = time.monotonic()


def obd_lines(t: float):
    """Realistic OBD values, slowly varying, as the bridge firmware sends them."""
    rpm = int(2400 + 400 * math.sin(t / 3.0))
    spd = int(62 + 8 * math.sin(t / 5.0))
    clt = 92
    iat = 21
    tps = int(34 + 6 * math.sin(t / 2.0))
    load = int(45 + 5 * math.sin(t / 4.0))
    fp = 380
    map_ = 98
    maf = 12.3 + 0.4 * math.sin(t / 3.0)
    return (f"#OBD RPM={rpm} SPD={spd} CLT={clt} IAT={iat} TPS={tps} "
            f"LOAD={load} FP={fp} MAP={map_} MAF={maf:.1f}\r\n")


class ObdThread(threading.Thread):
    """Emits #OBDSTAT / #OBD lines the way the bridge firmware does."""

    def __init__(self, write_fn, stop_event):
        super().__init__(daemon=True)
        self.write_fn = write_fn
        self.stop_event = stop_event

    def run(self):
        time.sleep(0.5)
        try:
            self.write_fn(b"#OBDSTAT CONNECTED\r\n")
        except OSError:
            return
        t0 = time.monotonic()
        while not self.stop_event.is_set():
            try:
                self.write_fn(obd_lines(time.monotonic() - t0).encode())
            except OSError:
                break
            time.sleep(1.0)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", help="real serial port to write to")
    ap.add_argument("--pty", action="store_true",
                    help="create a virtual serial port pair")
    ap.add_argument("--baud", type=int, default=921600)
    ap.add_argument("--no-obd", action="store_true",
                    help="do not emit OBD lines (test the no-dongle path)")
    args = ap.parse_args()

    if args.pty:
        master, slave = pty.openpty()
        print(f"Virtual bridge on {os.ttyname(slave)}", flush=True)
        print("Point the app at that port and press Connect.", flush=True)
        fd = master
    elif args.port:
        import serial
        ser = serial.Serial(args.port, args.baud, timeout=0.2)
        fd = ser
        print(f"Writing to {args.port} at {args.baud} baud", flush=True)
    else:
        ap.error("give --pty or --port")

    write_lock = threading.Lock()

    def write_fn(data: bytes):
        with write_lock:
            if args.pty:
                os.write(fd, data)
            else:
                fd.write(data)

    write_fn(b"BRIDGE READY\r\n")
    stop_event = threading.Event()
    pods = [PodThread(p, write_fn, stop_event) for p in range(1, 5)]
    for p in pods:
        p.start()
    obd = None
    if not args.no_obd:
        obd = ObdThread(write_fn, stop_event)
        obd.start()
    print("Simulating 4 pods. Ctrl+C to stop.", flush=True)
    burst_pod = 0
    try:
        while True:
            time.sleep(4)
            burst_pod = burst_pod % 4 + 1
            pods[burst_pod - 1].burst_until = time.monotonic() + 0.4
            print(f"burst on CH{burst_pod}", flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        stop_event.set()
        for p in pods:
            p.join(timeout=1)
        if obd is not None:
            obd.join(timeout=1)
        if args.pty:
            os.close(fd)
        else:
            fd.close()


if __name__ == "__main__":
    main()
