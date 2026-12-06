#!/usr/bin/env python3
"""Protocol + per-channel data model for the Wireless Stethoscope app.

Pure Python + numpy only — no Qt, so this module is unit-testable
anywhere and importable by the app and by test scripts.
"""

import time
from collections import deque

import numpy as np


# ---------------------------------------------------------------- constants
SAMPLE_RATE = 16000          # Hz, matches the pod firmware
PACKET_SAMPLES = 200         # 8-bit samples per ESP-NOW packet (12.5 ms)
FRAME_LEN = 204              # magic(2) + pod(1) + seq(1) + 200 samples
MAGIC = b"\xAA\x55"
WAVE_SECONDS = 10            # waveform history shown for the selected channel
FFT_SIZE = 1024              # samples per spectrum window (64 ms)
CHANNEL_COLORS = {1: "#4cc2ff", 2: "#ffb020", 3: "#3ddc84", 4: "#ff6b81"}
DEFAULT_LABELS = {1: "Pod 1", 2: "Pod 2", 3: "Pod 3", 4: "Pod 4"}

# OBD (ELM327) — the bridge polls Mode 01 PIDs and forwards one line
# per poll round over the same USB serial link, between audio frames:
#   #OBD RPM=2400 SPD=62 CLT=92 IAT=21 TPS=34 LOAD=45 FP=380 MAP=98 MAF=12.3
# plus status lines:  #OBDSTAT CONNECTED | SEARCHING | NO_DONGLE | ERROR
# Values are the raw ELM327 units: RPM rev/min, SPD km/h, CLT/IAT deg C,
# TPS/LOAD %, FP/MAP kPa, MAF g/s. The app converts speed to mph for
# display; the recording CSV keeps the raw units.
OBD_KEYS = {
    "RPM": "rpm",
    "SPD": "speed",
    "CLT": "coolant",
    "IAT": "intake",
    "TPS": "throttle",
    "LOAD": "load",
    "FP": "fuel_pressure",
    "MAP": "manifold_pressure",
    "MAF": "maf",
}
OBD_STATUSES = ("SEARCHING", "CONNECTED", "NO_DONGLE", "ERROR")

# ---------------------------------------------------------------- protocol
def parse_pid_reply(resp: str, pid: int):
    """Parse a Mode 01 reply ("41 0C 25 80") into a physical value.

    Mirrors the bridge firmware's obdParse() so the mock-ELM327 test can
    cross-check the same replies the firmware sees. Returns None for
    "NO DATA", "?", or a reply that doesn't carry this PID.
    Units are the raw ELM327 units (RPM rev/min, SPD km/h, CLT/IAT degC,
    TPS/LOAD %, FP/MAP kPa, MAF g/s).
    """
    if "NO DATA" in resp or "?" in resp:
        return None
    want = "41 %02X" % pid
    idx = resp.find(want)
    if idx < 0:
        return None
    tail = resp[idx + len(want):]
    data = []
    for tok in tail.replace("\r", " ").replace("\n", " ").split():
        try:
            data.append(int(tok, 16))
        except ValueError:
            break
        if len(data) == 4:
            break
    if pid == 0x0C:
        return (data[0] * 256 + data[1]) / 4.0 if len(data) >= 2 else None
    if pid == 0x0D:
        return float(data[0]) if len(data) >= 1 else None
    if pid in (0x05, 0x0F):
        return float(data[0] - 40) if len(data) >= 1 else None
    if pid in (0x11, 0x04):
        return data[0] * 100.0 / 255.0 if len(data) >= 1 else None
    if pid == 0x0A:
        return float(data[0] * 3) if len(data) >= 1 else None
    if pid == 0x0B:
        return float(data[0]) if len(data) >= 1 else None
    if pid == 0x10:
        return (data[0] * 256 + data[1]) / 100.0 if len(data) >= 2 else None
    return None


class FrameParser:
    """Parse the bridge byte stream into (pod, seq, payload) packets.

    Resynchronises on the 0xAA 0x55 magic and rejects frames whose pod id
    is outside 1-4, so a chance 0xAA 0x55 inside audio data costs at most
    one bad packet instead of a stuck stream.

    Bytes between frames are collected as text lines (the bridge's
    "BRIDGE READY" banner, "#OBD ..." readings and "#OBDSTAT ..." status
    lines). Call take_lines() to collect them; OBD lines are parsed with
    parse_obd_line() / parse_obd_status().
    """

    def __init__(self):
        self.buf = bytearray()
        self.malformed = 0
        self._line_buf = bytearray()
        self.lines = []          # complete text lines, oldest first

    def _collect_line_bytes(self, data: bytes):
        """Feed non-frame bytes; complete newline-terminated lines land
        in self.lines."""
        if not data:
            return
        self._line_buf += data
        while True:
            i = self._line_buf.find(b"\n")
            if i < 0:
                # Keep the buffer bounded: a "line" that never ends is
                # garbage, not an OBD reading.
                if len(self._line_buf) > 512:
                    del self._line_buf[:]
                return
            raw = bytes(self._line_buf[:i]).strip()
            del self._line_buf[:i + 1]
            if raw:
                try:
                    self.lines.append(raw.decode("ascii", "ignore"))
                except Exception:
                    pass

    def take_lines(self):
        """Return and clear the text lines collected since the last call."""
        lines, self.lines = self.lines, []
        return lines

    def feed(self, data: bytes):
        """Feed raw serial bytes; returns a list of (pod, seq, payload)."""
        self.buf += data
        packets = []
        while True:
            i = self.buf.find(MAGIC)
            if i < 0:
                # Keep the last byte: the magic could straddle two reads.
                if len(self.buf) > 1:
                    self._collect_line_bytes(bytes(self.buf[:-1]))
                    del self.buf[:-1]
                return packets
            if i > 0:
                self._collect_line_bytes(bytes(self.buf[:i]))
                del self.buf[:i]
            if len(self.buf) < FRAME_LEN:
                return packets
            pod = self.buf[2]
            if pod < 1 or pod > 4:
                del self.buf[0]
                self.malformed += 1
                continue
            seq = self.buf[3]
            payload = bytes(self.buf[4:FRAME_LEN])
            del self.buf[:FRAME_LEN]
            packets.append((pod, seq, payload))


def parse_obd_line(line: str):
    """Parse a '#OBD K=V ...' line into {key: float} (raw ELM327 units).

    Returns None for anything that is not an OBD data line, or a line
    with no usable values.
    """
    if not line.startswith("#OBD "):
        return None
    out = {}
    for token in line[5:].split():
        if "=" not in token:
            continue
        key, _, raw = token.partition("=")
        name = OBD_KEYS.get(key)
        if name is None:
            continue
        try:
            out[name] = float(raw)
        except ValueError:
            continue
    return out or None


def parse_obd_status(line: str):
    """Parse a '#OBDSTAT <STATUS>' line; returns the status or None."""
    if not line.startswith("#OBDSTAT "):
        return None
    status = line[9:].strip().upper()
    return status if status in OBD_STATUSES else None


class ObdState:
    """Latest OBD readings from the bridge, with freshness tracking."""

    def __init__(self):
        self.values = {}         # key -> float (raw ELM327 units)
        self.updated_at = {}     # key -> wall time of last reading
        self.last_update = 0.0   # wall time of the last data line
        self.status = "unknown"  # SEARCHING | CONNECTED | NO_DONGLE | ERROR
        self.status_time = 0.0

    def update(self, values: dict, now: float):
        for key, value in values.items():
            self.values[key] = value
            self.updated_at[key] = now
        self.last_update = now

    def set_status(self, status: str, now: float):
        self.status = status
        self.status_time = now

    def fresh(self, key: str, now: float, max_age: float = 5.0) -> bool:
        return (key in self.updated_at
                and now - self.updated_at[key] <= max_age)

    def snapshot(self, now: float, max_age: float = 5.0) -> dict:
        """Fresh readings only — what a peak event should quote."""
        return {k: v for k, v in self.values.items()
                if self.fresh(k, now, max_age)}

    def connected(self, now: float) -> bool:
        """True while OBD readings are arriving (fresh data).

        Data-driven on purpose: the bridge only sends #OBDSTAT on a
        transition, so an app that connects after the dongle did would
        never see the CONNECTED line. Fresh readings are proof enough
        that the dongle is talking; they stop within seconds if it drops.
        """
        return self.last_update > 0.0 and now - self.last_update <= 5.0


# ------------------------------------------------------------- channel data
class ChannelState:
    """Per-pod live data: sample history, level, packet stats, peak episodes."""

    def __init__(self, pod_id: int):
        self.pod_id = pod_id
        self.label = DEFAULT_LABELS[pod_id]
        # Normalised samples (-1.0..1.0), oldest first; 10 s of history.
        self.samples = deque(maxlen=SAMPLE_RATE * WAVE_SECONDS)
        self.packet_times = deque(maxlen=400)
        self.last_seq = None
        self.dropouts = 0
        self.packets_total = 0
        self.level_peak = 0.0   # % of full scale, latest packet
        self.level_rms = 0.0    # % of full scale, latest packet
        self.last_packet_time = 0.0
        # Peak-episode tracking (see MainWindow._peak_update).
        self.episode_active = False
        self.episode_max = 0.0
        self.episode_max_time = 0.0
        self.episode_below_since = 0.0
        self.last_event_time = 0.0
        # (wall_time, peak_pct) markers shown on the waveform.
        self.markers = []

    def add_packet(self, seq: int, payload: bytes, now: float) -> float:
        """Store a packet; returns its peak level as % of full scale."""
        if self.last_seq is not None:
            expected = (self.last_seq + 1) & 0xFF
            if seq != expected:
                self.dropouts += (seq - expected) & 0xFF
        self.last_seq = seq
        self.packets_total += 1
        self.packet_times.append(now)
        self.last_packet_time = now
        arr = np.frombuffer(payload, dtype=np.uint8).astype(np.float32)
        norm = (arr - 128.0) / 127.0
        self.samples.extend(norm.tolist())
        # 8-bit audio is asymmetric (0 maps to -128/127), so clamp at 100%.
        self.level_peak = min(100.0, float(np.max(np.abs(norm))) * 100.0)
        self.level_rms = min(100.0, float(np.sqrt(np.mean(norm * norm))) * 100.0)
        return self.level_peak

    def packets_per_second(self, now: float) -> int:
        while self.packet_times and self.packet_times[0] < now - 1.0:
            self.packet_times.popleft()
        return len(self.packet_times)

    def recent_samples(self, count: int) -> np.ndarray:
        """Newest `count` samples as a float32 array (may be shorter)."""
        if not self.samples:
            return np.empty(0, dtype=np.float32)
        arr = np.fromiter(self.samples, dtype=np.float32,
                          count=len(self.samples))
        return arr[-count:] if len(arr) > count else arr
