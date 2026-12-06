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

# ---------------------------------------------------------------- protocol
class FrameParser:
    """Parse the bridge byte stream into (pod, seq, payload) packets.

    Resynchronises on the 0xAA 0x55 magic and rejects frames whose pod id
    is outside 1-4, so a chance 0xAA 0x55 inside audio data costs at most
    one bad packet instead of a stuck stream.
    """

    def __init__(self):
        self.buf = bytearray()
        self.malformed = 0

    def feed(self, data: bytes):
        """Feed raw serial bytes; returns a list of (pod, seq, payload)."""
        self.buf += data
        packets = []
        while True:
            i = self.buf.find(MAGIC)
            if i < 0:
                # Keep the last byte: the magic could straddle two reads.
                if len(self.buf) > 1:
                    del self.buf[:-1]
                return packets
            if i > 0:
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
        self.level_peak = float(np.max(np.abs(norm))) * 100.0
        self.level_rms = float(np.sqrt(np.mean(norm * norm))) * 100.0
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


