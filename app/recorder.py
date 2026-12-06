#!/usr/bin/env python3
"""WAV recording for the Wireless Stethoscope app.

Records every channel to its own WAV file in a timestamped session
folder, plus an events.txt log. Pure Python + numpy + wave — no Qt.
"""

import os
import time
import wave
from datetime import datetime

import numpy as np

from protocol import SAMPLE_RATE

# --------------------------------------------------------------- recording
class Recorder:
    """Records every channel to its own WAV file in a timestamped folder."""

    def __init__(self, base_dir: str):
        self.base_dir = base_dir
        self.active = False
        self.files = {}          # pod -> (wave.Wave_write, path)
        self.start_time = 0.0    # wall clock, epoch seconds
        self.start_label = ""    # wall clock, HH:MM:SS
        self.session_dir = ""
        self.event_path = ""

    def start(self, labels: dict) -> str:
        stamp = datetime.now().strftime("%Y-%m-%d_%H%M%S")
        self.session_dir = os.path.join(self.base_dir, "recordings", stamp)
        os.makedirs(self.session_dir, exist_ok=True)
        self.start_time = time.time()
        self.start_label = datetime.now().strftime("%H:%M:%S")
        self.files = {}
        for pod, label in labels.items():
            safe = "".join(c if c.isalnum() or c in "-_" else "_"
                          for c in label).strip("_") or f"CH{pod}"
            path = os.path.join(self.session_dir, f"CH{pod}_{safe}.wav")
            wf = wave.open(path, "wb")
            wf.setnchannels(1)
            wf.setsampwidth(2)
            wf.setframerate(SAMPLE_RATE)
            self.files[pod] = (wf, path)
        self.event_path = os.path.join(self.session_dir, "events.txt")
        with open(self.event_path, "w", encoding="utf-8") as fh:
            fh.write(f"Recording started {self.start_label} — {self.session_dir}\n")
        self.active = True
        return self.session_dir

    def write(self, pod: int, payload8: bytes):
        if not self.active or pod not in self.files:
            return
        arr = ((np.frombuffer(payload8, dtype=np.uint8).astype(np.int16)
                - 128) * 256).astype("<i2")
        self.files[pod][0].writeframes(arr.tobytes())

    def log_event(self, text: str):
        if self.active and self.event_path:
            try:
                with open(self.event_path, "a", encoding="utf-8") as fh:
                    fh.write(text + "\n")
            except OSError:
                pass

    def stop(self):
        for _pod, (wf, path) in self.files.items():
            try:
                wf.close()
            except Exception:
                pass
            # Drop files that never received any audio (header only).
            try:
                if os.path.getsize(path) <= 44:
                    os.remove(path)
            except OSError:
                pass
        self.files = {}
        self.active = False


