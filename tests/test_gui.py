#!/usr/bin/env python3
"""GUI test for app.py: runs the real app (offscreen) against the
simulated bridge on a virtual serial port.

Checks: startup with no bridge, connect + packet flow on all 4 pods,
spectra + waveform update, peak events from simulated bursts, label
persistence, WAV recording (all channels), events.txt, and audio output
via a fake pyaudio module.

Run:  QT_QPA_PLATFORM=offscreen LD_LIBRARY_PATH=<mesa libs> \
      python tests/test_gui.py
"""
import os
import subprocess
import sys
import time
import wave

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(HERE)
APP_DIR = os.path.join(REPO, "app")

# --- fake pyaudio (the VM has no PortAudio; the app must still work,
# and this stub lets us verify the audio callback path) ---
FAKE_DIR = os.path.join(HERE, "fake_pyaudio")
os.makedirs(FAKE_DIR, exist_ok=True)
with open(os.path.join(FAKE_DIR, "pyaudio.py"), "w") as fh:
    fh.write('''
paInt16 = 8
paContinue = 0

class PyAudio:
    def __init__(self):
        self.last_stream = None

    def open(self, format=None, channels=None, rate=None, output=None,
             frames_per_buffer=None, stream_callback=None):
        s = _FakeStream(stream_callback)
        self.last_stream = s
        return s

    def terminate(self):
        pass


class _FakeStream:
    def __init__(self, callback):
        self.callback = callback
        self.started = False
        self.drained = []

    def start_stream(self):
        self.started = True

    def stop_stream(self):
        self.started = False

    def close(self):
        pass

    def drain(self, frames=512):
        out, _flag = self.callback(None, frames, None, None)
        self.drained.append(out)
        return out
''')

sys.path.insert(0, FAKE_DIR)
sys.path.insert(0, APP_DIR)

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from PyQt6.QtWidgets import QApplication  # noqa: E402

import app as appmod  # noqa: E402


def pump(app, seconds):
    """Run the Qt event loop for `seconds` (timers keep firing)."""
    end = time.time() + seconds
    while time.time() < end:
        app.processEvents()
        time.sleep(0.02)


def main():
    sim = subprocess.Popen(
        [sys.executable, os.path.join(REPO, "tools", "simulate_bridge.py"),
         "--pty"],
        stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
        bufsize=1)
    try:
        line = sim.stdout.readline()
        assert "Virtual bridge on" in line, line
        pty_path = line.strip().split()[-1]
        print(f"simulator pty: {pty_path}")

        qt_app = QApplication(sys.argv)
        win = appmod.MainWindow()
        win.show()
        pump(qt_app, 1.0)
        assert win.windowTitle() == "Wireless Stethoscope"
        assert len(win.panels) == 4
        assert "Not connected" in win.status_bridge.text()
        print("ok: app starts with no bridge attached")

        # Connect to the simulated bridge.
        win.port_combo.addItem(pty_path, pty_path)
        win.port_combo.setCurrentIndex(win.port_combo.count() - 1)
        win._connect()
        pump(qt_app, 6.0)
        now = time.time()
        for pod, ch in win.channels.items():
            assert ch.packets_total > 200, (pod, ch.packets_total)
            pps = ch.packets_per_second(now)
            assert 50 <= pps <= 100, (pod, pps)
            assert ch.dropouts == 0, (pod, ch.dropouts)
        print("ok: packets flowing on all 4 pods (~80 pkt/s, no dropouts)")

        # Spectra + waveform have live data.
        for pod, panel in win.panels.items():
            x, y = panel.curve.getData()
            assert y is not None and len(y) == 513, (pod, len(y) if y is not None else None)
            assert max(y) > -5, (pod, max(y))  # peak-normalised: peak = 0 dB
        ch1 = win.channels[1]
        assert len(ch1.samples) > 5 * 16000
        print("ok: spectra live on all channels, waveform buffer filling")

        # Audio path: drain the fake stream, expect real (non-silent) audio.
        stream = win.audio._pa.last_stream
        assert stream is not None and stream.started
        for _ in range(3):
            stream.drain(512)
        blob = b"".join(stream.drained)
        assert len(blob) == 3 * 512 * 2
        assert any(b != 0 for b in blob), "audio output is silent"
        print("ok: audio callback produces sound for the selected channel")

        # Peak events: the simulator bursts a pod every 4 s.
        pump(qt_app, 6.0)
        assert win.event_list.count() >= 1, "no peak events logged"
        first = win.event_list.item(0).text()
        assert "peak" in first and "%" in first, first
        print(f"ok: peak events logged ({win.event_list.count()}): {first}")

        # Labels persist to config.json.
        win.panels[1].label_edit.setText("FL hub")
        pump(qt_app, 1.0)
        import json
        with open(os.path.join(APP_DIR, "config.json")) as fh:
            assert json.load(fh)["labels"]["1"] == "FL hub"
        print("ok: channel label saved to config.json")

        # Recording: all four channels to WAV + events.txt.
        # Wait for a burst to land mid-recording so a peak event is
        # logged with its offset into the recording.
        win._select_channel(2)
        assert "CH2" in win.wave_title.text()
        win._toggle_recording()
        session = win.recorder.session_dir
        found_rec_peak = False
        for _ in range(12):
            pump(qt_app, 1.0)
            with open(os.path.join(session, "events.txt")) as fh:
                if "(rec +" in fh.read():
                    found_rec_peak = True
                    break
        win._toggle_recording()
        assert found_rec_peak, "no peak event landed during recording"
        assert os.path.isdir(session), session
        import glob
        wavs = sorted(glob.glob(os.path.join(session, "*.wav")))
        assert len(wavs) == 4, wavs
        for path in wavs:
            with wave.open(path, "rb") as wf:
                assert wf.getframerate() == 16000
                assert wf.getsampwidth() == 2
                assert 40000 < wf.getnframes() < 210000, (path, wf.getnframes())
        with open(os.path.join(session, "events.txt")) as fh:
            events_txt = fh.read()
        assert "Recording started" in events_txt
        assert "(rec +" in events_txt, events_txt
        print(f"ok: recording wrote 4 WAVs + events.txt in {session}")

        win.close()
        pump(qt_app, 0.5)
        print("ALL GUI TESTS PASSED")
        return 0
    finally:
        sim.terminate()
        try:
            sim.wait(timeout=5)
        except subprocess.TimeoutExpired:
            sim.kill()


if __name__ == "__main__":
    sys.exit(main())
