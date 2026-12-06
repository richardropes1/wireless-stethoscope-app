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
    # Snapshot the app's real config.json; the tile tests change it and
    # we restore it at the end so the repo tree is left as found.
    config_path = os.path.join(APP_DIR, "config.json")
    config_before = None
    if os.path.exists(config_path):
        with open(config_path, "rb") as fh:
            config_before = fh.read()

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
        qt_app.setStyleSheet(appmod.APP_STYLESHEET)
        win = appmod.MainWindow()
        win.show()
        pump(qt_app, 1.0)
        assert win.windowTitle() == "Wireless Stethoscope — Revolution Remaps"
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

        # OBD: the simulator emits #OBD lines every second. Values must
        # reach the app's OBD state and the status pill must show the
        # dongle as connected (fresh data counts — the app connected
        # after the bridge's one-off CONNECTED line).
        assert win.obd_state.values.get("rpm", 0) > 1000, win.obd_state.values
        assert win.obd_state.values.get("coolant", 0) == 92
        assert win.obd_state.connected(time.time())
        assert "connected" in win.obd_pill.text().lower(), win.obd_pill.text()
        print(f"ok: OBD values flowing: {win.obd_state.values}")

        # Tiles: default dashboard is the 4 pod tiles.
        assert len(win.tiles) == 4 and len(win.panels) == 4
        assert len(win.obd_tiles) == 0
        rpm_tile = win.add_tile("obd", "rpm")
        assert rpm_tile is not None and len(win.tiles) == 5
        assert win.add_tile("obd", "rpm") is None  # duplicate refused
        spd_tile = win.add_tile("obd", "speed")
        assert spd_tile is not None and len(win.tiles) == 6
        assert win.add_tile("obd", "coolant") is None  # 7th refused (max 6)
        pump(qt_app, 1.5)
        assert win.obd_tiles["rpm"].value.text() != "—", \
            win.obd_tiles["rpm"].value.text()
        assert "," in win.obd_tiles["rpm"].value.text()  # "2,400" style
        assert win.obd_tiles["speed"].value.text() != "—"
        assert win.obd_tiles["speed"].unit.text() == "mph"
        print("ok: OBD tiles added, showing live values (rpm + mph)")

        # Expand one tile to fill the dashboard, then restore.
        win.toggle_expand(rpm_tile)
        assert win._expanded is rpm_tile and rpm_tile.expanded
        assert rpm_tile.expand_btn.text() == "Restore"
        assert win.dashboard_grid.count() == 1
        win.toggle_expand(rpm_tile)
        assert win._expanded is None and not rpm_tile.expanded
        assert win.dashboard_grid.count() == 6
        print("ok: tile expand / restore")

        # Close a tile, then a new one fits again.
        win.remove_tile(spd_tile)
        assert len(win.tiles) == 5 and "speed" not in win.obd_tiles
        assert win.add_tile("obd", "coolant") is not None
        assert len(win.tiles) == 6
        print("ok: tile close frees a slot")

        # A single tile alone works too.
        for tile in list(win.tiles):
            win.remove_tile(tile)
        assert len(win.tiles) == 0
        assert win.empty_note.isVisible()
        only = win.add_tile("pod", 1)
        assert only is not None and len(win.tiles) == 1
        assert win.dashboard_grid.count() == 1
        print("ok: single-tile dashboard works")

        # Layout persists: save, check config.json, reopen fresh.
        win.add_tile("obd", "rpm")
        win._save_config()
        import json
        with open(os.path.join(APP_DIR, "config.json")) as fh:
            saved = json.load(fh)["tiles"]
        assert saved == [{"type": "pod", "key": 1},
                         {"type": "obd", "key": "rpm"}], saved
        win2 = appmod.MainWindow()
        assert len(win2.tiles) == 2
        assert [t.kind for t in win2.tiles] == ["pod", "obd"]
        assert win2.panels[1].label_edit.text() == \
            win.panels[1].label_edit.text()
        win2.close()
        pump(qt_app, 0.3)
        print("ok: tile layout persists across restarts")

        # Put the dashboard back to the 4 pods for the remaining checks.
        win.remove_tile(win.obd_tiles["rpm"])
        for pod in (2, 3, 4):
            win.add_tile("pod", pod)
        assert len(win.tiles) == 4 and len(win.panels) == 4
        # Re-add the OBD tiles for the recording check below.
        win.add_tile("obd", "rpm")
        win.add_tile("obd", "speed")
        pump(qt_app, 1.0)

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
        # Peak events quote the OBD values at that moment.
        obd_events = [line for line in events_txt.splitlines()
                      if "peak" in line and "rpm" in line and "mph" in line]
        assert obd_events, events_txt
        print(f"ok: peak events carry OBD values: {obd_events[0]}")
        # OBD CSV alongside the WAVs, on the same clock.
        csv_path = os.path.join(session, "obd.csv")
        assert os.path.isfile(csv_path), os.listdir(session)
        with open(csv_path) as fh:
            rows = fh.read().strip().splitlines()
        assert rows[0].startswith("wall_time,elapsed_s,rpm,speed_kmh"), rows[0]
        assert len(rows) >= 2, rows
        assert rows[1].split(",")[2].replace(".", "").isdigit(), rows[1]
        print(f"ok: recording wrote obd.csv ({len(rows) - 1} rows)")
        print(f"ok: recording wrote 4 WAVs + events.txt in {session}")

        # Screenshot of the branded dashboard for a visual check.
        shot = os.path.join("/tmp", "dashboard.png")
        win.grab().save(shot)
        print(f"dashboard screenshot: {shot}")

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
        if config_before is None:
            try:
                os.remove(config_path)
            except OSError:
                pass
        else:
            with open(config_path, "wb") as fh:
                fh.write(config_before)


if __name__ == "__main__":
    sys.exit(main())
