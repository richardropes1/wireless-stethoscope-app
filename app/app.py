#!/usr/bin/env python3
"""
Wireless Stethoscope — Windows 11 laptop app.

Listens to four wireless piezo pods (ESP32, ESP-NOW broadcast) via a USB
bridge (ESP32-WROOM-32U) plugged into the laptop. Shows a live spectrum and
level meter per channel, a scrolling waveform for the selected channel with
automatic peak marking, and records all channels to WAV.

Bridge serial protocol (921600 baud, 8-N-1):
    0xAA 0x55 | podId (1-4) | seq (0-255, wraps) | 200 x 8-bit audio samples
    Samples are unsigned, centred at 128, sampled at 16 kHz.

Run from source:  python app.py
Build (Windows):  pyinstaller --onefile --windowed --name WirelessStethoscope app.py
"""

import json
import os
import sys
import threading
import time
import wave
from collections import deque
from datetime import datetime

import numpy as np

from PyQt6.QtCore import Qt, QThread, pyqtSignal, QTimer
from PyQt6.QtWidgets import (
    QApplication, QMainWindow, QWidget, QVBoxLayout, QHBoxLayout, QLabel,
    QPushButton, QComboBox, QSlider, QLineEdit, QListWidget, QStatusBar,
    QFrame, QProgressBar, QMessageBox,
)

import pyqtgraph as pg

from protocol import (
    SAMPLE_RATE, WAVE_SECONDS, FFT_SIZE, CHANNEL_COLORS, DEFAULT_LABELS,
    FrameParser, ChannelState,
)
from recorder import Recorder

try:
    import serial
    import serial.tools.list_ports
    HAVE_SERIAL = True
except ImportError:  # pragma: no cover - serial is a hard dep on Windows
    serial = None
    HAVE_SERIAL = False

try:
    import pyaudio
    HAVE_PYAUDIO = True
except ImportError:
    pyaudio = None
    HAVE_PYAUDIO = False


# ---------------------------------------------------------------- constants
SAMPLE_RATE = 16000          # Hz, matches the pod firmware
PACKET_SAMPLES = 200         # 8-bit samples per ESP-NOW packet (12.5 ms)
FRAME_LEN = 204              # magic(2) + pod(1) + seq(1) + 200 samples
MAGIC = b"\xAA\x55"
WAVE_SECONDS = 10            # waveform history shown for the selected channel
FFT_SIZE = 1024              # samples per spectrum window (64 ms)
CHANNEL_COLORS = {1: "#4cc2ff", 2: "#ffb020", 3: "#3ddc84", 4: "#ff6b81"}
DEFAULT_LABELS = {1: "Pod 1", 2: "Pod 2", 3: "Pod 3", 4: "Pod 4"}
APP_NAME = "Wireless Stethoscope"


def app_dir() -> str:
    """Folder the app / exe lives in; config and recordings go here."""
    if getattr(sys, "frozen", False):
        return os.path.dirname(sys.executable)
    return os.path.dirname(os.path.abspath(__file__))


def config_path() -> str:
    return os.path.join(app_dir(), "config.json")


# ------------------------------------------------------------------- audio
class AudioEngine:
    """Plays the selected channel through the default output device.

    PyAudio is optional: if it cannot be imported or no output device
    exists, the app keeps working (spectra, waveform, recording) and
    reports the problem instead of crashing.
    """

    def __init__(self):
        self.available = HAVE_PYAUDIO
        self.error = ""
        self.volume = 0.8
        self._pa = None
        self._stream = None
        self._buf = deque(maxlen=16384)  # int16 samples waiting to play
        self._lock = threading.Lock()

    def start(self) -> bool:
        if not HAVE_PYAUDIO:
            self.error = "PyAudio is not installed, so there is no sound. " \
                         "Spectra, waveform and recording still work."
            return False
        try:
            self._pa = pyaudio.PyAudio()
            self._stream = self._pa.open(
                format=pyaudio.paInt16, channels=1, rate=SAMPLE_RATE,
                output=True, frames_per_buffer=512,
                stream_callback=self._callback)
            self._stream.start_stream()
            return True
        except Exception as exc:  # no device, device busy, ...
            self.error = f"Could not open the sound output: {exc}"
            return False

    def stop(self):
        try:
            if self._stream is not None:
                self._stream.stop_stream()
                self._stream.close()
        except Exception:
            pass
        try:
            if self._pa is not None:
                self._pa.terminate()
        except Exception:
            pass
        self._stream = None
        self._pa = None
        with self._lock:
            self._buf.clear()

    def feed(self, payload8: bytes):
        """Queue one packet of 8-bit samples for playback."""
        if self._stream is None:
            return
        arr = (np.frombuffer(payload8, dtype=np.uint8).astype(np.int32)
               - 128) * 256
        arr = np.clip(arr * self.volume, -32768, 32767).astype(np.int16)
        with self._lock:
            self._buf.extend(arr.tolist())

    def _callback(self, _in_data, frame_count, _time_info, _status):
        out = np.zeros(frame_count, dtype=np.int16)
        with self._lock:
            n = min(frame_count, len(self._buf))
            for i in range(n):
                out[i] = self._buf.popleft()
        return (out.tobytes(), pyaudio.paContinue)


# ------------------------------------------------------------ serial worker
class SerialWorker(QThread):
    """Reads the bridge in the background and emits parsed packets."""

    packet = pyqtSignal(int, int, bytes)   # pod, seq, payload
    status = pyqtSignal(str)
    disconnected = pyqtSignal()

    def __init__(self, port: str):
        super().__init__()
        self.port = port
        self._stop = False
        self.parser = FrameParser()

    def run(self):
        try:
            ser = serial.Serial(self.port, 921600, timeout=0.2)
        except Exception as exc:
            self.status.emit(f"Could not open {self.port}: {exc}")
            self.disconnected.emit()
            return
        self.status.emit(f"Connected to {self.port} at 921600 baud")
        while not self._stop:
            try:
                data = ser.read(4096)
            except Exception as exc:
                self.status.emit(f"Serial error: {exc}")
                break
            if data:
                for pod, seq, payload in self.parser.feed(data):
                    self.packet.emit(pod, seq, payload)
        try:
            ser.close()
        except Exception:
            pass
        self.disconnected.emit()

    def stop(self):
        self._stop = True
        self.wait(3000)


class DetectWorker(QThread):
    """Finds the bridge: opens each serial port briefly and watches for
    the 'BRIDGE READY' line or a valid audio frame."""

    found = pyqtSignal(str)        # port name
    finished = pyqtSignal()

    def run(self):
        if not HAVE_SERIAL:
            self.finished.emit()
            return
        for info in serial.tools.list_ports.comports():
            port = info.device
            try:
                ser = serial.Serial(port, 921600, timeout=0.2)
            except Exception:
                continue
            parser = FrameParser()
            deadline = time.time() + 1.2
            hit = False
            try:
                while time.time() < deadline:
                    data = ser.read(1024)
                    if not data:
                        continue
                    if b"BRIDGE READY" in data:
                        hit = True
                        break
                    if parser.feed(data):
                        hit = True
                        break
            except Exception:
                hit = False
            finally:
                try:
                    ser.close()
                except Exception:
                    pass
            if hit:
                self.found.emit(port)
                self.finished.emit()
                return
        self.finished.emit()


# ------------------------------------------------------------ channel panel
class ChannelPanel(QFrame):
    """One pod: editable label, level meter, live spectrum, live stats.

    Clicking anywhere on the panel selects that channel for listening
    and for the big waveform display.
    """

    selected = pyqtSignal(int)      # pod id
    label_changed = pyqtSignal(int, str)

    def __init__(self, pod_id: int, color: str, parent=None):
        super().__init__(parent)
        self.pod_id = pod_id
        self.color = color
        self.setFrameShape(QFrame.Shape.StyledPanel)
        self.setObjectName("channelPanel")

        layout = QVBoxLayout(self)
        layout.setContentsMargins(10, 8, 10, 8)
        layout.setSpacing(6)

        head = QHBoxLayout()
        dot = QLabel("●")
        dot.setStyleSheet(f"color: {color}; font-size: 14px;")
        head.addWidget(dot)
        self.label_edit = QLineEdit(DEFAULT_LABELS[pod_id])
        self.label_edit.setObjectName("channelLabel")
        self.label_edit.setToolTip("Channel label — saved automatically")
        self.label_edit.textChanged.connect(self._on_label_changed)
        head.addWidget(self.label_edit, 1)
        self.tag = QLabel(f"CH{pod_id}")
        self.tag.setStyleSheet("color: #9aa3ad; font-weight: bold;")
        head.addWidget(self.tag)
        layout.addLayout(head)

        self.level = QProgressBar()
        self.level.setRange(0, 100)
        self.level.setValue(0)
        self.level.setTextVisible(False)
        self.level.setFixedHeight(10)
        self.level.setStyleSheet(
            f"QProgressBar {{ background: #12141a; border: 1px solid #2c313a; "
            f"border-radius: 5px; }} "
            f"QProgressBar::chunk {{ background: {color}; border-radius: 5px; }}")
        layout.addWidget(self.level)

        self.spectrum = pg.PlotWidget()
        self.spectrum.setBackground("#12141a")
        self.spectrum.setMinimumHeight(120)
        self.spectrum.setXRange(0, SAMPLE_RATE // 2, padding=0)
        self.spectrum.setYRange(-80, 5, padding=0)
        self.spectrum.setLabel("bottom", "Frequency (Hz)")
        self.spectrum.setLabel("left", "Level (dB)")
        self.spectrum.showGrid(x=True, y=True, alpha=0.2)
        self.spectrum.hideButtons()
        self.curve = self.spectrum.plot(
            pen=pg.mkPen(color, width=1.5))
        layout.addWidget(self.spectrum, 1)

        self.stats = QLabel("No signal yet")
        self.stats.setStyleSheet("color: #9aa3ad;")
        layout.addWidget(self.stats)

        self.peak_freq = QLabel("Peak: —")
        self.peak_freq.setStyleSheet("color: #9aa3ad;")
        layout.addWidget(self.peak_freq)

    def _on_label_changed(self, text: str):
        self.label_changed.emit(self.pod_id, text)

    def set_label(self, text: str):
        if self.label_edit.text() != text:
            self.label_edit.setText(text)

    def mousePressEvent(self, event):  # noqa: N802 - Qt naming
        self.selected.emit(self.pod_id)
        super().mousePressEvent(event)

    def set_selected(self, selected: bool):
        if selected:
            self.setStyleSheet(
                "#channelPanel { border: 2px solid #f5a524; border-radius: 8px; "
                "background: #1d2127; }")
        else:
            self.setStyleSheet(
                "#channelPanel { border: 1px solid #2c313a; border-radius: 8px; "
                "background: #1d2127; }")

    def update_spectrum(self, freqs: np.ndarray, mag_db: np.ndarray,
                        peak_hz: float):
        self.curve.setData(freqs, mag_db)
        if peak_hz > 0:
            self.peak_freq.setText(f"Peak: {peak_hz:,.0f} Hz")
        else:
            self.peak_freq.setText("Peak: —")


# ------------------------------------------------------------ waveform view
class WaveformPanel(QWidget):
    """Scrolling time-domain waveform for the selected channel.

    Shows roughly the last 10 seconds, 0 = now at the right-hand edge.
    Peaks above the threshold get a vertical marker line.
    """

    def __init__(self, parent=None):
        super().__init__(parent)
        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        self.plot = pg.PlotWidget()
        self.plot.setBackground("#12141a")
        self.plot.setXRange(-WAVE_SECONDS, 0, padding=0)
        self.plot.setYRange(-100, 100, padding=0)
        self.plot.setLabel("bottom", "Time (seconds, 0 = now)")
        self.plot.setLabel("left", "Amplitude (%)")
        self.plot.showGrid(x=True, y=True, alpha=0.2)
        self.plot.hideButtons()
        self.plot.setClipToView(True)
        self.curve = self.plot.plot(pen=pg.mkPen("#4cc2ff", width=1.2))
        self.curve.setDownsampling(auto=True, method="peak")
        self.zero = pg.InfiniteLine(
            pos=0, angle=0, pen=pg.mkPen("#3a4048", width=1))
        self.plot.addItem(self.zero)
        self._markers = []  # InfiniteLine items currently shown
        layout.addWidget(self.plot, 1)
        self.hint = QLabel(
            "Peaks above the threshold are marked with a vertical line "
            "and logged in the peak-event list.")
        self.hint.setStyleSheet("color: #9aa3ad;")
        layout.addWidget(self.hint)

    def update_trace(self, samples: np.ndarray, markers):
        """Redraw the trace and its peak markers.

        `samples` are normalised floats, oldest first. `markers` is a list
        of (wall_time, peak_pct); their x position is their age in seconds.
        """
        now = time.time()
        n = len(samples)
        if n:
            x = (np.arange(n, dtype=np.float64) - n) / SAMPLE_RATE
            self.curve.setData(x, samples * 100.0)
        else:
            self.curve.setData([], [])
        for item in self._markers:
            self.plot.removeItem(item)
        self._markers = []
        for wall_time, _peak in markers:
            age = now - wall_time
            if age > WAVE_SECONDS + 0.5:
                continue
            line = pg.InfiniteLine(
                pos=-age, angle=90, pen=pg.mkPen("#ff6b81", width=2))
            self.plot.addItem(line)
            self._markers.append(line)


# -------------------------------------------------------------- main window
class MainWindow(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle(APP_NAME)
        self.resize(1280, 860)

        self.config = self._load_config()
        self.channels = {pod: ChannelState(pod) for pod in range(1, 5)}
        for pod, ch in self.channels.items():
            ch.label = self.config.get("labels", {}).get(str(pod),
                                                        DEFAULT_LABELS[pod])
        self.selected = 1
        self.peak_threshold = float(self.config.get("peak_threshold", 70.0))
        self.serial_worker = None
        self.detect_worker = None
        self.recorder = Recorder(app_dir())
        self.audio = AudioEngine()
        self.audio.volume = float(self.config.get("volume", 0.8))
        self._save_timer = QTimer(self)
        self._save_timer.setSingleShot(True)
        self._save_timer.timeout.connect(self._save_config)
        self._rec_seconds = 0
        self._rec_clock = QTimer(self)
        self._rec_clock.timeout.connect(self._tick_rec_clock)

        self._build_ui()
        self._apply_config_to_ui()
        self._start_display_timer()

    # ------------------------------------------------------------ config
    def _load_config(self) -> dict:
        try:
            with open(config_path(), encoding="utf-8") as fh:
                cfg = json.load(fh)
            return cfg if isinstance(cfg, dict) else {}
        except (OSError, ValueError):
            return {}

    def _save_config(self):
        cfg = {
            "labels": {str(p): c.label for p, c in self.channels.items()},
            "port": self.port_combo.currentData(),
            "volume": self.audio.volume,
            "peak_threshold": self.peak_threshold,
        }
        try:
            with open(config_path(), "w", encoding="utf-8") as fh:
                json.dump(cfg, fh, indent=2)
        except OSError:
            pass

    def _schedule_save(self):
        self._save_timer.start(500)

    # ------------------------------------------------------------------ ui
    def _build_ui(self):
        central = QWidget()
        self.setCentralWidget(central)
        root = QVBoxLayout(central)
        root.setContentsMargins(10, 10, 10, 6)
        root.setSpacing(8)

        # ---- top bar
        bar = QHBoxLayout()
        title = QLabel("WIRELESS STETHOSCOPE")
        title.setStyleSheet(
            "font-size: 17px; font-weight: bold; color: #e8eaed;")
        bar.addWidget(title)
        bar.addStretch(1)

        bar.addWidget(QLabel("Bridge port:"))
        self.port_combo = QComboBox()
        self.port_combo.setMinimumWidth(190)
        self.port_combo.setToolTip(
            "USB serial port the bridge is plugged into")
        bar.addWidget(self.port_combo)
        self.refresh_btn = QPushButton("Refresh")
        self.refresh_btn.clicked.connect(self._refresh_ports)
        bar.addWidget(self.refresh_btn)
        self.detect_btn = QPushButton("Detect bridge")
        self.detect_btn.clicked.connect(self._detect_bridge)
        bar.addWidget(self.detect_btn)
        self.connect_btn = QPushButton("Connect")
        self.connect_btn.clicked.connect(self._toggle_connection)
        bar.addWidget(self.connect_btn)

        bar.addWidget(QLabel("Volume:"))
        self.volume_slider = QSlider(Qt.Orientation.Horizontal)
        self.volume_slider.setRange(0, 100)
        self.volume_slider.setValue(int(self.audio.volume * 100))
        self.volume_slider.setFixedWidth(110)
        self.volume_slider.valueChanged.connect(self._on_volume_changed)
        bar.addWidget(self.volume_slider)

        bar.addWidget(QLabel("Peak threshold:"))
        self.threshold_slider = QSlider(Qt.Orientation.Horizontal)
        self.threshold_slider.setRange(50, 95)
        self.threshold_slider.setValue(int(self.peak_threshold))
        self.threshold_slider.setFixedWidth(90)
        self.threshold_slider.setToolTip(
            "Peaks above this level are marked on the waveform and logged")
        self.threshold_slider.valueChanged.connect(
            self._on_threshold_changed)
        bar.addWidget(self.threshold_slider)
        self.threshold_label = QLabel(f"{int(self.peak_threshold)}%")
        bar.addWidget(self.threshold_label)

        self.record_btn = QPushButton("●  Record")
        self.record_btn.setCheckable(True)
        self.record_btn.clicked.connect(self._toggle_recording)
        bar.addWidget(self.record_btn)
        root.addLayout(bar)

        # ---- channel panels
        row = QHBoxLayout()
        self.panels = {}
        for pod in range(1, 5):
            panel = ChannelPanel(pod, CHANNEL_COLORS[pod])
            panel.selected.connect(self._select_channel)
            panel.label_changed.connect(self._on_label_changed)
            panel.set_label(self.channels[pod].label)
            self.panels[pod] = panel
            row.addWidget(panel, 1)
        root.addLayout(row, 1)

        # ---- bottom: waveform + peak events
        bottom = QHBoxLayout()
        wave_box = QFrame()
        wave_box.setObjectName("waveBox")
        wave_layout = QVBoxLayout(wave_box)
        wave_layout.setContentsMargins(10, 8, 10, 8)
        self.wave_title = QLabel("Waveform — Pod 1")
        self.wave_title.setStyleSheet("font-weight: bold;")
        wave_layout.addWidget(self.wave_title)
        self.waveform = WaveformPanel()
        wave_layout.addWidget(self.waveform, 1)
        bottom.addWidget(wave_box, 3)

        events_box = QFrame()
        events_box.setObjectName("eventsBox")
        events_layout = QVBoxLayout(events_box)
        events_layout.setContentsMargins(10, 8, 10, 8)
        events_title = QLabel("Peak events")
        events_title.setStyleSheet("font-weight: bold;")
        events_layout.addWidget(events_title)
        self.event_list = QListWidget()
        self.event_list.setToolTip(
            "Peak events, newest first. Times are wall-clock; "
            "the (rec +MM:SS) offset is where to find the peak in the WAV.")
        events_layout.addWidget(self.event_list, 1)
        self.rec_info = QLabel("Not recording")
        self.rec_info.setStyleSheet("color: #9aa3ad;")
        events_layout.addWidget(self.rec_info)
        bottom.addWidget(events_box, 1)
        root.addLayout(bottom, 2)

        # ---- status bar
        self.status_bar = QStatusBar()
        self.setStatusBar(self.status_bar)
        self.status_bridge = QLabel("Not connected")
        self.status_stats = QLabel("")
        self.status_audio = QLabel("")
        self.status_bar.addWidget(self.status_bridge, 1)
        self.status_bar.addWidget(self.status_stats, 2)
        self.status_bar.addWidget(self.status_audio, 1)

        self._refresh_ports()
        self._select_channel(1)

    def _apply_config_to_ui(self):
        saved_port = self.config.get("port")
        if saved_port:
            idx = self.port_combo.findData(saved_port)
            if idx >= 0:
                self.port_combo.setCurrentIndex(idx)
        if not HAVE_SERIAL:
            self.connect_btn.setEnabled(False)
            self.detect_btn.setEnabled(False)
            self.port_combo.setEnabled(False)
            self.status_bridge.setText(
                "pyserial is missing — reinstall the app")

    def _start_display_timer(self):
        self._display_timer = QTimer(self)
        self._display_timer.timeout.connect(self._update_displays)
        self._display_timer.start(66)  # ~15 updates per second
        self._wave_tick = 0

    # ------------------------------------------------------------- serial
    def _refresh_ports(self):
        current = self.port_combo.currentData()
        self.port_combo.clear()
        if not HAVE_SERIAL:
            return
        for info in serial.tools.list_ports.comports():
            desc = f"{info.device} — {info.description}" if info.description \
                else info.device
            self.port_combo.addItem(desc, info.device)
        if current:
            idx = self.port_combo.findData(current)
            if idx >= 0:
                self.port_combo.setCurrentIndex(idx)

    def _detect_bridge(self):
        if self.detect_worker is not None and self.detect_worker.isRunning():
            return
        self.status_bridge.setText("Detecting bridge…")
        self.detect_btn.setEnabled(False)
        self.detect_worker = DetectWorker()
        self.detect_worker.found.connect(self._on_bridge_found)
        self.detect_worker.finished.connect(self._on_detect_finished)
        self.detect_worker.start()

    def _on_bridge_found(self, port: str):
        idx = self.port_combo.findData(port)
        if idx < 0:
            self._refresh_ports()
            idx = self.port_combo.findData(port)
        if idx >= 0:
            self.port_combo.setCurrentIndex(idx)
        self.status_bridge.setText(f"Bridge found on {port} — press Connect")

    def _on_detect_finished(self):
        self.detect_btn.setEnabled(True)
        if "Detecting" in self.status_bridge.text():
            self.status_bridge.setText(
                "No bridge found — check the USB lead and driver, then "
                "press Detect again")

    def _toggle_connection(self):
        if self.serial_worker is not None and self.serial_worker.isRunning():
            self._disconnect()
        else:
            self._connect()

    def _connect(self):
        port = self.port_combo.currentData()
        if not port:
            QMessageBox.information(
                self, APP_NAME,
                "No serial port selected.\n\nPlug the bridge in, press "
                "Refresh, then Connect. If Windows asks for a driver, "
                "install the CH340 / CP210x driver for the ESP32 board.")
            return
        self.serial_worker = SerialWorker(port)
        self.serial_worker.packet.connect(self._on_packet)
        self.serial_worker.status.connect(self._on_serial_status)
        self.serial_worker.disconnected.connect(self._on_disconnected)
        self.serial_worker.start()
        self.connect_btn.setText("Disconnect")
        if not self.audio.start():
            self.status_audio.setText(self.audio.error)
        self._schedule_save()

    def _disconnect(self):
        if self.serial_worker is not None:
            self.serial_worker.stop()
            self.serial_worker = None
        self.audio.stop()
        self.connect_btn.setText("Connect")
        self.status_bridge.setText("Disconnected")

    def _on_disconnected(self):
        if self.serial_worker is not None:
            self.serial_worker = None
        self.audio.stop()
        self.connect_btn.setText("Connect")
        if "Connected" in self.status_bridge.text():
            self.status_bridge.setText(
                "Bridge disconnected — check the USB lead, then Connect again")

    def _on_serial_status(self, text: str):
        self.status_bridge.setText(text)

    # ------------------------------------------------------------ packets
    def _on_packet(self, pod: int, seq: int, payload: bytes):
        now = time.time()
        ch = self.channels[pod]
        peak = ch.add_packet(seq, payload, now)
        if self.recorder.active:
            self.recorder.write(pod, payload)
        if pod == self.selected:
            self.audio.feed(payload)
        self._peak_update(pod, peak, now)

    def _peak_update(self, pod: int, peak_pct: float, now: float):
        """One log entry per burst: a burst starts when the level crosses
        above the threshold and ends after 0.2 s back below it."""
        ch = self.channels[pod]
        if peak_pct >= self.peak_threshold:
            if not ch.episode_active:
                ch.episode_active = True
                ch.episode_max = peak_pct
                ch.episode_max_time = now
                ch.episode_below_since = 0.0
            else:
                if peak_pct > ch.episode_max:
                    ch.episode_max = peak_pct
                    ch.episode_max_time = now
                ch.episode_below_since = 0.0
        elif ch.episode_active:
            if ch.episode_below_since == 0.0:
                ch.episode_below_since = now
            elif now - ch.episode_below_since >= 0.2:
                ch.episode_active = False
                ch.episode_below_since = 0.0
                if now - ch.last_event_time >= 1.0:
                    self._log_peak_event(pod, ch.episode_max,
                                         ch.episode_max_time)
                    ch.last_event_time = now

    def _log_peak_event(self, pod: int, peak_pct: float, when: float):
        label = self.channels[pod].label
        stamp = datetime.fromtimestamp(when).strftime("%H:%M:%S")
        text = f"{stamp} — CH{pod} ({label}) peak {peak_pct:.0f}%"
        if self.recorder.active:
            offset = int(when - self.recorder.start_time)
            text += f"  (rec +{offset // 60:02d}:{offset % 60:02d})"
            self.recorder.log_event(text)
        self.event_list.insertItem(0, text)
        while self.event_list.count() > 200:
            self.event_list.takeItem(self.event_list.count() - 1)
        ch = self.channels[pod]
        ch.markers.append((when, peak_pct))
        ch.markers = ch.markers[-30:]

    # ------------------------------------------------------------ display
    def _update_displays(self):
        now = time.time()
        freqs = np.fft.rfftfreq(FFT_SIZE, d=1.0 / SAMPLE_RATE)
        for pod, ch in self.channels.items():
            panel = self.panels[pod]
            panel.level.setValue(int(min(100.0, ch.level_peak)))
            age = now - ch.last_packet_time if ch.last_packet_time else 999
            if ch.packets_total == 0:
                panel.stats.setText("No signal yet")
            else:
                panel.stats.setText(
                    f"{ch.packets_per_second(now)} pkt/s  •  "
                    f"dropouts {ch.dropouts}  •  "
                    f"last {age:.1f}s ago" if age < 10 else
                    f"{ch.packets_per_second(now)} pkt/s  •  "
                    f"dropouts {ch.dropouts}  •  silent 10s+")
            recent = ch.recent_samples(FFT_SIZE)
            if len(recent) >= 256:
                windowed = recent * np.hanning(len(recent))
                spec = np.abs(np.fft.rfft(windowed, n=FFT_SIZE))
                mag_db = 20 * np.log10(spec + 1e-9)
                mag_db -= np.max(mag_db)  # peak-normalised: peak = 0 dB
                peak_hz = 0.0
                audible = freqs >= 100
                if np.any(audible):
                    idx = int(np.argmax(np.where(audible, spec, 0)))
                    peak_hz = float(freqs[idx])
                panel.update_spectrum(freqs, mag_db, peak_hz)
        self._wave_tick += 1
        if self._wave_tick % 2 == 0:  # waveform at ~7-8 Hz is plenty
            ch = self.channels[self.selected]
            samples = np.fromiter(ch.samples, dtype=np.float32,
                                  count=len(ch.samples)) \
                if ch.samples else np.empty(0, dtype=np.float32)
            self.waveform.update_trace(samples, list(ch.markers))
        if self.serial_worker is None:
            self.status_stats.setText("")
        else:
            parts = []
            for pod, ch in self.channels.items():
                parts.append(f"CH{pod} {ch.packets_per_second(now)} pkt/s")
            self.status_stats.setText("  •  ".join(parts))

    # ------------------------------------------------------------- ui slots
    def _select_channel(self, pod: int):
        self.selected = pod
        for p, panel in self.panels.items():
            panel.set_selected(p == pod)
        self.wave_title.setText(
            f"Waveform — CH{pod} ({self.channels[pod].label})")

    def _on_label_changed(self, pod: int, text: str):
        self.channels[pod].label = text or DEFAULT_LABELS[pod]
        if self.selected == pod:
            self.wave_title.setText(
                f"Waveform — CH{pod} ({self.channels[pod].label})")
        self._schedule_save()

    def _on_volume_changed(self, value: int):
        self.audio.volume = value / 100.0
        self._schedule_save()

    def _on_threshold_changed(self, value: int):
        self.peak_threshold = float(value)
        self.threshold_label.setText(f"{value}%")
        self._schedule_save()

    def _toggle_recording(self):
        if self.recorder.active:
            self.recorder.stop()
            self.record_btn.setChecked(False)
            self.record_btn.setText("●  Record")
            self._rec_clock.stop()
            self.rec_info.setText("Not recording")
            self.event_list.insertItem(
                0, f"{datetime.now().strftime('%H:%M:%S')} — "
                   f"Recording stopped")
            return
        labels = {p: c.label for p, c in self.channels.items()}
        session_dir = self.recorder.start(labels)
        self.record_btn.setChecked(True)
        self.record_btn.setText("■  Stop recording")
        self._rec_seconds = 0
        self._rec_clock.start(1000)
        self.rec_info.setText(f"● REC 00:00 — {session_dir}")
        text = (f"{self.recorder.start_label} — Recording started "
                f"({session_dir})")
        self.event_list.insertItem(0, text)

    def _tick_rec_clock(self):
        self._rec_seconds += 1
        mins, secs = divmod(self._rec_seconds, 60)
        self.rec_info.setText(
            f"● REC {mins:02d}:{secs:02d} — {self.recorder.session_dir}")

    def closeEvent(self, event):  # noqa: N802 - Qt naming
        self._save_config()
        if self.recorder.active:
            self.recorder.stop()
        if self.serial_worker is not None:
            self.serial_worker.stop()
        self.audio.stop()
        super().closeEvent(event)


def main():
    pg.setConfigOption("background", "#12141a")
    pg.setConfigOption("foreground", "#9aa3ad")
    app = QApplication(sys.argv)
    app.setApplicationName(APP_NAME)
    app.setStyleSheet("""
        QWidget { background: #14161a; color: #e8eaed;
                  font-family: "Segoe UI", sans-serif; font-size: 13px; }
        QFrame#channelPanel, QFrame#waveBox, QFrame#eventsBox {
            border: 1px solid #2c313a; border-radius: 8px;
            background: #1d2127; }
        QPushButton { background: #2a2f38; border: 1px solid #3a4048;
                      border-radius: 6px; padding: 6px 12px; }
        QPushButton:hover { background: #343a45; }
        QPushButton:checked { background: #e5484d; border-color: #e5484d; }
        QPushButton:disabled { color: #6a7078; }
        QComboBox, QLineEdit { background: #12141a; border: 1px solid #3a4048;
                               border-radius: 6px; padding: 4px 8px; }
        QLineEdit#channelLabel { font-weight: bold; }
        QListWidget { background: #12141a; border: 1px solid #2c313a;
                      border-radius: 6px; }
        QStatusBar { color: #9aa3ad; }
        QSlider::groove:horizontal { background: #2c313a; height: 6px;
                                     border-radius: 3px; }
        QSlider::handle:horizontal { background: #f5a524; width: 14px;
                                     border-radius: 7px; margin: -4px 0; }
    """)
    win = MainWindow()
    win.show()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
