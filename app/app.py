#!/usr/bin/env python3
"""
Wireless Stethoscope — Windows 11 laptop app.

Listens to four wireless piezo pods (ESP32, ESP-NOW broadcast) via a USB
bridge (ESP32-WROOM-32U) plugged into the laptop, and to the car's OBD-II
data through the bridge's Bluetooth link to an ELM327 dongle (Vgate iCar2).

The dashboard is a flexible tile grid: pod audio channels (live spectrum
+ level meter, click to listen) and OBD gauges (RPM, speed, temps,
pressures...). Add, close or expand tiles — up to 6 at once, or just one.
A scrolling waveform for the selected channel with automatic peak
marking, and recording of all channels to WAV plus a timestamped OBD
log (obd.csv) on the same clock, so a noise can be matched to revs,
speed and temps.

Bridge serial protocol (921600 baud, 8-N-1):
    0xAA 0x55 | podId (1-4) | seq (0-255, wraps) | 200 x 8-bit samples
    Samples are unsigned, centred at 128, sampled at 16 kHz.
    Between frames the bridge also sends text lines:
      #OBD RPM=2400 SPD=62 CLT=92 IAT=21 TPS=34 LOAD=45 FP=380 MAP=98 MAF=12.3
      #OBDSTAT CONNECTED | SEARCHING | NO_DONGLE | ERROR

Branding: Revolution Remaps (logo embedded in logo_b64.py).
Run from source:  python app.py
Build (Windows):  pyinstaller --onefile --windowed --name WirelessStethoscope app.py
"""

import base64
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
from PyQt6.QtGui import QPixmap, QIcon, QColor
from PyQt6.QtWidgets import (
    QApplication, QMainWindow, QWidget, QVBoxLayout, QHBoxLayout,
    QGridLayout, QLabel, QPushButton, QComboBox, QSlider, QLineEdit,
    QListWidget, QListWidgetItem, QScrollArea, QStatusBar, QFrame,
    QProgressBar, QMessageBox, QMenu,
)

import pyqtgraph as pg

from protocol import (
    SAMPLE_RATE, WAVE_SECONDS, FFT_SIZE, CHANNEL_COLORS, DEFAULT_LABELS,
    FrameParser, ChannelState, ObdState, parse_obd_line,
    parse_obd_status,
)
from recorder import Recorder

try:
    from logo_b64 import LOGO_B64, BRAND_BLUE, BRAND_RED
    HAVE_LOGO = True
except ImportError:  # pragma: no cover - logo module is bundled
    LOGO_B64 = ""
    BRAND_BLUE = "#0562bb"
    BRAND_RED = "#e11e1a"
    HAVE_LOGO = False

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
MAX_TILES = 6                # dashboard holds at most six tiles at once
KMH_TO_MPH = 0.621371

# Global dark theme (Revolution Remaps branding). Applied in main();
# the GUI test applies the same constant so its screenshot is faithful.
APP_STYLESHEET = f"""
    QWidget {{ background: #14161a; color: #e8eaed;
              font-family: "Segoe UI", sans-serif; font-size: 13px; }}
    QFrame#tile, QFrame#waveBox, QFrame#eventsBox {{
        border: 1px solid #2c313a; border-radius: 8px;
        background: #1d2127; }}
    QPushButton {{ background: #2a2f38; border: 1px solid #3a4048;
                  border-radius: 6px; padding: 6px 12px; }}
    QPushButton:hover {{ background: #343a45; }}
    QPushButton#primaryBtn, QPushButton#blueBtn {{
                  background: {BRAND_BLUE}; border-color: {BRAND_BLUE};
                  color: #ffffff; font-weight: bold; }}
    QPushButton#primaryBtn:hover, QPushButton#blueBtn:hover {{
                  background: #1a73e8; }}
    QPushButton#recordBtn {{ background: #3a1518;
                  border: 1px solid {BRAND_RED}; color: #ff9d9a;
                  font-weight: bold; }}
    QPushButton#recordBtn:hover {{ background: #4a1a1e; }}
    QPushButton#recordBtn:checked {{ background: {BRAND_RED};
                  border-color: {BRAND_RED}; color: #ffffff; }}
    QScrollBar:vertical {{ background: #12141a; width: 14px;
                           border-radius: 7px; margin: 0; }}
    QScrollBar::handle:vertical {{ background: #3a4048;
                           border-radius: 7px; min-height: 30px; }}
    QScrollBar::handle:vertical:hover {{ background: {BRAND_BLUE}; }}
    QScrollBar::add-line:vertical, QScrollBar::sub-line:vertical {{
                           height: 0; }}
    QPushButton#tileBtn {{ padding: 2px 8px; font-size: 12px; }}
    QPushButton:disabled {{ color: #6a7078; }}
    QComboBox, QLineEdit {{ background: #12141a; border: 1px solid #3a4048;
                           border-radius: 6px; padding: 4px 8px; }}
    QLineEdit#channelLabel {{ font-weight: bold; }}
    QListWidget {{ background: #12141a; border: 1px solid #2c313a;
                  border-radius: 6px; }}
    QStatusBar {{ color: #9aa3ad; }}
    QSlider::groove:horizontal {{ background: #2c313a; height: 6px;
                                 border-radius: 3px; }}
    QSlider::handle:horizontal {{ background: {BRAND_BLUE}; width: 14px;
                                 border-radius: 7px; margin: -4px 0; }}
"""

# OBD gauge definitions: key -> (title, unit, format, colour, is_speed)
OBD_DEFS = {
    "rpm": ("Engine speed", "rpm", "{:,.0f}", "#4cc2ff", False),
    "speed": ("Vehicle speed", "mph", "{:.0f}", "#ffb020", True),
    "coolant": ("Coolant temp", "°C", "{:.0f}", "#3ddc84", False),
    "intake": ("Intake air temp", "°C", "{:.0f}", "#ff6b81", False),
    "throttle": ("Throttle", "%", "{:.0f}", "#c792ea", False),
    "load": ("Engine load", "%", "{:.0f}", "#4cc2ff", False),
    "fuel_pressure": ("Fuel pressure", "kPa", "{:.0f}", "#ffb020", False),
    "manifold_pressure": ("Manifold pressure", "kPa", "{:.0f}",
                           "#3ddc84", False),
    "maf": ("Air flow (MAF)", "g/s", "{:.1f}", "#ff6b81", False),
}
DEFAULT_TILES = [
    {"type": "pod", "key": 1},
    {"type": "pod", "key": 2},
    {"type": "pod", "key": 3},
    {"type": "pod", "key": 4},
]


def app_dir() -> str:
    """Folder the app / exe lives in; config and recordings go here."""
    if getattr(sys, "frozen", False):
        return os.path.dirname(sys.executable)
    return os.path.dirname(os.path.abspath(__file__))


def config_path() -> str:
    return os.path.join(app_dir(), "config.json")


def load_logo_pixmap():
    """The Revolution Remaps logo as a QPixmap, or None if unavailable."""
    if not HAVE_LOGO:
        return None
    try:
        pix = QPixmap()
        if pix.loadFromData(base64.b64decode(LOGO_B64), "JPG"):
            return pix
    except Exception:
        pass
    return None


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
    obd = pyqtSignal(dict, float)          # OBD values, wall time
    obd_status = pyqtSignal(str)           # CONNECTED | SEARCHING | ...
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
                for line in self.parser.take_lines():
                    values = parse_obd_line(line)
                    if values is not None:
                        self.obd.emit(values, time.time())
                        continue
                    status = parse_obd_status(line)
                    if status is not None:
                        self.obd_status.emit(status)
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


# -------------------------------------------------------------------- tiles
class Tile(QFrame):
    """One dashboard tile: header (title, expand, close) + body.

    Kind is "pod" (key = pod id 1-4) or "obd" (key = OBD gauge key).
    """

    close_requested = pyqtSignal(object)   # self
    expand_requested = pyqtSignal(object)  # self

    def __init__(self, kind: str, key, accent: str, parent=None):
        super().__init__(parent)
        self.kind = kind
        self.key = key
        self.accent = accent
        self.expanded = False
        self._selected = False
        self.setFrameShape(QFrame.Shape.StyledPanel)
        self.setObjectName("tile")

        self.layout = QVBoxLayout(self)
        self.layout.setContentsMargins(10, 8, 10, 8)
        self.layout.setSpacing(6)

        head = QHBoxLayout()
        head.setSpacing(6)
        dot = QLabel("●")
        dot.setStyleSheet(f"color: {accent}; font-size: 13px;")
        head.addWidget(dot)
        self.title_widget = None
        self.head_layout = head
        head.addStretch(1)
        self.expand_btn = QPushButton("Expand")
        self.expand_btn.setObjectName("tileBtn")
        self.expand_btn.setToolTip("Fill the dashboard with this panel")
        self.expand_btn.clicked.connect(
            lambda: self.expand_requested.emit(self))
        head.addWidget(self.expand_btn)
        self.close_btn = QPushButton("×")
        self.close_btn.setObjectName("tileBtn")
        self.close_btn.setToolTip("Close this panel")
        self.close_btn.clicked.connect(
            lambda: self.close_requested.emit(self))
        head.addWidget(self.close_btn)
        self.layout.addLayout(head)

    def set_title_widget(self, widget):
        """Put the title widget (label edit / label) at the head's left."""
        self.title_widget = widget
        self.head_layout.insertWidget(1, widget, 1)

    def _frame_style(self):
        """Tile frame: a coloured top edge in the channel/gauge accent,
        plus a border that shows the tile's state (expanded, selected,
        or plain). Widget-level style, so it wins over the global #tile
        rule."""
        if self.expanded:
            border = f"2px solid {self.accent}"
        elif self._selected:
            border = f"2px solid {BRAND_BLUE}"
        else:
            border = "1px solid #2c313a"
        return ("#tile { border: %s; border-top: 3px solid %s; "
                "border-radius: 8px; background: #1d2127; }"
                % (border, self.accent))

    def set_expanded(self, on: bool):
        self.expanded = on
        self.expand_btn.setText("Restore" if on else "Expand")
        self.expand_btn.setToolTip(
            "Back to the full dashboard" if on
            else "Fill the dashboard with this panel")
        self.setStyleSheet(self._frame_style())


class PodTile(Tile):
    """One pod: editable label, level meter, live spectrum, live stats.

    Clicking anywhere on the tile selects that channel for listening
    and for the big waveform display.
    """

    selected = pyqtSignal(int)      # pod id
    label_changed = pyqtSignal(int, str)

    def __init__(self, pod_id: int, color: str, label: str, parent=None):
        super().__init__("pod", pod_id, color, parent)
        self.pod_id = pod_id

        self.label_edit = QLineEdit(label)
        self.label_edit.setObjectName("channelLabel")
        self.label_edit.setToolTip("Channel label — saved automatically")
        self.label_edit.textChanged.connect(self._on_label_changed)
        self.set_title_widget(self.label_edit)
        tag = QLabel(f"CH{pod_id}")
        tag.setStyleSheet("color: #9aa3ad; font-weight: bold;")
        self.head_layout.insertWidget(2, tag)

        self.level = QProgressBar()
        self.level.setRange(0, 100)
        self.level.setValue(0)
        self.level.setTextVisible(False)
        self.level.setFixedHeight(10)
        self.level.setStyleSheet(
            f"QProgressBar {{ background: #12141a; border: 1px solid #2c313a; "
            f"border-radius: 5px; }} "
            f"QProgressBar::chunk {{ background: {color}; border-radius: 5px; }}")
        self.layout.addWidget(self.level)

        self.spectrum = pg.PlotWidget()
        self.spectrum.setBackground("#12141a")
        self.spectrum.setMinimumHeight(120)
        self.spectrum.setXRange(0, SAMPLE_RATE // 2, padding=0)
        self.spectrum.setYRange(-80, 5, padding=0)
        self.spectrum.setLabel("bottom", "Frequency (Hz)")
        self.spectrum.setLabel("left", "Level (dB)")
        self.spectrum.showGrid(x=True, y=True, alpha=0.2)
        self.spectrum.hideButtons()
        # Display-only: no zoom/pan, so the mouse wheel scrolls the page.
        self.spectrum.setMouseEnabled(x=False, y=False)
        self.curve = self.spectrum.plot(
            pen=pg.mkPen(color, width=1.5))
        self.layout.addWidget(self.spectrum, 1)

        self.stats = QLabel("No signal yet")
        self.stats.setStyleSheet("color: #9aa3ad;")
        self.layout.addWidget(self.stats)

        self.peak_freq = QLabel("Peak: —")
        self.peak_freq.setStyleSheet("color: #9aa3ad;")
        self.layout.addWidget(self.peak_freq)

    def _on_label_changed(self, text: str):
        self.label_changed.emit(self.pod_id, text)

    def set_label(self, text: str):
        if self.label_edit.text() != text:
            self.label_edit.setText(text)

    def mousePressEvent(self, event):  # noqa: N802 - Qt naming
        self.selected.emit(self.pod_id)
        super().mousePressEvent(event)

    def set_selected(self, selected: bool):
        self._selected = selected
        self.setStyleSheet(self._frame_style())

    def update_spectrum(self, freqs: np.ndarray, mag_db: np.ndarray,
                        peak_hz: float):
        self.curve.setData(freqs, mag_db)
        if peak_hz > 0:
            self.peak_freq.setText(f"Peak: {peak_hz:,.0f} Hz")
        else:
            self.peak_freq.setText("Peak: —")


class ObdTile(Tile):
    """One OBD gauge: big live value + unit, e.g. 2,400 rpm."""

    def __init__(self, key: str, parent=None):
        title, _unit, _fmt, color, _speed = OBD_DEFS[key]
        super().__init__("obd", key, color, parent)
        self.obd_key = key
        self._title, self._unit, self._fmt, _, self._is_speed = \
            OBD_DEFS[key]

        name = QLabel(self._title)
        name.setStyleSheet("font-weight: bold; font-size: 14px;")
        self.set_title_widget(name)

        row = QHBoxLayout()
        self.value = QLabel("—")
        self.value.setStyleSheet(
            f"font-size: 30px; font-weight: bold; color: {color};")
        row.addWidget(self.value)
        self.unit = QLabel(self._unit)
        self.unit.setStyleSheet("color: #9aa3ad; font-size: 15px;")
        row.addWidget(self.unit)
        row.addStretch(1)
        self.layout.addLayout(row)
        self.note = QLabel("No OBD data yet")
        self.note.setStyleSheet("color: #9aa3ad;")
        self.layout.addWidget(self.note)
        self.layout.addStretch(1)

    def set_reading(self, value, fresh: bool, age_s: float):
        """Show a reading (already in display units) or the no-data state."""
        if value is None:
            self.value.setText("—")
            self.value.setStyleSheet(
                "font-size: 30px; font-weight: bold; color: #6a7078;")
            self.note.setText("No OBD data yet")
            return
        self.value.setText(self._fmt.format(value))
        if fresh:
            self.value.setStyleSheet(
                f"font-size: 30px; font-weight: bold; color: {self.accent};")
            self.note.setText("Live")
        else:
            self.value.setStyleSheet(
                "font-size: 30px; font-weight: bold; color: #6a7078;")
            self.note.setText(f"Stale — last update {age_s:.0f}s ago")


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
        # Display-only: no zoom/pan, so the mouse wheel scrolls the page.
        self.plot.setMouseEnabled(x=False, y=False)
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
                pos=-age, angle=90, pen=pg.mkPen(BRAND_RED, width=2))
            self.plot.addItem(line)
            self._markers.append(line)


# -------------------------------------------------------------- main window
class MainWindow(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle(APP_NAME + " — Revolution Remaps")
        self.resize(1240, 720)  # fits a 1366x768 laptop screen
        self.setMinimumSize(760, 480)
        logo = load_logo_pixmap()
        if logo is not None:
            self.setWindowIcon(QIcon(logo))

        self.config = self._load_config()
        self.channels = {pod: ChannelState(pod) for pod in range(1, 5)}
        for pod, ch in self.channels.items():
            ch.label = self.config.get("labels", {}).get(str(pod),
                                                        DEFAULT_LABELS[pod])
        self.obd_state = ObdState()
        self.selected = int(self.config.get("selected", 1) or 1)
        if self.selected not in self.channels:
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
        self.tiles = []            # Tile objects, in dashboard order
        self.panels = {}           # pod id -> PodTile (only if on dashboard)
        self.obd_tiles = {}        # OBD key -> ObdTile (only if on dashboard)
        self._expanded = None      # Tile filling the dashboard, or None

        self._build_ui()
        self._restore_tiles(self.config.get("tiles"))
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
            "tiles": [{"type": t.kind, "key": t.key} for t in self.tiles],
            "selected": self.selected,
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

        # ---- branded header
        head = QHBoxLayout()
        logo = load_logo_pixmap()
        if logo is not None:
            badge = QLabel()
            badge.setPixmap(logo.scaledToHeight(
                46, Qt.TransformationMode.SmoothTransformation))
            badge.setStyleSheet(
                "background: #ffffff; border-radius: 8px; padding: 3px 6px;")
            head.addWidget(badge)
        title_box = QVBoxLayout()
        title_box.setContentsMargins(0, 0, 0, 0)
        title_box.setSpacing(0)
        title = QLabel("WIRELESS STETHOSCOPE")
        title.setStyleSheet(
            "font-size: 17px; font-weight: bold; color: #e8eaed;")
        title_box.addWidget(title)
        sub = QLabel("REVOLUTION REMAPS  •  4-channel wireless diagnostics")
        sub.setStyleSheet(
            f"font-size: 11px; font-weight: bold; color: {BRAND_BLUE};")
        title_box.addWidget(sub)
        head.addLayout(title_box)
        head.addStretch(1)
        self.obd_pill = QLabel("No OBD")
        self.obd_pill.setStyleSheet(
            "background: #2a2f38; color: #9aa3ad; border-radius: 10px; "
            "padding: 4px 12px; font-weight: bold;")
        self.obd_pill.setToolTip(
            "OBD link to the car's ELM327 dongle, via the bridge")
        head.addWidget(self.obd_pill)
        root.addLayout(head)

        # ---- controls bar
        bar = QHBoxLayout()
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
        self.detect_btn.setObjectName("blueBtn")
        self.detect_btn.clicked.connect(self._detect_bridge)
        bar.addWidget(self.detect_btn)
        self.connect_btn = QPushButton("Connect")
        self.connect_btn.setObjectName("primaryBtn")
        self.connect_btn.clicked.connect(self._toggle_connection)
        bar.addWidget(self.connect_btn)
        self.add_panel_btn = QPushButton("+ Add panel")
        self.add_panel_btn.setObjectName("blueBtn")
        self.add_panel_btn.setToolTip(
            "Add a pod channel or an OBD gauge to the dashboard "
            f"(max {MAX_TILES} panels)")
        self.add_panel_btn.clicked.connect(self._show_add_panel_menu)
        bar.addWidget(self.add_panel_btn)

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
        self.record_btn.setObjectName("recordBtn")
        self.record_btn.setCheckable(True)
        self.record_btn.clicked.connect(self._toggle_recording)
        bar.addWidget(self.record_btn)
        root.addLayout(bar)

        # ---- dashboard tile grid + bottom panels, inside a vertical
        # scroll area so everything is reachable on a small laptop
        # screen (e.g. 1366x768). The header and controls bar above
        # stay fixed; only this area scrolls (mouse wheel + scrollbar).
        self.scroll = QScrollArea()
        self.scroll.setWidgetResizable(True)
        self.scroll.setHorizontalScrollBarPolicy(
            Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
        self.scroll.setVerticalScrollBarPolicy(
            Qt.ScrollBarPolicy.ScrollBarAsNeeded)
        self.scroll.setFrameShape(QFrame.Shape.NoFrame)
        self.scroll_content = QWidget()
        content = QVBoxLayout(self.scroll_content)
        content.setContentsMargins(0, 0, 0, 0)
        content.setSpacing(8)

        self.dashboard = QWidget()
        self.dashboard_grid = QGridLayout(self.dashboard)
        self.dashboard_grid.setContentsMargins(0, 0, 0, 0)
        self.dashboard_grid.setSpacing(8)
        self.empty_note = QLabel(
            "No panels on the dashboard — use '+ Add panel' to add a "
            "pod channel or an OBD gauge.")
        self.empty_note.setStyleSheet("color: #9aa3ad;")
        self.empty_note.setAlignment(Qt.AlignmentFlag.AlignCenter)
        content.addWidget(self.dashboard, 1)

        # ---- bottom: waveform + peak events
        self.bottom_widget = QWidget()
        bottom = QHBoxLayout(self.bottom_widget)
        bottom.setContentsMargins(0, 0, 0, 0)
        bottom.setSpacing(8)
        self.wave_box = QFrame()
        self.wave_box.setObjectName("waveBox")
        self.wave_box.setMinimumHeight(250)
        wave_layout = QVBoxLayout(self.wave_box)
        wave_layout.setContentsMargins(10, 8, 10, 8)
        self.wave_title = QLabel("Waveform — Pod 1")
        self.wave_title.setStyleSheet("font-weight: bold;")
        wave_layout.addWidget(self.wave_title)
        self.waveform = WaveformPanel()
        wave_layout.addWidget(self.waveform, 1)
        bottom.addWidget(self.wave_box, 3)

        self.events_box = QFrame()
        self.events_box.setObjectName("eventsBox")
        self.events_box.setMinimumHeight(250)
        events_layout = QVBoxLayout(self.events_box)
        events_layout.setContentsMargins(10, 8, 10, 8)
        events_title = QLabel("Peak events")
        events_title.setStyleSheet("font-weight: bold;")
        events_layout.addWidget(events_title)
        self.event_list = QListWidget()
        self.event_list.setToolTip(
            "Peak events, newest first. Times are wall-clock; "
            "the (rec +MM:SS) offset is where to find the peak in the WAV. "
            "OBD values are the revs / temp / speed at that moment.")
        events_layout.addWidget(self.event_list, 1)
        self.rec_info = QLabel("Not recording")
        self.rec_info.setStyleSheet("color: #9aa3ad;")
        events_layout.addWidget(self.rec_info)
        bottom.addWidget(self.events_box, 1)
        content.addWidget(self.bottom_widget, 2)

        self.scroll.setWidget(self.scroll_content)
        root.addWidget(self.scroll, 1)

        # ---- status bar
        self.status_bar = QStatusBar()
        self.setStatusBar(self.status_bar)
        self.status_bridge = QLabel("Not connected")
        self.status_stats = QLabel("")
        self.status_obd = QLabel("")
        self.status_audio = QLabel("")
        self.status_bar.addWidget(self.status_bridge, 1)
        self.status_bar.addWidget(self.status_stats, 2)
        self.status_bar.addWidget(self.status_obd, 1)
        self.status_bar.addWidget(self.status_audio, 1)

        self._refresh_ports()
        self._select_channel(self.selected)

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

    # ------------------------------------------------------------ tiles
    def _valid_tile_spec(self, spec):
        """Clean a saved tile list: known kinds/keys, no duplicates, max 6."""
        out = []
        seen = set()
        for item in spec or []:
            if not isinstance(item, dict):
                continue
            kind, key = item.get("type"), item.get("key")
            if kind == "pod":
                try:
                    key = int(key)
                except (TypeError, ValueError):
                    continue
                if key not in (1, 2, 3, 4):
                    continue
            elif kind == "obd":
                if key not in OBD_DEFS:
                    continue
            else:
                continue
            if (kind, key) in seen:
                continue
            seen.add((kind, key))
            out.append({"type": kind, "key": key})
            if len(out) >= MAX_TILES:
                break
        return out or list(DEFAULT_TILES)

    def _make_tile(self, kind: str, key):
        if kind == "pod":
            tile = PodTile(key, CHANNEL_COLORS[key],
                           self.channels[key].label)
            tile.selected.connect(self._select_channel)
            tile.label_changed.connect(self._on_label_changed)
            self.panels[key] = tile
        else:
            tile = ObdTile(key)
            self.obd_tiles[key] = tile
        tile.close_requested.connect(self._on_tile_close)
        tile.expand_requested.connect(self._on_tile_expand)
        return tile

    def _restore_tiles(self, spec):
        for item in self._valid_tile_spec(spec):
            self.tiles.append(self._make_tile(item["type"], item["key"]))
        self._rebuild_grid()

    def _rebuild_grid(self):
        while self.dashboard_grid.count():
            item = self.dashboard_grid.takeAt(0)
            widget = item.widget()
            if widget is not None:
                widget.setParent(self.dashboard)
                widget.hide()
        self.empty_note.setParent(self.dashboard)
        self.empty_note.hide()
        if not self.tiles:
            self.dashboard_grid.addWidget(self.empty_note, 0, 0)
            self.empty_note.show()
            return
        if self._expanded is not None and self._expanded in self.tiles:
            self._expanded.setParent(self.dashboard)
            self.dashboard_grid.addWidget(self._expanded, 0, 0, 3, 2)
            self._expanded.setVisible(True)
            self._expanded.set_expanded(True)
            return
        self._expanded = None
        for index, tile in enumerate(self.tiles):
            tile.setParent(self.dashboard)
            tile.set_expanded(False)
            tile.setVisible(True)
            self.dashboard_grid.addWidget(tile, index // 2, index % 2)

    def _tile_present(self, kind: str, key) -> bool:
        return any(t.kind == kind and t.key == key for t in self.tiles)

    def add_tile(self, kind: str, key):
        """Add a tile; returns the tile, or None if it cannot be added
        (already present, or the dashboard is full at 6)."""
        if self._tile_present(kind, key):
            return None
        if len(self.tiles) >= MAX_TILES:
            self.status_bar.showMessage(
                f"Dashboard full — close a panel to add another "
                f"({MAX_TILES} max)", 4000)
            return None
        tile = self._make_tile(kind, key)
        self.tiles.append(tile)
        self._rebuild_grid()
        self._schedule_save()
        return tile

    def remove_tile(self, tile):
        if tile not in self.tiles:
            return
        if self._expanded is tile:
            self._expanded = None
        self.tiles.remove(tile)
        if tile.kind == "pod":
            self.panels.pop(tile.key, None)
        else:
            self.obd_tiles.pop(tile.key, None)
        tile.setParent(None)
        tile.deleteLater()
        self._rebuild_grid()
        self._schedule_save()

    def toggle_expand(self, tile):
        if self._expanded is tile:
            self._expanded = None
        else:
            self._expanded = tile
        self._rebuild_grid()

    def _on_tile_close(self, tile):
        self.remove_tile(tile)

    def _on_tile_expand(self, tile):
        self.toggle_expand(tile)

    def _show_add_panel_menu(self):
        if len(self.tiles) >= MAX_TILES:
            self.status_bar.showMessage(
                f"Dashboard full — close a panel to add another "
                f"({MAX_TILES} max)", 4000)
            return
        menu = QMenu(self)
        pod_menu = menu.addMenu("Pod channel")
        for pod in range(1, 5):
            action = pod_menu.addAction(
                f"{self.channels[pod].label} (CH{pod})")
            action.setEnabled(not self._tile_present("pod", pod))
            action.triggered.connect(
                lambda _checked=False, p=pod: self.add_tile("pod", p))
        obd_menu = menu.addMenu("OBD gauge")
        for key, (title, unit, _fmt, _color, _sp) in OBD_DEFS.items():
            action = obd_menu.addAction(f"{title} ({unit})")
            action.setEnabled(not self._tile_present("obd", key))
            action.triggered.connect(
                lambda _checked=False, k=key: self.add_tile("obd", k))
        menu.exec(self.add_panel_btn.mapToGlobal(
            self.add_panel_btn.rect().bottomLeft()))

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
        self.serial_worker.obd.connect(self._on_obd)
        self.serial_worker.obd_status.connect(self._on_obd_status)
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

    def _on_obd(self, values: dict, when: float):
        self.obd_state.update(values, when)
        if self.recorder.active:
            self.recorder.write_obd(values, when)

    def _on_obd_status(self, status: str):
        self.obd_state.set_status(status, time.time())
        self._update_obd_pill()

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

    def _obd_suffix(self, when: float) -> str:
        """OBD values at the moment of a peak, e.g.
        '@ 2,400 rpm, 92°C, 62 mph' — empty string when no fresh data."""
        snap = self.obd_state.snapshot(when)
        parts = []
        if "rpm" in snap:
            parts.append(f"{snap['rpm']:,.0f} rpm")
        if "coolant" in snap:
            parts.append(f"{snap['coolant']:.0f}°C")
        if "speed" in snap:
            parts.append(f"{snap['speed'] * KMH_TO_MPH:.0f} mph")
        return (" @ " + ", ".join(parts)) if parts else ""

    def _add_event_item(self, text: str, color: str = None):
        """Add a line to the peak-event list, colour-coded when given
        (red for peaks, blue for recording start/stop)."""
        item = QListWidgetItem(text)
        if color is not None:
            item.setForeground(QColor(color))
        self.event_list.insertItem(0, item)

    def _log_peak_event(self, pod: int, peak_pct: float, when: float):
        label = self.channels[pod].label
        stamp = datetime.fromtimestamp(when).strftime("%H:%M:%S")
        text = (f"{stamp} — CH{pod} ({label}) peak {peak_pct:.0f}%"
                + self._obd_suffix(when))
        if self.recorder.active:
            offset = int(when - self.recorder.start_time)
            text += f"  (rec +{offset // 60:02d}:{offset % 60:02d})"
            self.recorder.log_event(text)
        self._add_event_item(text, "#ff9aa5")
        while self.event_list.count() > 200:
            self.event_list.takeItem(self.event_list.count() - 1)
        ch = self.channels[pod]
        ch.markers.append((when, peak_pct))
        ch.markers = ch.markers[-30:]

    # ------------------------------------------------------------ display
    def _update_obd_pill(self):
        now = time.time()
        if self.obd_state.connected(now):
            text, style = ("OBD connected",
                           "background: #0d3b1e; color: #3ddc84; "
                           "border: 1px solid #3ddc84;")
        elif self.obd_state.status in ("SEARCHING", "CONNECTED"):
            text, style = ("OBD searching…",
                           "background: #5a3b00; color: #ffb020; "
                           "border: 1px solid #ffb020;")
        elif self.obd_state.status == "ERROR":
            text, style = ("OBD error",
                           "background: #4a1116; color: #ff6b81; "
                           "border: 1px solid #ff6b81;")
        else:
            text, style = ("No OBD",
                           "background: #2a2f38; color: #9aa3ad; "
                           "border: 1px solid #3a4048;")
        self.obd_pill.setText(text)
        self.obd_pill.setStyleSheet(
            style + " border-radius: 10px; padding: 4px 12px; "
            "font-weight: bold;")

    def _update_displays(self):
        now = time.time()
        freqs = np.fft.rfftfreq(FFT_SIZE, d=1.0 / SAMPLE_RATE)
        for pod, ch in self.channels.items():
            panel = self.panels.get(pod)
            if panel is None:
                continue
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
        for key, tile in self.obd_tiles.items():
            _title, _unit, _fmt, _color, is_speed = OBD_DEFS[key]
            value = self.obd_state.values.get(key)
            fresh = self.obd_state.fresh(key, now)
            age = (now - self.obd_state.updated_at[key]
                   if key in self.obd_state.updated_at else 999)
            if value is not None and is_speed:
                value = value * KMH_TO_MPH
            tile.set_reading(value, fresh, age)
        self._update_obd_pill()
        self._wave_tick += 1
        if self._wave_tick % 2 == 0:  # waveform at ~7-8 Hz is plenty
            ch = self.channels[self.selected]
            samples = np.fromiter(ch.samples, dtype=np.float32,
                                  count=len(ch.samples)) \
                if ch.samples else np.empty(0, dtype=np.float32)
            self.waveform.update_trace(samples, list(ch.markers))
        if self.serial_worker is None:
            self.status_stats.setText("")
            self.status_obd.setText("")
        else:
            parts = []
            for pod, ch in self.channels.items():
                parts.append(f"CH{pod} {ch.packets_per_second(now)} pkt/s")
            self.status_stats.setText("  •  ".join(parts))
            snap = self.obd_state.snapshot(now)
            if snap:
                obd_parts = []
                if "rpm" in snap:
                    obd_parts.append(f"{snap['rpm']:,.0f} rpm")
                if "speed" in snap:
                    obd_parts.append(
                        f"{snap['speed'] * KMH_TO_MPH:.0f} mph")
                if "coolant" in snap:
                    obd_parts.append(f"{snap['coolant']:.0f}°C")
                self.status_obd.setText("OBD: " + "  •  ".join(obd_parts))
            else:
                self.status_obd.setText("")

    # ------------------------------------------------------------- ui slots
    def _select_channel(self, pod: int):
        self.selected = pod
        for p, panel in self.panels.items():
            panel.set_selected(p == pod)
        self.wave_title.setText(
            f"Waveform — CH{pod} ({self.channels[pod].label})")
        # Waveform trace follows the selected channel's colour.
        self.waveform.curve.setPen(
            pg.mkPen(CHANNEL_COLORS[pod], width=1.2))
        self._schedule_save()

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
            self._add_event_item(
                f"{datetime.now().strftime('%H:%M:%S')} — "
                "Recording stopped", "#8ec2ff")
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
        self._add_event_item(text, "#8ec2ff")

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
    app.setStyleSheet(APP_STYLESHEET)
    win = MainWindow()
    win.show()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
