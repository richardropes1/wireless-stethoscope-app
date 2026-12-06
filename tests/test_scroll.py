#!/usr/bin/env python3
"""Scroll + colour test for app.py (Richard's T470, 1366x768).

Proves, offscreen, that with a full 6-tile dashboard on a 1366x768
window:
  * the dashboard area actually scrolls (scrollbar has range, setting
    it and the mouse wheel both move the content, and the bottom of
    the page — waveform + peak events — can be reached),
  * the branded header and controls bar stay fixed at the top while
    the dashboard scrolls,
  * the Revolution Remaps colour is applied: blue Connect / Detect /
    Add-panel buttons, red Record button, coloured tile top edges,
    red peak markers, bordered OBD status pill.

Run:  QT_QPA_PLATFORM=offscreen LD_LIBRARY_PATH=<mesa libs> \
      python tests/test_scroll.py
"""
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(HERE)
APP_DIR = os.path.join(REPO, "app")

sys.path.insert(0, APP_DIR)

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from PyQt6.QtCore import QPoint, QPointF, Qt  # noqa: E402
from PyQt6.QtGui import QWheelEvent  # noqa: E402
from PyQt6.QtWidgets import QApplication  # noqa: E402

import app as appmod  # noqa: E402
from app import CHANNEL_COLORS  # noqa: E402
from logo_b64 import BRAND_BLUE, BRAND_RED  # noqa: E402


def pump(app, seconds):
    end = time.time() + seconds
    while time.time() < end:
        app.processEvents()
        time.sleep(0.02)


def main():
    config_path = os.path.join(APP_DIR, "config.json")
    config_before = None
    if os.path.exists(config_path):
        with open(config_path, "rb") as fh:
            config_before = fh.read()
    try:
        qt_app = QApplication(sys.argv)
        qt_app.setStyleSheet(appmod.APP_STYLESHEET)
        win = appmod.MainWindow()
        win.resize(1366, 768)  # Richard's Lenovo T470 screen
        win.show()
        pump(qt_app, 0.8)

        # Full dashboard: 4 pods + 2 OBD gauges = 6 tiles (the max).
        assert len(win.tiles) == 4, len(win.tiles)
        assert win.add_tile("obd", "rpm") is not None
        assert win.add_tile("obd", "speed") is not None
        assert len(win.tiles) == 6
        pump(qt_app, 0.5)

        # ---- scrolling: the content must be taller than the viewport
        bar = win.scroll.verticalScrollBar()
        vp = win.scroll.viewport()
        print(f"viewport {vp.width()}x{vp.height()}, "
              f"content height {win.scroll_content.sizeHint().height()}, "
              f"scroll max {bar.maximum()}")
        assert bar.maximum() > 0, (
            "dashboard does not scroll at 1366x768: content fits, so the "
            "bottom of the page would still be unreachable if it did not")
        print("ok: scrollbar has range at 1366x768 (page is scrollable)")

        # Scroll to the bottom: the peak-events box must come into view
        # and the top tiles must scroll away (content really moves).
        bar.setValue(bar.maximum())
        pump(qt_app, 0.3)
        assert bar.value() == bar.maximum()
        events_bottom = win.events_box.mapTo(
            vp, win.events_box.rect().bottomLeft()).y()
        assert events_bottom <= vp.height(), (
            f"events box bottom ({events_bottom}) still below the "
            f"viewport ({vp.height()}) at max scroll")
        first_top = win.tiles[0].mapTo(vp, QPoint(0, 0)).y()
        assert first_top < 0, "top tile did not scroll away"
        print("ok: scrolling to the bottom reaches waveform + peak events")

        # Mouse wheel over the dashboard moves the scroll bar too
        # (this is what Richard uses — not just the scrollbar handle).
        # (This PyQt6 build has no QTest.mouseWheel, so send the
        # QWheelEvent directly.)
        bar.setValue(0)
        pump(qt_app, 0.3)
        assert bar.value() == 0
        centre = vp.rect().center()
        wheel = QWheelEvent(
            QPointF(centre), QPointF(vp.mapToGlobal(centre)),
            QPoint(0, -240), QPoint(0, -240),
            Qt.MouseButton.NoButton, Qt.KeyboardModifier.NoModifier,
            Qt.ScrollPhase.NoScrollPhase, False)
        QApplication.sendEvent(vp, wheel)
        pump(qt_app, 0.3)
        assert bar.value() > 0, "mouse wheel did not scroll the dashboard"
        print(f"ok: mouse wheel scrolls (bar value now {bar.value()})")

        # Header and controls bar stay fixed while the dashboard scrolls.
        bar.setValue(bar.maximum())
        pump(qt_app, 0.3)
        assert not win.scroll.isAncestorOf(win.obd_pill)
        assert not win.scroll.isAncestorOf(win.connect_btn)
        assert win.obd_pill.isVisible()
        pill_top = win.obd_pill.mapToGlobal(
            win.obd_pill.rect().topLeft()).y()
        assert pill_top < 120, pill_top
        print("ok: header + controls bar stay fixed while scrolling")

        # ---- colour: buttons
        assert win.connect_btn.objectName() == "primaryBtn"
        assert win.detect_btn.objectName() == "blueBtn"
        assert win.add_panel_btn.objectName() == "blueBtn"
        assert win.record_btn.objectName() == "recordBtn"
        sheet = appmod.APP_STYLESHEET
        assert "QPushButton#blueBtn" in sheet and BRAND_BLUE in sheet
        assert "QPushButton#recordBtn" in sheet and BRAND_RED in sheet
        assert "QScrollBar:vertical" in sheet
        print(f"ok: blue buttons (Connect/Detect/Add panel, {BRAND_BLUE}), "
              f"red Record button ({BRAND_RED})")

        # ---- colour: each tile carries its channel/gauge accent as a
        # visible top edge.
        for tile in win.tiles:
            style = tile.styleSheet()
            assert "border-top: 3px solid" in style, style
            assert tile.accent.lower() in style.lower(), style
        print("ok: tile top edges show the channel/gauge accent colours")

        # ---- colour: OBD pill is bordered, peak markers are brand red.
        win._update_obd_pill()
        assert "border: 1px solid" in win.obd_pill.styleSheet(), \
            win.obd_pill.styleSheet()
        win.waveform.update_trace(
            np.zeros(1000, dtype=np.float32), [(time.time(), 85.0)])
        assert win.waveform._markers, "no peak marker drawn"
        marker_pen = win.waveform._markers[0].pen
        assert marker_pen.color().name() == BRAND_RED.lower(), \
            marker_pen.color().name()
        print("ok: bordered OBD pill, red peak markers")

        # Waveform trace follows the selected channel's colour.
        win._select_channel(2)
        curve_pen = win.waveform.curve.opts["pen"]
        assert curve_pen.color().name() == CHANNEL_COLORS[2].lower(), \
            curve_pen.color().name()
        print("ok: waveform trace takes the selected channel colour")

        # Screenshot of the scrolled-to-bottom page for a visual check.
        shot = os.path.join("/tmp", "dashboard_scroll.png")
        win.grab().save(shot)
        print(f"scrolled screenshot: {shot}")

        win.close()
        pump(qt_app, 0.5)
        print("ALL SCROLL TESTS PASSED")
        return 0
    finally:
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
