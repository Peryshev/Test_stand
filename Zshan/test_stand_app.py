"""
Test Stand Telemetry App
========================
Reads NAMED_VALUE_FLOAT MAVLink telemetry (ST_Volt, ST_Amp, ST_Watt,
ST_WTarg, ST_PWM @ 15 Hz), shows a live dark-themed dashboard, and on
"Save Log" writes both together to
~/Desktop/Bat_test_Reports/YYYY-MM-DD/:

  HH-MM-SS_<BatteryName>_Log.csv   (full data, pandas)
  HH-MM-SS_<BatteryName>_Log.pdf   (discharge-curve report, matplotlib)

The main window opens directly (no pre-dialog); connect from the top bar.
Serial only - the bench rig has no other link. The port field will also
accept a raw mavutil target string (udpin:.../tcp:...) for simulator
testing; there's just no dedicated protocol selector for it.
Timestamps use the flight controller's time_boot_ms so elapsed time is the
real measurement time, immune to RC-link buffering bursts.

Usage:
  python test_stand_app.py                          # GUI, connect manually
  python test_stand_app.py COM5 [baud]              # prefill + auto-connect
  python test_stand_app.py udpin:127.0.0.1:14550    # simulator test
  (hidden) --autotest N : auto-connect, record N seconds, save, quit-ready
"""

import math
import os
import re
import sys
import tempfile
import time
from collections import deque
from datetime import datetime
from pathlib import Path

import numpy as np
import pandas as pd
import pyqtgraph as pg

import matplotlib
matplotlib.use("Agg")  # render PDFs without needing a display backend
import matplotlib.pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages

from PyQt5 import QtCore, QtGui, QtWidgets
from pymavlink import mavutil
from serial.tools import list_ports

DEFAULT_BAUD = 115200
WANTED = ["ST_Volt", "ST_Amp", "ST_Watt", "ST_WTarg", "ST_PWM"]
WINDOW = 900  # power-plot buffer (~60 s at 15 Hz, feeds the moving window)

# Power plot: an independent moving window (not X-linked to the voltage
# plot). The newest sample rides the horizontal center, so the visible left
# half (BOTTOM_SPAN_S/2 = 50 s of data) always fits inside the WINDOW
# buffer above. Its job is watching the PI controller work, not reading
# absolute times.
BOTTOM_SPAN_S = 100

# Trailing moving-average window (samples, at 15 Hz) applied to the power
# plot's DISPLAY curves only - raw current-sense noise on ST_Watt otherwise
# dominates the picture at bench power levels (a few W), burying the PID's
# actual tracking behavior. CSV/PDF reporting still uses the unsmoothed
# buffers, so recorded data is unaffected.
WATT_SMOOTH_N = 10

# Same idea for the PDF report's voltage discharge curve - unlike the live
# dashboard (where a wide default time window visually compresses per-
# sample jitter), the report always renders the FULL test at a fixed pixel
# width, so on a short test raw voltage-sense noise shows up as a jagged
# line dominating the actual discharge shape. Display-only, like
# WATT_SMOOTH_N - the CSV keeps the raw ST_Volt values. Kept light
# (matching WATT_SMOOTH_N) on purpose - a heavier window (previously 25,
# ~1.7s) rounded off real multi-second transitions (a sharp sag corner, a
# fast recovery) into a visibly over-filtered curve that no longer matched
# the live view's shape.
VOLT_REPORT_SMOOTH_N = 10

# How long the link must be continuously down before Rec LOG actually goes
# disabled (see Dashboard.on_link) - a flapping link (e.g. the ESP32
# module briefly rebooting) can report "down" dozens of times a second,
# and without this debounce the button used to flicker enabled/disabled
# faster than it could be clicked.
LINK_DOWN_DEBOUNCE_MS = 400

# Status label content/animation, pre- and post-connection - see
# _tick_connecting_animation / _tick_flow_animation.
AWAITING_TEXT = "AWAITING TELEMETRY"
AWAITING_BLINK_MS = 500    # ~1 Hz, matches an old DOS/terminal cursor blink
FLOW_LABEL = "TELEMETRY FLOW"
FLOW_WAVE_WIDTH = 8        # dot positions in the traveling-wave field
FLOW_WAVE_TICK_MS = 150

# Windows has Consolas; macOS doesn't, so fall back to Menlo/Monaco there.
# A monospace font keeps digit widths constant so the live readouts don't
# jitter left/right as their values change.
MONO_FONT = "Consolas, Menlo, Monaco, 'Courier New', monospace"


def _connect_btn_style(font: str) -> str:
    return (
        f"QPushButton {{ background-color: #262626; color: #e0e0e0;"
        f" font-family: {font};"
        " border: 1px solid #444444; border-radius: 2px; padding: 4px 18px; }"
        "QPushButton:hover { background-color: #333333; }")


def _disconnect_btn_style(font: str) -> str:
    return (
        f"QPushButton {{ background-color: #3a2222; color: #e0b0b0;"
        f" font-family: {font};"
        " border: 1px solid #5a3333; border-radius: 2px; padding: 4px 18px; }"
        "QPushButton:hover { background-color: #472828; }")


# Populated by load_custom_font() in main(), before Dashboard() is
# constructed - every f-string below that references MONO_FONT is evaluated
# lazily inside __init__/methods, so it picks up the resolved value.
CONNECT_BTN_STYLE = _connect_btn_style(MONO_FONT)
DISCONNECT_BTN_STYLE = _disconnect_btn_style(MONO_FONT)


def _fonts_dir() -> str:
    """Locate the bundled fonts/ folder across run modes: plain script and
    Windows onedir freeze both put it next to the executable (app_dir()),
    but PyInstaller's macOS BUNDLE step relocates datas into
    Contents/Resources - a sibling of Contents/MacOS, where the executable
    itself actually lives - so that candidate has to be checked too."""
    candidates = [os.path.join(app_dir(), "fonts")]
    if getattr(sys, "frozen", False):
        candidates.append(
            os.path.join(os.path.dirname(app_dir()), "Resources", "fonts"))
    for c in candidates:
        if os.path.isdir(c):
            return c
    return candidates[0]


def load_custom_font() -> str:
    """Load a custom technical monospace font from fonts/*.ttf via
    QFontDatabase and return its family name for use everywhere (dashboard,
    Log Set modal, PDF report text). Falls back to the Consolas/Menlo stack
    if no .ttf has been dropped into fonts/ yet - drop one in and restart,
    no code changes needed. Requires a QApplication to already exist."""
    fonts_dir = _fonts_dir()
    if os.path.isdir(fonts_dir):
        for fname in sorted(os.listdir(fonts_dir)):
            if fname.lower().endswith(".ttf"):
                font_id = QtGui.QFontDatabase.addApplicationFont(
                    os.path.join(fonts_dir, fname))
                families = QtGui.QFontDatabase.applicationFontFamilies(font_id)
                if families:
                    return families[0]
    return MONO_FONT


def custom_font_ttf_path() -> str:
    """Path to the first .ttf in fonts/, or '' if none - used to also point
    matplotlib's font_manager at the same file for PDF text."""
    fonts_dir = _fonts_dir()
    if os.path.isdir(fonts_dir):
        for fname in sorted(os.listdir(fonts_dir)):
            if fname.lower().endswith(".ttf"):
                return os.path.join(fonts_dir, fname)
    return ""

# Voltage plot: starts at a 10-minute x-axis. Trace fills left-to-right;
# if a test runs longer than the current window, the window GROWS (see
# refresh_plots) rather than scrolling, so the full test stays on screen.
VOLT_WINDOW_S = 600
VOLT_WINDOW_MAX_S = 300 * 60  # 5h hard cap, matches the plot's xMax limit
VOLT_WINDOW_GROW = 5 / 3      # "+2/3": each grow step is 1.667x the size
VOLT_BUF_LEN = 20000  # generous cap so long tests don't grow memory unbounded

# Voltage Y-scale: detect LiPo cell count (S) from the first reading of a
# test and lock the axis to it for the rest of the test (see Clear, which
# re-arms detection for a new battery). CELL_DETECT_MIN/MAX_V is a single
# wide per-cell window used only to INFER cell count - wide enough to cover
# both standard (~4.2V/cell max) and HV (~4.35-4.45V/cell max) LiPo without
# needing to tell the chemistries apart. CELL_MAX_V is the standard-LiPo
# per-cell max used to compute the axis ceiling; CELL_TOP_PAD_V's margin
# (~1V/cell for a typical 3-6S pack) already comfortably covers HV packs
# on top of that, so it doesn't need separate handling either.
CELL_DETECT_MIN_V = 3.0
CELL_DETECT_MAX_V = 4.5
CELL_MAX_V = 4.2
CELL_MIN_V = 1.5
CELL_TOP_PAD_V = 3.0

# Betaflight-style cell count for the discharge-curve MARKER labels only
# (separate from _detect_cell_count above, which drives the voltage axis
# autoscale/lock and is left untouched). ceil(V/4.3) is the same convention
# Betaflight OSDs use for cell-count auto-detection.
BETAFLIGHT_CELL_V = 4.3

# --- Discharge-curve marker detection -------------------------------------
# Marker 3 (plateau exit / "knee") is a direct port of the Lua controller's
# deep-knee drop detector (see V1.2.0_HP_lowVcatch_newMathV1/stand_control_
# V1.1.lua, ema_v/ema_dv_dt/DROP_TICKS_REQUIRED) - same alphas and
# thresholds, so the Python-side marker lands on the same event the FC
# itself would disarm on. Marker 2 (plateau entry) is a new, analogous
# detector for the opposite condition (the initial sag settling down);
# it reuses MARKER_ALPHA_V for consistency but its own thresholds are a
# first-pass heuristic - not tuned against real pack data yet, expect to
# adjust MARKER_SAG_* once real test curves are available.
MARKER_ALPHA_V = 0.1
MARKER_ALPHA_DV = 0.05
MARKER_DROP_MULTIPLIER = 5.0
MARKER_MIN_DROP_RATE = 0.25        # V/s - matches the Lua's MIN_DROP_RATE
MARKER_DROP_TICKS_REQUIRED = 4     # ~250ms at 15 Hz, matches the Lua

MARKER_SAG_STABLE_RATE = 0.05      # V/s - the Lua's own "normal drift" band
MARKER_SAG_STABLE_TICKS = 45       # ~3s sustained calm before calling it a plateau
# A "stabilized" reading only counts as PLATEAU if an actual sag (elevated
# fall rate, not just ordinary drift) was seen first - otherwise a battery
# that starts already-partially-discharged (gentle, uniform decline, no
# real sag-then-flatten shape) could trigger a false PLATEAU purely from
# ordinary drift settling under MARKER_SAG_STABLE_RATE. Between the
# "normal drift" band above and the hard-knee threshold (MARKER_MIN_DROP_
# RATE, 0.25 V/s) - clearly faster than steady-state but well short of a
# terminal collapse.
MARKER_SAG_DETECT_RATE = 0.08      # V/s - counts as "a real sag is happening"
MARKER_SAG_DETECT_TICKS = 5        # ~330ms sustained before treating it as genuine
# KNEE also requires a brief calm period (rate back under
# MARKER_SAG_DETECT_RATE) after a real sag before it can arm - otherwise
# the initial sag itself can exceed MARKER_MIN_DROP_RATE and be
# misidentified as the terminal knee. Short relative to
# MARKER_SAG_STABLE_TICKS (PLATEAU's full 3s) - just enough to establish
# "not still mid-sag", not a full plateau confirmation.
MARKER_KNEE_ARM_TICKS = 15         # ~1s calm before KNEE can arm

MARKER_COLORS = {
    "arm": "#ffffff",
    "sag_end": "#00e5ff",
    "knee": "#ff33cc",
}
# Marker lines at 50% opacity so they don't overpower the grid; labels sit
# near the bottom (just above the X axis) instead of competing with the
# curve further up the chart. ARM and PLATEAU are usually close together in
# time (both early in a test) - staggering PLATEAU's label a bit higher
# than ARM/KNEE keeps their text from overlapping when that happens.
MARKER_LINE_OPACITY = 0.5
MARKER_LABEL_Y_POS = {
    "arm": 0.04,
    "sag_end": 0.16,
    "knee": 0.04,
}

# Live Wh/mAh accumulation: Euler/rectangular integration over the dt
# between committed samples - adequate for a 15 Hz live coulomb-counter
# readout (this is NOT what the PDF's energy-density figures use; those
# integrate the recorded, complete series - see save_report).
WH_MAH_RESET_ON_START = True

DEFAULT_LOG_META = {
    "name": "",
    "weight_g": 0.0,
    "cells": 0,
    "v_max": 4.2,
    "v_min": 3.3,
}

REPORT_DIR_NAME = "Bat_test_Reports"


def _sanitize_filename_part(s: str) -> str:
    """Collapses a free-text field (e.g. the Log Set battery name) into
    something safe to embed in a filename on both macOS and Windows -
    spaces/punctuation become underscores. Falls back to a generic label if
    the field is blank (Log Set was never filled in)."""
    s = (s or "").strip()
    s = re.sub(r"[^A-Za-z0-9_-]+", "_", s).strip("_")
    return s or "Battery"


def _betaflight_cell_count(voltage: float) -> int:
    """ceil(V / 4.3) - used only for the marker cell-voltage labels, kept
    separate from _detect_cell_count (the axis-autoscale detector)."""
    return max(1, math.ceil(voltage / BETAFLIGHT_CELL_V))


def _detect_cell_count(voltage: float) -> int:
    """Infer LiPo cell count from a voltage reading taken near the start of
    a test (i.e. assumed reasonably charged, not mid-discharge - the same
    assumption flight controllers/OSDs make for cell-count auto-detection).
    Ambiguous only right at the boundary between adjacent cell counts,
    which is an inherent limit of any voltage-only detection, not specific
    to this implementation."""
    for s in range(1, 15):
        if CELL_DETECT_MIN_V <= voltage / s <= CELL_DETECT_MAX_V:
            return s
    return max(1, round(voltage / 3.8))


class MinutesAxis(pg.AxisItem):
    """Bottom axis for the voltage plot: values are seconds, labels are minutes."""

    def tickStrings(self, values, scale, spacing):
        return [f"{v / 60:.0f}" for v in values]


def _nice_step(span: float, max_ticks: int) -> float:
    """Smallest 'nice' (1/2/5 x 10^n) step so span/step doesn't exceed
    max_ticks - keeps labelled ticks readable at any zoom level instead of
    a fixed step that turns into a wall of numbers on a wide view (or,
    worse, an unbounded gridline count that hangs the UI)."""
    if span <= 0:
        return 1.0
    raw_step = span / max_ticks
    magnitude = 10 ** math.floor(math.log10(raw_step))
    for m in (1, 2, 5, 10):
        step = m * magnitude
        if span / step <= max_ticks:
            return step
    return 10 * magnitude


def _trailing_moving_average(arr: np.ndarray, n: int) -> np.ndarray:
    """Trailing (causal) moving average - each output point averages only
    its own sample and earlier ones, never later ones, so the live/newest
    edge isn't dragged toward zero the way a centered convolution would
    (zero-padding past the last real sample). Ramps up over the first n-1
    points, using however many samples are available so far."""
    if arr.size == 0:
        return arr
    n = max(1, min(n, arr.size))
    csum = np.cumsum(arr, dtype=float)
    out = np.empty_like(csum)
    out[:n] = csum[:n] / np.arange(1, n + 1)
    out[n:] = (csum[n:] - csum[:-n]) / n
    return out


class GridBracketOverlay(pg.GraphicsWidget):
    """Corner-bracket accents drawn as a child item of a ViewBox itself,
    sized to the ViewBox's own rectangle (the actual grid/data area) rather
    than the PlotWidget's outer bounds - so the accents hug the lighter-gray
    grid background specifically, staying clear of the axis tick labels and
    the footer strip below, and track resizes/zoom automatically via
    sigResized (no manual axis-width bookkeeping needed)."""

    def __init__(self, viewbox: pg.ViewBox, color: str = "#6a6a6a", arm: int = 10):
        super().__init__(parent=viewbox)
        self.vb = viewbox
        self.color = color
        self.arm = arm
        self.setZValue(1000)
        viewbox.sigResized.connect(self._sync)
        self._sync()

    def _sync(self):
        self.prepareGeometryChange()
        self.setGeometry(0, 0, self.vb.width(), self.vb.height())

    def boundingRect(self):
        return QtCore.QRectF(0, 0, self.vb.width(), self.vb.height())

    def paint(self, painter, option, widget=None):
        pen = QtGui.QPen(QtGui.QColor(self.color))
        pen.setWidth(1)
        painter.setPen(pen)
        arm = self.arm
        w, h = self.vb.width() - 1, self.vb.height() - 1
        painter.drawLine(QtCore.QPointF(0, 0), QtCore.QPointF(arm, 0))
        painter.drawLine(QtCore.QPointF(0, 0), QtCore.QPointF(0, arm))
        painter.drawLine(QtCore.QPointF(w - arm, 0), QtCore.QPointF(w, 0))
        painter.drawLine(QtCore.QPointF(w, 0), QtCore.QPointF(w, arm))
        painter.drawLine(QtCore.QPointF(0, h - arm), QtCore.QPointF(0, h))
        painter.drawLine(QtCore.QPointF(0, h), QtCore.QPointF(arm, h))
        painter.drawLine(QtCore.QPointF(w - arm, h), QtCore.QPointF(w, h))
        painter.drawLine(QtCore.QPointF(w, h - arm), QtCore.QPointF(w, h))


def _inset_auto_button(plot_widget: pg.PlotWidget, dx: int = 10, dy: int = 10):
    """pyqtgraph pins the small 'A' autoscale button flush to the
    PlotItem's outer bottom-left corner (PlotItem.resizeEvent calls
    autoBtn.setPos(0, y)). Wrap setPos so every reposition (including the
    natural ones pyqtgraph triggers on window resize) lands dx/dy inside
    the grid corner instead, off the boundary line."""
    btn = plot_widget.getPlotItem().autoBtn
    _orig_set_pos = btn.setPos
    btn.setPos = lambda x, y: _orig_set_pos(x + dx, y - dy)


def app_dir() -> str:
    """Folder of the .exe when frozen, of the script otherwise."""
    if getattr(sys, "frozen", False):
        return os.path.dirname(sys.executable)
    return os.path.dirname(os.path.abspath(__file__))


def apply_dark_theme(app: QtWidgets.QApplication):
    """Fusion style + a dark QPalette so native chrome (title bar, menus,
    dialogs) follows the same theme as the hand-styled widgets instead of
    defaulting to the OS light appearance."""
    app.setStyle("Fusion")
    bg = QtGui.QColor("#121212")
    base = QtGui.QColor("#1e1e1e")
    text = QtGui.QColor("#e0e0e0")
    disabled = QtGui.QColor("#777777")
    highlight = QtGui.QColor("#455a64")

    palette = QtGui.QPalette()
    palette.setColor(QtGui.QPalette.Window, bg)
    palette.setColor(QtGui.QPalette.WindowText, text)
    palette.setColor(QtGui.QPalette.Base, base)
    palette.setColor(QtGui.QPalette.AlternateBase, bg)
    palette.setColor(QtGui.QPalette.ToolTipBase, base)
    palette.setColor(QtGui.QPalette.ToolTipText, text)
    palette.setColor(QtGui.QPalette.Text, text)
    palette.setColor(QtGui.QPalette.Button, base)
    palette.setColor(QtGui.QPalette.ButtonText, text)
    palette.setColor(QtGui.QPalette.BrightText, QtGui.QColor("#ff5555"))
    palette.setColor(QtGui.QPalette.Highlight, highlight)
    palette.setColor(QtGui.QPalette.HighlightedText, text)
    palette.setColor(QtGui.QPalette.Disabled, QtGui.QPalette.Text, disabled)
    palette.setColor(QtGui.QPalette.Disabled, QtGui.QPalette.ButtonText, disabled)
    palette.setColor(QtGui.QPalette.Disabled, QtGui.QPalette.WindowText, disabled)
    app.setPalette(palette)


class LogSetDialog(QtWidgets.QDialog):
    """Battery meta-data entry for the PDF report header - name, weight,
    cell count and manufacturer voltage range. Styled to match the main
    dashboard rather than the OS-native dialog look."""

    def __init__(self, parent, meta: dict, font: str):
        super().__init__(parent)
        self.setWindowTitle("Log Set")
        self.setModal(True)
        self.setStyleSheet(
            "QDialog { background-color: #1a1a1a; }"
            f"QLabel {{ color: #e0e0e0; font-family: {font}; font-size: 12px; }}"
            f"QLineEdit, QDoubleSpinBox, QSpinBox {{ min-height: 24px;"
            f" background: #262626; color: #e0e0e0; font-family: {font};"
            " border: 1px solid #444444; border-radius: 2px; padding: 0 6px; }"
            f"QPushButton {{ min-height: 26px; background-color: #2a2a2a;"
            f" color: #e0e0e0; font-family: {font};"
            " border: 1px solid #444444; border-radius: 2px; padding: 0 14px; }"
            "QPushButton:hover { background-color: #383838; }")

        form = QtWidgets.QFormLayout()
        form.setSpacing(10)

        self.name_edit = QtWidgets.QLineEdit(meta.get("name", ""))
        form.addRow("Battery Name", self.name_edit)

        self.weight_spin = QtWidgets.QDoubleSpinBox()
        self.weight_spin.setRange(0, 100000)
        self.weight_spin.setDecimals(1)
        self.weight_spin.setSuffix(" g")
        self.weight_spin.setValue(meta.get("weight_g", 0.0))
        form.addRow("Weight", self.weight_spin)

        self.cells_spin = QtWidgets.QSpinBox()
        self.cells_spin.setRange(0, 20)
        self.cells_spin.setSuffix(" S")
        self.cells_spin.setValue(meta.get("cells", 0))
        form.addRow("Cells", self.cells_spin)

        range_row = QtWidgets.QHBoxLayout()
        self.vmax_spin = QtWidgets.QDoubleSpinBox()
        self.vmax_spin.setRange(0, 6)
        self.vmax_spin.setDecimals(2)
        self.vmax_spin.setSuffix(" V max")
        self.vmax_spin.setValue(meta.get("v_max", 4.2))
        self.vmin_spin = QtWidgets.QDoubleSpinBox()
        self.vmin_spin.setRange(0, 6)
        self.vmin_spin.setDecimals(2)
        self.vmin_spin.setSuffix(" V min")
        self.vmin_spin.setValue(meta.get("v_min", 3.3))
        range_row.addWidget(self.vmax_spin)
        range_row.addWidget(self.vmin_spin)
        form.addRow("Voltage Range", range_row)

        btn_row = QtWidgets.QHBoxLayout()
        btn_row.addStretch(1)
        cancel_btn = QtWidgets.QPushButton("Cancel")
        cancel_btn.clicked.connect(self.reject)
        ok_btn = QtWidgets.QPushButton("Save")
        ok_btn.clicked.connect(self.accept)
        btn_row.addWidget(cancel_btn)
        btn_row.addWidget(ok_btn)

        outer = QtWidgets.QVBoxLayout(self)
        outer.setContentsMargins(18, 18, 18, 14)
        outer.addLayout(form)
        outer.addSpacing(8)
        outer.addLayout(btn_row)

    def values(self) -> dict:
        return {
            "name": self.name_edit.text().strip(),
            "weight_g": self.weight_spin.value(),
            "cells": self.cells_spin.value(),
            "v_max": self.vmax_spin.value(),
            "v_min": self.vmin_spin.value(),
        }


# --------------------------------------------------------------------------
# Data layer — background thread
# --------------------------------------------------------------------------
class MavlinkWorker(QtCore.QThread):
    sample = QtCore.pyqtSignal(dict)          # {name: value, "_tbm": ms}
    status = QtCore.pyqtSignal(str)
    link = QtCore.pyqtSignal(bool)            # connection established / lost
    stats = QtCore.pyqtSignal(float, float, float)  # kbit/s, msg Hz, total B

    def __init__(self, target: str, baud: int = DEFAULT_BAUD):
        super().__init__()
        self.target = target
        self.baud = baud
        self._running = True

    def _open(self):
        t = self.target
        if t.upper().startswith("COM") or t.startswith("/dev/"):
            # Open with DTR/RTS deasserted: the RadioMaster's ESP32 uses these
            # lines as reset/boot pins, so the pyserial default (asserted on
            # open) reboots the transmitter every time we (re)connect.
            import serial as _pyserial
            _orig_serial = _pyserial.Serial
            is_posix = t.startswith("/dev/")

            def _serial_no_reset(port=None, *args, **kwargs):
                s = _orig_serial(None, *args, **kwargs)
                s.dtr = False
                s.rts = False
                s.port = port
                if is_posix:
                    # The ESP32 auto-reset circuit is specifically built so
                    # that DTR+RTS asserted *together* (or deasserted
                    # together) doesn't reset the chip - only a MISMATCH
                    # between them (even a transient one) does. pyserial's
                    # own open() applies our pre-set dtr/rts as two
                    # SEPARATE ioctls (_update_dtr_state/_update_rts_state),
                    # which is exactly such a mismatch window - and it
                    # happens inside open() itself, before this function
                    # gets control back, so re-setting .dtr/.rts afterwards
                    # (the previous attempt) is already too late. Suppress
                    # pyserial's own per-line updates and instead flip both
                    # lines in a single atomic TIOCMSET ioctl right after
                    # opening, so there's no in-between mismatched state at
                    # all. Confirmed on the real mLRS/ESP32 module - see
                    # the history-of-decisions note in CLAUDE.md.
                    s._update_dtr_state = lambda: None
                    s._update_rts_state = lambda: None
                    s.open()
                    try:
                        import fcntl
                        import struct
                        import termios
                        TIOCMSET = getattr(termios, "TIOCMSET", 0x5418)
                        TIOCM_DTR = getattr(termios, "TIOCM_DTR", 0x002)
                        TIOCM_RTS = getattr(termios, "TIOCM_RTS", 0x004)
                        bits = struct.unpack(
                            "I", fcntl.ioctl(s.fd, termios.TIOCMGET, struct.pack("I", 0)))[0]
                        fcntl.ioctl(s.fd, TIOCMSET,
                                    struct.pack("I", bits & ~(TIOCM_DTR | TIOCM_RTS)))
                    except Exception:
                        # Fall back to the (non-atomic) approach if this
                        # particular device doesn't support TIOCM* ioctls.
                        s.dtr = False
                        s.rts = False
                else:
                    s.open()
                return s

            _pyserial.Serial = _serial_no_reset
            try:
                return mavutil.mavlink_connection(t, baud=self.baud)
            finally:
                _pyserial.Serial = _orig_serial
        return mavutil.mavlink_connection(t)

    def run(self):
        master = None
        total_bytes = 0
        win_bytes = 0
        win_msgs = 0
        win_start = time.time()

        while self._running:
            if master is None:
                try:
                    master = self._open()
                    self.status.emit(f"Connected to {self.target}")
                    self.link.emit(True)
                except Exception as e:
                    self.status.emit(f"Connection failed ({e}), retrying ...")
                    for _ in range(20):
                        if not self._running:
                            return
                        time.sleep(0.1)
                    continue

            try:
                msg = master.recv_match(blocking=True, timeout=1)
            except Exception as e:
                self.status.emit(f"Read error ({e}), reconnecting ...")
                self.link.emit(False)
                try:
                    master.close()
                except Exception:
                    pass
                master = None
                continue

            now = time.time()
            if msg is not None:
                try:
                    n = len(msg.get_msgbuf())
                except Exception:
                    n = 0
                total_bytes += n
                win_bytes += n
                if msg.get_type() == "NAMED_VALUE_FLOAT":
                    name = msg.name
                    if isinstance(name, bytes):
                        name = name.decode("ascii", errors="ignore")
                    name = name.rstrip("\x00").strip()
                    if name in WANTED:
                        if name == "ST_PWM":
                            win_msgs += 1  # one full burst per PWM message
                        self.sample.emit({name: float(msg.value),
                                          "_tbm": int(msg.time_boot_ms)})
            else:
                self.status.emit("Waiting for telemetry ...")

            if now - win_start >= 1.0:
                dt = now - win_start
                self.stats.emit(win_bytes * 8.0 / dt / 1000.0,
                                win_msgs / dt, float(total_bytes))
                win_bytes = 0
                win_msgs = 0
                win_start = now

        if master is not None:
            try:
                master.close()
            except Exception:
                pass
        self.link.emit(False)

    def stop(self):
        self._running = False
        self.wait(3000)


# --------------------------------------------------------------------------
# GUI
# --------------------------------------------------------------------------
class Dashboard(QtWidgets.QMainWindow):
    def __init__(self, cli_target: str = "", cli_baud: int = DEFAULT_BAUD,
                 autotest_seconds: float = 0):
        super().__init__()
        self.setWindowTitle("Test Stand Telemetry")
        self.resize(1050, 800)

        # Scrolling-plot buffers (x = seconds from first sample, FC clock)
        self.buffers = {n: deque(maxlen=WINDOW) for n in WANTED}
        self.latest = {n: float("nan") for n in WANTED}
        self.x = deque(maxlen=WINDOW)
        self.first_tbm = None
        self.n_samples = 0
        self._dirty = False
        self.cell_count = None  # set on the first ST_Volt sample; see _lock_voltage_scale

        # Full-test log: list of dicts (fast appends), one row per 15 Hz burst.
        # Telemetry always streams; rows are stored only while recording.
        self.records = []
        self.recording = False
        self.rec_start = None

        self.worker = None
        # Baud has no visual selector (the mLRS/ESP32 link's baud is
        # fixed - see toggle_connection); cli_baud only matters for
        # simulator/scripted invocations that pass one explicitly.
        self._connect_baud = cli_baud
        self._connect_anim_timer = None
        self._connect_cursor_on = True
        self._flow_anim_timer = None
        self._flow_frame = 0
        self._flow_wave = ""
        self._flow_stats_text = "-- Hz  -- kb/s  -- KB"
        # A flapping link (e.g. the module briefly rebooting) can call
        # on_link() dozens of times a second - debounced via a singleShot
        # timer so the status text and Rec LOG's enabled state don't
        # rewrite on every single flap. See on_link/_apply_link_state.
        self._link_debounce_timer = QtCore.QTimer(self)
        self._link_debounce_timer.setSingleShot(True)
        self._link_debounce_timer.timeout.connect(self._apply_link_state)
        self._pending_link_up = False
        self._reconnect_count = 0

        # Battery meta-data for the PDF report header (Log Set modal).
        self.log_meta = dict(DEFAULT_LOG_META)

        # Live Wh/mAh coulomb-counting accumulators - reset at Start/Clear.
        self.total_mah = 0.0
        self.total_wh = 0.0
        self._accum_last_t = None

        # Discharge-curve marker detection state, reset in reset_curve()
        # (Clear) - independent of Rec LOG now, see _init_markers/on_sample.
        # betaflight_cells + marker*_t/*_v are read by save_report() once
        # a test is stopped. marker2/marker3 detection state mirrors the
        # Lua controller's ema_v/ema_dv_dt drop detector - see the MARKER_*
        # constants for the reasoning.
        self.betaflight_cells = None
        self.marker1_t = None
        self.marker1_cellv = None
        self.marker2_t = None
        self.marker2_cellv = None
        self.marker3_t = None
        self.marker3_cellv = None
        self._m_ema_v = 0.0
        self._m_last_v = 0.0
        self._m_ema_dv_dt = 0.0
        self._m_last_t = None
        self._m_drop_ticks = 0
        self._m_drop_was_armed = False
        self._m_episode_was_calm = False
        self._m_stable_ticks = 0
        self._m_seen_sag = False
        self._m_sag_ticks = 0
        self._m_calm_ticks = 0
        # Elapsed-time (volt_x coordinate) offset for when Rec LOG was last
        # pressed - markers are no longer tied to recording, so save_report
        # needs this separately to convert marker times into the CSV's own
        # (recording-relative) Elapsed_s origin. See start_test/save_report.
        self.rec_start_elapsed_s = None

        pg.setConfigOptions(antialias=True)
        central = QtWidgets.QWidget()
        root = QtWidgets.QVBoxLayout(central)
        self.setCentralWidget(central)

        # ---------- connection bar ----------
        conn_box = QtWidgets.QGroupBox()
        conn_box.setStyleSheet(
            f"QGroupBox {{ color: #e0e0e0; background-color: #1a1a1a;"
            " border: 1px solid #333333; border-radius: 2px;"
            " margin-top: 2px; padding-top: 6px; font-weight: bold; }"
            "QLabel { color: #e0e0e0; background-color: #1a1a1a; }"
            f"QComboBox, QLineEdit {{ min-height: 26px; background: #262626;"
            f" color: #e0e0e0; font-family: {MONO_FONT};"
            " border: 1px solid #444444; border-radius: 2px;"
            " padding: 0 6px; }"
            "QComboBox QAbstractItemView { background: #262626; color: #e0e0e0;"
            " selection-background-color: #455a64;"
            " selection-color: #e0e0e0; }"
            f"QPushButton {{ min-height: 26px; background-color: #2a2a2a;"
            f" color: #e0e0e0; font-family: {MONO_FONT};"
            " border: 1px solid #444444; border-radius: 2px;"
            " padding: 0 10px; }"
            "QPushButton:hover { background-color: #383838; }")
        conn = QtWidgets.QHBoxLayout(conn_box)

        # Clear on the far left; Refresh sits with the connection target on
        # the right (link stats moved to the bottom of the side panel).
        self.reset_curve_btn = QtWidgets.QPushButton("Clear")
        self.reset_curve_btn.setToolTip(
            "Clear the live graph and start a fresh session (e.g. after "
            "swapping the battery) without restarting the app.")
        self.reset_curve_btn.clicked.connect(self.reset_curve)
        conn.addWidget(self.reset_curve_btn)

        conn.addStretch(1)
        self.refresh_btn = QtWidgets.QPushButton("Refresh")
        self.refresh_btn.clicked.connect(self.refresh_ports)
        conn.addWidget(self.refresh_btn)

        self.port_combo = QtWidgets.QComboBox()
        self.port_combo.setEditable(True)
        # The mLRS/ESP32 baud is fixed (no dropdown needed - see
        # toggle_connection, which always uses DEFAULT_BAUD), so the port
        # box gets that freed-up width instead: wide enough to actually
        # read the port name (filtered list is normally just the one
        # target device - see refresh_ports).
        self.port_combo.setFixedWidth(260)
        self.port_combo.lineEdit().setAlignment(QtCore.Qt.AlignLeft)
        conn.addWidget(self.port_combo)
        self.conn_btn = QtWidgets.QPushButton("Connect")
        self.conn_btn.setMinimumHeight(26)  # matches the bar's other 26px elements
        self.conn_btn.setStyleSheet(CONNECT_BTN_STYLE)
        self.conn_btn.clicked.connect(self.toggle_connection)
        conn.addWidget(self.conn_btn)
        root.addWidget(conn_box)

        outer = QtWidgets.QHBoxLayout()
        layout = QtWidgets.QVBoxLayout()   # left column: bar + plots
        outer.addLayout(layout, stretch=1)
        root.addLayout(outer, stretch=1)

        # Top bar: status + start/stop buttons
        bar = QtWidgets.QHBoxLayout()
        self.status_label = QtWidgets.QLabel("Not connected")
        self.status_label.setStyleSheet(
            f"color: #aaaaaa; font-family: {MONO_FONT}; font-size: 12px;")
        # Locked to a single line - word wrap let a busy retry-loop status
        # string (or a verbose pyserial exception) expand the label to
        # several lines, flashing/resizing on every update. Long text is
        # elided with "..." instead (full text still in the tooltip) - see
        # _set_status, which is what every status update actually goes
        # through now.
        self.status_label.setWordWrap(False)
        # Ignored: the label must never dictate the window's width from its
        # own text's natural size - it sizes from what's left over instead.
        self.status_label.setSizePolicy(
            QtWidgets.QSizePolicy.Ignored, QtWidgets.QSizePolicy.Preferred)
        bar.addWidget(self.status_label, stretch=1)

        bar.addSpacing(20)
        self.window_edit = QtWidgets.QLineEdit(str(int(VOLT_WINDOW_S / 60)))
        self.window_edit.setFixedWidth(40)
        self.window_edit.setAlignment(QtCore.Qt.AlignCenter)
        self.window_edit.setStyleSheet(
            f"QLineEdit {{ background: #262626; color: #e0e0e0;"
            f" font-family: {MONO_FONT};"
            " border: 1px solid #444444; border-radius: 2px; padding: 2px 4px; }")
        self.window_edit.setToolTip(
            "Type minutes (up to 300 = 5h) and press Enter to change the "
            "voltage plot's visible time range.")
        self.window_edit.returnPressed.connect(self._set_window_minutes)
        bar.addWidget(self.window_edit)
        range_label = QtWidgets.QLabel("Time Range")
        range_label.setStyleSheet(
            f"color: #aaaaaa; font-family: {MONO_FONT}; font-size: 12px;")
        bar.addWidget(range_label)

        btn_style = ("QPushButton {{ background-color: #1a1a1a; color: {0};"
                     f" font-family: {MONO_FONT};"
                     " font-size: 12px; border: 1px solid {1};"
                     " border-radius: 2px; padding: 5px 16px; }}"
                     "QPushButton:hover {{ background-color: #242424; }}"
                     "QPushButton:disabled {{ color: #555555;"
                     " border-color: #333333; }}")

        self.log_set_btn = QtWidgets.QPushButton("Log Set")
        self.log_set_btn.setMinimumHeight(30)
        self.log_set_btn.setStyleSheet(btn_style.format("#9fc4e0", "#2f3f4a"))
        self.log_set_btn.setToolTip(
            "Battery name, weight, cell count and voltage range for the "
            "PDF report header.")
        self.log_set_btn.clicked.connect(self.open_log_set_dialog)
        bar.addWidget(self.log_set_btn)

        self.start_btn = QtWidgets.QPushButton("Rec LOG")
        self.start_btn.setMinimumHeight(30)
        self.start_btn.setStyleSheet(btn_style.format("#7fdb9a", "#2f4a2f"))
        self.start_btn.setEnabled(False)  # enabled once connected
        self.start_btn.clicked.connect(self.start_test)
        bar.addWidget(self.start_btn)

        self.stop_btn = QtWidgets.QPushButton("Save Log")
        self.stop_btn.setMinimumHeight(30)
        self.stop_btn.setStyleSheet(btn_style.format("#e08f8f", "#4a2f2f"))
        self.stop_btn.setEnabled(False)
        self.stop_btn.clicked.connect(self.stop_and_save)
        bar.addWidget(self.stop_btn)
        layout.addLayout(bar)

        # Right side panel: big live readouts
        side = QtWidgets.QVBoxLayout()
        side.setSpacing(10)

        self.rec_label = QtWidgets.QLabel("● LOG")
        self.rec_label.setAlignment(QtCore.Qt.AlignCenter)
        self.rec_label.setStyleSheet(
            f"color: #888888; font-family: {MONO_FONT}; font-size: 16px; font-weight: bold;")
        side.addWidget(self.rec_label)

        def _make_tile(title: str, unit: str, color: str) -> QtWidgets.QLabel:
            """Builds one telemetry tile, adds it to the side panel, and
            returns just its value QLabel (title font shrunk so the
            digital readout stays the visually dominant element)."""
            box = QtWidgets.QFrame()
            box.setStyleSheet(
                "QFrame { background-color: #161616;"
                " border: 1px solid #262626; border-radius: 2px; }")
            v = QtWidgets.QVBoxLayout(box)
            v.setContentsMargins(8, 6, 8, 6)
            t = QtWidgets.QLabel(f"{title} ({unit})")
            t.setAlignment(QtCore.Qt.AlignCenter)
            t.setStyleSheet(
                f"color: {color}; font-family: {MONO_FONT};"
                " font-size: 11px; border: none;")
            t.setWordWrap(True)
            val = QtWidgets.QLabel("--")
            val.setAlignment(QtCore.Qt.AlignCenter)
            val.setStyleSheet(
                f"color: {color}; font-family: {MONO_FONT};"
                " font-size: 25px; font-weight: bold; border: none;")
            v.addWidget(val)
            v.addWidget(t)
            side.addWidget(box)
            return val

        tile_defs = [
            ("ST_Volt", "voltage", "v", "#ff5555"),
            ("ST_Amp", "current", "a", "#5599ff"),
            ("ST_Watt", "power", "w", "#ffa040"),
            ("ST_WTarg", "target", "w", "#55dd77"),
            ("ST_PWM", "pwm", "µs", "#ffee55"),
        ]
        self.tiles = {}
        for key, title, unit, color in tile_defs:
            self.tiles[key] = _make_tile(title, unit, color)

        # Live consumption - not part of WANTED/self.latest (these are
        # accumulated locally, see on_sample), so kept out of self.tiles
        # and updated explicitly in refresh_plots.
        self.mah_tile = _make_tile("consumed", "mAh", "#c792ea")
        self.wh_tile = _make_tile("consumed", "wh", "#82e0aa")

        self.elapsed_label = QtWidgets.QLabel("")
        self.elapsed_label.setAlignment(QtCore.Qt.AlignCenter)
        self.elapsed_label.setStyleSheet("color: #aaaaaa; font-size: 12px;")
        side.addWidget(self.elapsed_label)
        side.addStretch(1)

        # Link stats (kbit/s, Hz, total bytes) no longer get their own
        # side-panel tile - they're folded into the status label's
        # "TELEMETRY FLOW" line once connected, see _render_flow_status.

        side_widget = QtWidgets.QWidget()
        side_widget.setLayout(side)
        side_widget.setFixedWidth(145)  # squeezed slightly, gives the graph more room
        outer.addWidget(side_widget)

        axis_tick_font = QtGui.QFont()
        axis_tick_font.setPointSize(11)
        FOOTER_STYLE = "QFrame { border-top: 1px solid #1c1c1c; }"

        def _footer_label(text: str, color: str) -> QtWidgets.QLabel:
            lbl = QtWidgets.QLabel(text)
            lbl.setStyleSheet(
                f"color: {color}; font-family: {MONO_FONT}; font-size: 16px;"
                " letter-spacing: 1px; border: none;")
            return lbl

        PANEL_STYLE = (
            "QFrame { background-color: #161616;"
            " border: 1px solid #2a2a2a; border-radius: 2px; }")

        # Top plot: Voltage only. No title/left-axis label (reclaims
        # horizontal space) - identified instead by the "Voltage" label in
        # its footer strip below.
        self.top = pg.PlotWidget(axisItems={"bottom": MinutesAxis(orientation="bottom")})
        self.top.setBackground("#1e1e1e")
        self.top.showGrid(x=True, y=True, alpha=0.3)
        self.top.getAxis("bottom").setStyle(tickFont=axis_tick_font)
        self.top.getAxis("left").setStyle(tickFont=axis_tick_font)
        # Neither elapsed time nor battery voltage is ever negative, and
        # realistically never exceeds 5h / 160V - clamp the view so it can't
        # be panned/zoomed (or auto-ranged) past those bounds. Tightened to
        # the actual pack's range once cell count is detected - see
        # _lock_voltage_scale.
        self.top.setLimits(xMin=0, xMax=VOLT_WINDOW_MAX_S, yMin=0, yMax=160)
        self.curve_volt = self.top.plot(pen=pg.mkPen("#ff5555", width=3))
        self.volt_x = deque(maxlen=VOLT_BUF_LEN)
        self.volt_buf = deque(maxlen=VOLT_BUF_LEN)
        # Both axes are driven explicitly (X by refresh_plots/window_edit,
        # Y by cell-count detection) rather than auto-ranged to data.
        self.top.enableAutoRange(axis=pg.ViewBox.XAxis, enable=False)
        self.top.enableAutoRange(axis=pg.ViewBox.YAxis, enable=False)
        self.volt_window_s = VOLT_WINDOW_S
        self.top.setXRange(0, self.volt_window_s, padding=0)
        # Tick spacing recomputed on every range change (zoom/pan/"min
        # range" input) so at most ~18 horizontal / ~14 vertical labels
        # are ever shown at once - a fixed step turned into a wall of
        # numbers on a wide view, and (worse, before these limits existed)
        # an unbounded gridline count that hung the UI.
        self.top.getViewBox().sigXRangeChanged.connect(self._update_top_x_ticks)
        self.top.getViewBox().sigYRangeChanged.connect(self._update_top_y_ticks)
        self._update_top_x_ticks()
        self._update_top_y_ticks()
        _inset_auto_button(self.top)
        GridBracketOverlay(self.top.getViewBox())

        # Discharge-curve markers (arm/start, post-sag plateau entry,
        # pre-knee plateau exit) - created hidden (no position) and
        # populated by _update_markers as they're detected during a test.
        # Lines are drawn at 50% opacity so they don't overpower the grid;
        # all 3 labels sit near the bottom, just above the X axis, rather
        # than competing with the curve itself further up the chart.
        self.marker_lines = {}
        for key in ("arm", "sag_end", "knee"):
            color = QtGui.QColor(MARKER_COLORS[key])
            pen_color = QtGui.QColor(color)
            pen_color.setAlphaF(MARKER_LINE_OPACITY)
            line = pg.InfiniteLine(
                angle=90, movable=False,
                pen=pg.mkPen(pen_color, width=2, style=QtCore.Qt.DashLine),
                label="", labelOpts={
                    "color": color, "position": MARKER_LABEL_Y_POS[key],
                    "fill": (20, 20, 20, 180)})
            line.setVisible(False)
            self.top.addItem(line)
            self.marker_lines[key] = line

        top_footer = QtWidgets.QFrame()
        top_footer.setStyleSheet(FOOTER_STYLE)
        top_footer_layout = QtWidgets.QHBoxLayout(top_footer)
        top_footer_layout.setContentsMargins(2, 6, 2, 0)
        top_footer_layout.addWidget(_footer_label("Voltage", "#e05a5a"))
        top_footer_layout.addStretch(1)

        # Bracket accents are drawn inside the plot's own ViewBox now (see
        # GridBracketOverlay above), so this just needs a plain frame around
        # the plot + footer - no separate wrapper widget for the plot alone.
        top_container = QtWidgets.QFrame()
        top_container.setStyleSheet(PANEL_STYLE)
        top_container_layout = QtWidgets.QVBoxLayout(top_container)
        top_container_layout.setContentsMargins(12, 12, 12, 10)
        top_container_layout.setSpacing(2)
        top_container_layout.addWidget(self.top, stretch=1)
        top_container_layout.addWidget(top_footer)

        # Bottom plot: measured power vs target power - the whole point is
        # watching how closely ST_Watt chases ST_WTarg (the PI controller
        # at work), so it's an INDEPENDENT moving window rather than being
        # X-linked to the voltage plot: the newest sample rides the
        # horizontal center of a BOTTOM_SPAN_S-wide view, and the Y range
        # auto-centers on the two curves (see refresh_plots) so their
        # small relative movements stay big on screen.
        self.bottom = pg.PlotWidget()
        self.bottom.setBackground("#1e1e1e")
        self.bottom.showGrid(x=True, y=True, alpha=0.3)
        self.bottom.getAxis("left").setStyle(tickFont=axis_tick_font)
        self.bottom.getAxis("bottom").setStyle(tickFont=axis_tick_font)
        self.curve_watt = self.bottom.plot(pen=pg.mkPen("#ffa040", width=3))
        self.curve_wtarg = self.bottom.plot(pen=pg.mkPen("#55dd77", width=3))
        # Watts are never negative and realistically never exceed a few
        # hundred here; 10000 is a generous hard ceiling against the same
        # unbounded-zoom risk the top plot's setLimits guards against.
        self.bottom.setLimits(xMin=0, yMin=0, yMax=10000)
        self.bottom.enableAutoRange(axis=pg.ViewBox.XAxis, enable=False)
        self.bottom.enableAutoRange(axis=pg.ViewBox.YAxis, enable=False)
        self.bottom.setXRange(0, BOTTOM_SPAN_S, padding=0)
        self.bottom.getViewBox().sigYRangeChanged.connect(self._update_bottom_y_ticks)
        self.bottom.getViewBox().sigXRangeChanged.connect(self._update_bottom_x_ticks)
        self._update_bottom_y_ticks()
        self._update_bottom_x_ticks()
        _inset_auto_button(self.bottom)
        GridBracketOverlay(self.bottom.getViewBox())

        bottom_footer = QtWidgets.QFrame()
        bottom_footer.setStyleSheet(FOOTER_STYLE)
        bottom_footer_layout = QtWidgets.QHBoxLayout(bottom_footer)
        bottom_footer_layout.setContentsMargins(2, 6, 2, 0)
        watt_vs_label = QtWidgets.QLabel(
            '<span style="color:#ffa040">power (w)</span>'
            ' <span style="color:#888888">vs</span>'
            ' <span style="color:#55dd77">target (w)</span>')
        watt_vs_label.setStyleSheet(
            f"font-family: {MONO_FONT}; font-size: 16px; letter-spacing: 1px;"
            " border: none;")
        bottom_footer_layout.addWidget(watt_vs_label)
        bottom_footer_layout.addStretch(1)

        bottom_container = QtWidgets.QFrame()
        bottom_container.setStyleSheet(PANEL_STYLE)
        bottom_container_layout = QtWidgets.QVBoxLayout(bottom_container)
        bottom_container_layout.setContentsMargins(12, 12, 12, 10)
        bottom_container_layout.setSpacing(2)
        bottom_container_layout.addWidget(self.bottom, stretch=1)
        bottom_container_layout.addWidget(bottom_footer)

        # Voltage is the primary curve (2/3 of the vertical space); power
        # tracking is the secondary one (1/3).
        layout.addWidget(top_container, stretch=2)
        layout.addWidget(bottom_container, stretch=1)
        self.setStyleSheet("QMainWindow, QWidget { background-color: #121212; }")

        self.refresh_ports()

        # Repaint timer (~15 Hz)
        self.timer = QtCore.QTimer()
        self.timer.timeout.connect(self.refresh_plots)
        self.timer.start(66)

        # CLI target: prefill and auto-connect (also used by --autotest).
        # Normally a COM/dev serial port, but MavlinkWorker itself doesn't
        # care - a udpin:/tcp: string typed here connects the same way,
        # for simulator testing without adding a protocol selector back.
        if cli_target:
            self.port_combo.setEditText(cli_target)
            self.toggle_connection()

        if autotest_seconds > 0:
            QtCore.QTimer.singleShot(2000, self.start_test)
            QtCore.QTimer.singleShot(int(autotest_seconds * 1000) + 2000,
                                     self.stop_and_save)

    # ---------------- connection handling ----------------
    def refresh_ports(self):
        self.port_combo.clear()
        for p in list_ports.comports():
            if p.vid is None:
                # No real USB vendor/product ID - system pseudo-ports
                # (Bluetooth-Incoming-Port, debug-console, paired Bluetooth
                # audio devices), never the telemetry radio.
                continue
            # NOT deduped by (vid, pid, serial_number) any more - macOS can
            # list the same physical chip under two /dev/cu.* aliases (e.g.
            # a generic cu.usbserial-XXXX from one driver path and a
            # vendor-specific cu.SLAB_USBtoUART from another), and those two
            # aliases are not always interchangeable in practice - one can
            # behave noticeably worse (low/flaky throughput) than the other
            # depending on which underlying driver macOS attaches. Showing
            # only the alphabetically-first one silently forced a
            # potentially-worse alias; showing both lets the operator keep
            # using whichever one is actually confirmed stable.
            self.port_combo.addItem(f"{p.device} — {p.description}", p.device)

    def _target(self) -> str:
        data = self.port_combo.currentData()
        txt = self.port_combo.currentText().strip()
        # currentData is stale after manual typing → prefer typed text
        if data and txt.startswith(data):
            return data
        return txt.split(" ")[0] if txt else ""

    def toggle_connection(self):
        if self.worker is not None:
            self.disconnect_link()
            return
        target = self._target()
        if not target:
            self._set_status("Select a port / address first.")
            return
        # No baud dropdown - the mLRS/ESP32 link's baud is fixed (a dummy
        # value for the virtual COM port either way, see CLAUDE.md decision
        # #6); self._connect_baud only differs from DEFAULT_BAUD for
        # scripted/simulator invocations that passed one on the CLI.
        self.worker = MavlinkWorker(target, self._connect_baud)
        self.worker.sample.connect(self.on_sample)
        self.worker.status.connect(self._set_status)
        self.worker.link.connect(self.on_link)
        self.worker.stats.connect(self.on_stats)
        self.worker.start()
        self._start_connecting_animation()
        self.conn_btn.setText("Disconnect")
        self.conn_btn.setStyleSheet(DISCONNECT_BTN_STYLE)
        self._set_conn_inputs(False)

    def disconnect_link(self):
        if self.recording:
            self.stop_and_save()
        if self.worker is not None:
            self.worker.stop()
            self.worker = None
        # A deliberate, final, user-initiated disconnect - applied
        # immediately, bypassing on_link's debounce (which exists for
        # transient link flaps, not this).
        self._link_debounce_timer.stop()
        self.start_btn.setEnabled(False)
        self._stop_connecting_animation()
        self._stop_flow_animation()
        self._set_status("Disconnected")
        self.conn_btn.setText("Connect")
        self.conn_btn.setStyleSheet(CONNECT_BTN_STYLE)
        self._set_conn_inputs(True)

    def _set_conn_inputs(self, enabled: bool):
        for w in (self.port_combo, self.refresh_btn):
            w.setEnabled(enabled)

    def on_link(self, up: bool):
        """Only records the latest reported state and (re)arms a single
        debounce timer - never touches the UI directly. A flapping link
        (e.g. the module briefly rebooting) can call this dozens of times
        a second; restarting a singleShot timer on every call means
        _apply_link_state only actually runs once the link has been
        stable for LINK_DOWN_DEBOUNCE_MS, instead of the status text and
        Rec LOG's enabled state rewriting on every single flap (which
        looked like constant glitching and made the button nearly
        unclickable). See disconnect_link for the deliberate, immediate,
        non-debounced path used for a user-initiated disconnect."""
        if not up:
            self._reconnect_count += 1
        self._pending_link_up = up
        self._link_debounce_timer.start(LINK_DOWN_DEBOUNCE_MS)

    def _apply_link_state(self):
        up = self._pending_link_up
        self.start_btn.setEnabled(up and not self.recording)
        if up:
            self._stop_connecting_animation()
            self._flow_stats_text = "-- Hz  -- kb/s  -- KB"
            self._start_flow_animation()
            self._reconnect_count = 0
        else:
            self._stop_flow_animation()
            if self.worker is not None:
                # Link dropped but the worker is still trying (its own
                # reconnect loop) - show the same "awaiting" animation as
                # the initial connect rather than raw retry-spam text.
                self._start_connecting_animation()

    # ---------------- status label: single-line + animations ----------
    def _set_status(self, text: str):
        """All status text funnels through here so the label never grows
        past one line. Connection-lifecycle transients ('Connection
        failed', 'Read error', 'Connected to') are suppressed entirely -
        _apply_link_state (driven by the debounced `link` signal, not
        these raw messages) owns the label for those, so a flapping link
        can't make this rewrite the label on every cycle. Anything else
        (e.g. 'Waiting for telemetry ...') is elided to fit, with the full
        text in a tooltip."""
        if text.startswith(("Connection failed", "Read error", "Connected to")):
            self.status_label.setToolTip(text)
            return
        self._stop_connecting_animation()
        self._stop_flow_animation()
        fm = self.status_label.fontMetrics()
        width = max(self.status_label.width(), 300)
        elided = fm.elidedText(text, QtCore.Qt.ElideRight, width)
        self.status_label.setText(elided)
        self.status_label.setToolTip(text)

    def _start_connecting_animation(self):
        """Pre-connection: an old DOS/terminal-style blinking block cursor
        after 'AWAITING TELEMETRY', instead of running dots."""
        if self._connect_anim_timer is None:
            self._connect_anim_timer = QtCore.QTimer(self)
            self._connect_anim_timer.timeout.connect(
                self._tick_connecting_animation)
        if self._connect_anim_timer.isActive():
            # Already animating - a rapid link flap re-triggering this
            # must NOT reset it, or the label would rewrite dozens of
            # times a second (looking like a "glitch") instead of a
            # steady blink.
            return
        self._connect_cursor_on = True
        self._connect_anim_timer.start(AWAITING_BLINK_MS)
        self._tick_connecting_animation()

    def _tick_connecting_animation(self):
        self._connect_cursor_on = not self._connect_cursor_on
        cursor = "▊" if self._connect_cursor_on else " "
        self.status_label.setText(AWAITING_TEXT + cursor)
        # Reconnect count is diagnostic, not shown in the main text - if
        # this climbs fast, the link is flapping (see CLAUDE.md's USB
        # brownout / DTR-RTS notes) rather than genuinely just slow to pair.
        self.status_label.setToolTip(
            f"{self._reconnect_count} reconnect attempt(s) this session"
            if self._reconnect_count else "")

    def _stop_connecting_animation(self):
        if self._connect_anim_timer is not None:
            self._connect_anim_timer.stop()

    def _start_flow_animation(self):
        """Post-connection: 'TELEMETRY FLOW' plus an old-school traveling
        dot-wave, followed by the live Hz/kb-s/total stats inline - these
        no longer get their own side-panel tile, see on_stats."""
        if self._flow_anim_timer is None:
            self._flow_anim_timer = QtCore.QTimer(self)
            self._flow_anim_timer.timeout.connect(self._tick_flow_animation)
        self._flow_frame = 0
        self._flow_anim_timer.start(FLOW_WAVE_TICK_MS)
        self._tick_flow_animation()

    def _tick_flow_animation(self):
        # Plain "." / "o" / "O" instead of unicode dot variants (middle
        # dot, bullet operator, bullet) - those render at near-identical
        # weight in the app's monospace font, so the "wave" wasn't visible.
        # Letter/period size steps are unambiguous in any monospace font.
        self._flow_frame = (self._flow_frame + 1) % FLOW_WAVE_WIDTH
        dots = ["."] * FLOW_WAVE_WIDTH
        for offset, ch in ((-2, "."), (-1, "o"), (0, "O"), (1, "o"), (2, ".")):
            dots[(self._flow_frame + offset) % FLOW_WAVE_WIDTH] = ch
        self._flow_wave = "".join(dots)
        self._render_flow_status()

    def _stop_flow_animation(self):
        if self._flow_anim_timer is not None:
            self._flow_anim_timer.stop()

    def _render_flow_status(self):
        self.status_label.setText(
            f"{FLOW_LABEL}  {self._flow_wave}  {self._flow_stats_text}")
        self.status_label.setToolTip("")

    def on_stats(self, kbps: float, hz: float, total: float):
        if total >= 1048576:
            tot = f"{total / 1048576:.1f} MB"
        else:
            tot = f"{total / 1024:.1f} KB"
        self._flow_stats_text = f"{hz:.1f}Hz  {kbps:.1f}kb/s  {tot}"
        if self._flow_anim_timer is not None and self._flow_anim_timer.isActive():
            self._render_flow_status()

    # ---------------- Log Set (battery meta-data) ----------------
    def open_log_set_dialog(self):
        dlg = LogSetDialog(self, self.log_meta, MONO_FONT)
        if dlg.exec_() == QtWidgets.QDialog.Accepted:
            self.log_meta = dlg.values()

    # ---------------- adaptive tick spacing ----------------
    def _update_top_x_ticks(self, *_args):
        xmin, xmax = self.top.getViewBox().viewRange()[0]
        step_min = _nice_step(max((xmax - xmin) / 60.0, 1e-6), 18)
        self.top.getAxis("bottom").setTickSpacing(
            major=step_min * 60, minor=step_min * 60 / 5)

    def _update_top_y_ticks(self, *_args):
        ymin, ymax = self.top.getViewBox().viewRange()[1]
        step = _nice_step(max(ymax - ymin, 1e-6), 14)
        self.top.getAxis("left").setTickSpacing(major=step, minor=step / 5)

    def _update_bottom_y_ticks(self, *_args):
        ymin, ymax = self.bottom.getViewBox().viewRange()[1]
        step = _nice_step(max(ymax - ymin, 1e-6), 14)
        self.bottom.getAxis("left").setTickSpacing(major=step, minor=step / 5)

    def _update_bottom_x_ticks(self, *_args):
        xmin, xmax = self.bottom.getViewBox().viewRange()[0]
        step = _nice_step(max(xmax - xmin, 1e-6), 12)
        self.bottom.getAxis("bottom").setTickSpacing(major=step, minor=step / 5)

    def _lock_voltage_scale(self, voltage: float):
        """Detect cell count from the first voltage reading of a test and
        fix the voltage axis to it for the rest of the test - re-armed by
        Clear (reset_curve) for the next battery."""
        self.cell_count = _detect_cell_count(voltage)
        y_max = self.cell_count * CELL_MAX_V + CELL_TOP_PAD_V
        y_min = self.cell_count * CELL_MIN_V
        self.top.setLimits(yMin=y_min, yMax=y_max)
        self.top.setYRange(y_min, y_max, padding=0)

    def _init_markers(self, voltage: float, elapsed_t: float):
        """Arms marker detection (ARM + the live PLATEAU/KNEE detectors) on
        the first ST_Volt sample of a session - independent of Rec LOG, so
        the discharge-curve markers are visible on the live graph purely
        from watching telemetry, whether or not a test is being recorded
        for a report. Re-armed by Clear (reset_curve), same as cell-count
        detection."""
        self.betaflight_cells = _betaflight_cell_count(voltage)
        self.marker1_t = elapsed_t
        self.marker1_cellv = voltage / self.betaflight_cells
        line = self.marker_lines["arm"]
        line.setPos(self.marker1_t)
        line.label.setText(f"ARM\n{self.marker1_cellv:.2f}V/cell")
        line.setVisible(True)

    # ---------------- data handling ----------------
    def on_sample(self, data: dict):
        tbm = data.pop("_tbm", None)
        self.latest.update(data)

        # Voltage curve: append the instant ST_Volt itself arrives, independent
        # of the rest of the burst — tiles update per-sample too, so the graph
        # must not wait on ST_PWM (which may lag or drop and freeze the plot).
        if "ST_Volt" in data:
            if self.cell_count is None:
                self._lock_voltage_scale(data["ST_Volt"])
            if tbm is not None:
                if self.first_tbm is None or tbm < self.first_tbm:
                    self.first_tbm = tbm  # also handles FC reboot
                self.volt_x.append((tbm - self.first_tbm) / 1000.0)
            else:
                self.volt_x.append(time.time())
            self.volt_buf.append(data["ST_Volt"])
            if self.betaflight_cells is None:
                self._init_markers(data["ST_Volt"], self.volt_x[-1])
            self._update_markers(self.volt_x[-1], data["ST_Volt"])
            self._dirty = True

        # ST_PWM is the last variable of each 15 Hz burst → commit one row
        if "ST_PWM" in data:
            self.n_samples += 1
            if tbm is not None:
                if self.first_tbm is None or tbm < self.first_tbm:
                    self.first_tbm = tbm  # also handles FC reboot
                self.x.append((tbm - self.first_tbm) / 1000.0)
            else:
                self.x.append(float(self.n_samples))
            for n in WANTED:
                self.buffers[n].append(self.latest[n])
            if self.recording:
                amp, watt = self.latest["ST_Amp"], self.latest["ST_Watt"]
                if self._accum_last_t is not None and amp == amp and watt == watt:
                    dt_h = (self.x[-1] - self._accum_last_t) / 3600.0
                    if dt_h > 0:
                        self.total_mah += amp * dt_h * 1000.0
                        self.total_wh += watt * dt_h
                self._accum_last_t = self.x[-1]
                row = {"Timestamp":
                       datetime.now().isoformat(timespec="milliseconds"),
                       "TimeBootMs": tbm}
                row.update({n: self.latest[n] for n in WANTED})
                self.records.append(row)
            self._dirty = True

    def _update_markers(self, t: float, v: float):
        """Incremental detector for the 3 discharge-curve markers, run once
        per ST_Volt sample once a session is armed (see _init_markers) -
        independent of whether recording is active. Marker 3 (knee) is a
        direct port of the Lua controller's deep-knee drop detector (ema_v/
        ema_dv_dt/DROP_TICKS_REQUIRED - see MARKER_* constants); marker 2
        (plateau entry) is a new, symmetric detector for the calm-down
        after the initial sag, sharing the same EMA-smoothed rate signal."""
        if self._m_last_t is None:
            self._m_ema_v = v
            self._m_last_v = v
            self._m_last_t = t
            return
        dt = t - self._m_last_t
        self._m_last_t = t
        if dt <= 0 or v <= 1.0:
            return

        self._m_ema_v += MARKER_ALPHA_V * (v - self._m_ema_v)
        rate = (self._m_last_v - self._m_ema_v) / dt  # positive = falling
        self._m_last_v = self._m_ema_v
        cells = self.betaflight_cells or 1

        # Shared sag-episode tracking, feeding both the KNEE-arming check
        # below and the PLATEAU precondition further down. Guards against a
        # battery that starts already partially discharged, where an
        # ordinary gentle decline could otherwise settle under
        # MARKER_SAG_STABLE_RATE on its own and look like a false
        # "post-sag plateau" (or arm KNEE) with no real sag before it.
        # Runs BEFORE the KNEE block so an elevated-rate episode's "was it
        # calm before this started" snapshot is captured at the moment rate
        # FIRST crosses the (lower) MARKER_SAG_DETECT_RATE bar - a ramping
        # rate crosses that before it crosses the (higher) MARKER_MIN_DROP_
        # RATE bar the KNEE block itself watches for, so capturing at the
        # KNEE block's own drop-start would already be too late: this same
        # episode's ramp-up would have already zeroed _m_calm_ticks below.
        if rate > MARKER_SAG_DETECT_RATE:
            if self._m_sag_ticks == 0:
                self._m_episode_was_calm = (
                    self._m_seen_sag and self._m_calm_ticks >= MARKER_KNEE_ARM_TICKS)
            self._m_sag_ticks += 1
            # Only reset the calm counter once this episode is actually
            # CONFIRMED (sustained MARKER_SAG_DETECT_TICKS) - real telemetry
            # is noisy enough that a brief 1-2 tick crossing of the low
            # MARKER_SAG_DETECT_RATE bar happens often during an otherwise
            # calm decline; zeroing calm_ticks on every such blip (as the
            # previous version did) meant it could go long stretches never
            # reaching MARKER_KNEE_ARM_TICKS, permanently blocking KNEE from
            # ever arming even after a long, genuinely calm plateau.
            if self._m_sag_ticks >= MARKER_SAG_DETECT_TICKS:
                self._m_seen_sag = True
                self._m_calm_ticks = 0
        else:
            self._m_sag_ticks = 0
            if self._m_seen_sag:
                self._m_calm_ticks += 1

        # KNEE is only eligible once we've seen a sag that has since calmed
        # down for a bit - otherwise the very first loading transient
        # (voltage sagging the instant load is applied) can itself exceed
        # MARKER_MIN_DROP_RATE and get misidentified as the terminal knee.
        if self.marker3_t is None:
            if 0 < rate < 0.05:
                self._m_ema_dv_dt += MARKER_ALPHA_DV * (rate - self._m_ema_dv_dt)
            hard_drop = (self._m_ema_dv_dt > 0.001
                         and rate > self._m_ema_dv_dt * MARKER_DROP_MULTIPLIER
                         and rate > MARKER_MIN_DROP_RATE)
            if hard_drop:
                if self._m_drop_ticks == 0:
                    self._m_drop_was_armed = self._m_episode_was_calm
                self._m_drop_ticks += 1
                if (self._m_drop_ticks >= MARKER_DROP_TICKS_REQUIRED
                        and self._m_drop_was_armed):
                    self.marker3_t = t
                    self.marker3_cellv = v / cells
                    line = self.marker_lines["knee"]
                    line.setPos(t)
                    line.label.setText(f"KNEE\n{self.marker3_cellv:.2f}V/cell")
                    line.setVisible(True)
            else:
                self._m_drop_ticks = 0

        if (self.marker2_t is None and self.marker1_cellv is not None
                and self._m_seen_sag):
            if abs(rate) < MARKER_SAG_STABLE_RATE:
                self._m_stable_ticks += 1
                if self._m_stable_ticks >= MARKER_SAG_STABLE_TICKS:
                    self.marker2_t = t
                    self.marker2_cellv = v / cells
                    line = self.marker_lines["sag_end"]
                    line.setPos(t)
                    line.label.setText(f"PLATEAU\n{self.marker2_cellv:.2f}V/cell")
                    line.setVisible(True)
            else:
                self._m_stable_ticks = 0

    def refresh_plots(self):
        if not self._dirty:
            return
        self._dirty = False
        self.curve_volt.setData(np.fromiter(self.volt_x, float),
                                 np.fromiter(self.volt_buf, float))
        t_now = self.volt_x[-1] if self.volt_x else 0.0
        # Grow the window instead of scrolling once the test outruns it, so
        # the whole run stays visible from t=0 rather than losing the start
        # off the left edge. "+2/3": each step is 5/3 of the previous size.
        if t_now >= self.volt_window_s:
            self.volt_window_s = min(
                self.volt_window_s * VOLT_WINDOW_GROW, VOLT_WINDOW_MAX_S)
            self.window_edit.setText(str(int(self.volt_window_s / 60)))
        self.top.setXRange(0, self.volt_window_s, padding=0)
        x = np.fromiter(self.x, dtype=float)
        watt_raw = np.fromiter(self.buffers["ST_Watt"], float)
        wtarg_raw = np.fromiter(self.buffers["ST_WTarg"], float)
        watt = _trailing_moving_average(watt_raw, WATT_SMOOTH_N)
        wtarg = _trailing_moving_average(wtarg_raw, WATT_SMOOTH_N)
        self.curve_watt.setData(x, watt)
        self.curve_wtarg.setData(x, wtarg)
        if x.size:
            # Newest sample rides the horizontal center of the power plot.
            lo = max(0.0, x[-1] - BOTTOM_SPAN_S / 2.0)
            self.bottom.setXRange(lo, lo + BOTTOM_SPAN_S, padding=0)
            # Auto-center Y on the two (smoothed) curves, quantized to a
            # nice step so the scale snaps between grid positions instead
            # of jittering on every sample. Span floor of 4 W keeps a
            # flat/idle curve from zooming into raw sensor noise. Using the
            # smoothed values here too, so a single noisy raw sample can't
            # yank the auto-range around.
            allv = np.concatenate((watt, wtarg))
            allv = allv[np.isfinite(allv)]
            if allv.size:
                vmin, vmax = float(allv.min()), float(allv.max())
                step = _nice_step(max((vmax - vmin) * 1.6, 4.0), 8)
                span = step * 8
                center = round((vmin + vmax) / 2.0 / step) * step
                y_lo = max(0.0, center - span / 2.0)
                self.bottom.setYRange(y_lo, y_lo + span, padding=0)
        for key, lbl in self.tiles.items():
            v = self.latest[key]
            lbl.setText("--" if v != v else f"{v:.2f}")  # v != v → NaN
        if self.recording:
            self.mah_tile.setText(f"{self.total_mah:.0f}")
            self.wh_tile.setText(f"{self.total_wh:.1f}")
            secs = time.time() - self.rec_start
            self.elapsed_label.setText(
                f"{len(self.records)} samples\n{secs:.0f} s recorded")

    def _set_window_minutes(self):
        try:
            minutes = float(self.window_edit.text())
        except ValueError:
            return
        if minutes <= 0:
            return
        minutes = min(minutes, 300)  # matches the plot's 5h xMax limit
        self.window_edit.setText(str(int(minutes)))
        self.volt_window_s = minutes * 60.0
        self._dirty = True
        self.refresh_plots()

    def _reset_markers(self):
        """Clears detected marker state/lines and the EMA-based detector
        state, ready for a fresh session (Clear). Does NOT touch
        self.log_meta (the Log Set battery info), which the operator sets
        once and would otherwise have to retype for every run."""
        self.betaflight_cells = None
        self.marker1_t = self.marker1_cellv = None
        self.marker2_t = self.marker2_cellv = None
        self.marker3_t = self.marker3_cellv = None
        self._m_ema_v = 0.0
        self._m_last_v = 0.0
        self._m_ema_dv_dt = 0.0
        self._m_last_t = None
        self._m_drop_ticks = 0
        self._m_drop_was_armed = False
        self._m_episode_was_calm = False
        self._m_stable_ticks = 0
        self._m_seen_sag = False
        self._m_sag_ticks = 0
        self._m_calm_ticks = 0
        for line in self.marker_lines.values():
            line.setVisible(False)
            line.label.setText("")

    def reset_curve(self):
        """Clear the live graph for a fresh session (e.g. after swapping
        the battery) without restarting the app or touching any in-progress
        CSV recording, which is tracked separately in self.records."""
        self.buffers = {n: deque(maxlen=WINDOW) for n in WANTED}
        self.x.clear()
        self.volt_x.clear()
        self.volt_buf.clear()
        self.first_tbm = None
        self.n_samples = 0
        self.curve_volt.setData([], [])
        self.curve_watt.setData([], [])
        self.curve_wtarg.setData([], [])
        self._reset_markers()
        self.rec_start_elapsed_s = None
        self.total_mah = 0.0
        self.total_wh = 0.0
        self._accum_last_t = None
        self.mah_tile.setText("--")
        self.wh_tile.setText("--")
        # Re-arm cell-count detection for the next battery, and reset the
        # time window back to its starting size (both were locked in for
        # the test that just ended).
        self.cell_count = None
        self.top.setLimits(yMin=0, yMax=160)
        self.volt_window_s = VOLT_WINDOW_S
        self.window_edit.setText(str(int(VOLT_WINDOW_S / 60)))
        self.top.setXRange(0, self.volt_window_s, padding=0)
        self.bottom.setXRange(0, BOTTOM_SPAN_S, padding=0)
        self._set_status("Curve reset — ready for a new session.")

    # ---------------- start / stop ----------------
    def start_test(self):
        if self.recording or self.worker is None:
            return
        self.records = []
        self.recording = True
        self.rec_start = time.time()
        self.start_btn.setEnabled(False)
        self.stop_btn.setEnabled(True)
        self.rec_label.setText("● LOG_REC")
        self.rec_label.setStyleSheet(
            f"color: #ff4444; font-family: {MONO_FONT}; font-size: 16px; font-weight: bold;")
        self._set_status("Test running — recording data ...")

        # Markers now run continuously from connect/Clear (see
        # _init_markers), independent of Rec LOG, so starting a recording
        # no longer resets them - only mAh/Wh (which specifically means
        # "consumed since this recording started") reset here. What DOES
        # need capturing is where "now" falls in the volt_x timeline, so
        # save_report can convert marker times into the CSV's own
        # recording-relative Elapsed_s origin later.
        self.rec_start_elapsed_s = self.volt_x[-1] if self.volt_x else 0.0
        self.total_mah = 0.0
        self.total_wh = 0.0
        self._accum_last_t = None

    def stop_and_save(self):
        if not self.recording:
            return
        self.recording = False
        self.stop_btn.setEnabled(False)
        self.start_btn.setEnabled(self.worker is not None)
        self.rec_label.setText("● LOG")
        self.rec_label.setStyleSheet(
            f"color: #888888; font-family: {MONO_FONT}; font-size: 16px; font-weight: bold;")
        self._set_status("Saving report ...")
        QtWidgets.QApplication.processEvents()

        if not self.records:
            self._set_status("No data recorded — nothing to save.")
            return

        try:
            csv_path, pdf_path = self.save_report()
            self._set_status(
                f"Saved: {os.path.basename(csv_path)} and "
                f"{os.path.basename(pdf_path)}")
            self._show_dialog("Report saved",
                               f"Test data saved:\n\n{csv_path}\n{pdf_path}")
        except Exception as e:
            self._set_status(f"Save failed: {e}")
            self._show_dialog("Save failed", str(e))

    def _show_dialog(self, title: str, text: str):
        """QMessageBox styled to match the app's dark theme, with no icon
        and no default light border (the stock dialog is near-unreadable:
        dark text on a near-black background)."""
        box = QtWidgets.QMessageBox(self)
        box.setIcon(QtWidgets.QMessageBox.NoIcon)
        box.setWindowTitle(title)
        box.setText(text)
        box.setStyleSheet(
            "QMessageBox { background-color: #1e1e1e; }"
            "QMessageBox QLabel { color: #e0e0e0; font-size: 13px; }"
            "QPushButton { background-color: #262626; color: #e0e0e0;"
            " border: 1px solid #444444; border-radius: 2px; min-width: 70px;"
            " padding: 6px 14px; }"
            "QPushButton:hover { background-color: #333333; }")
        box.exec_()

    def _render_voltage_curve_image(self, elapsed_arr, volt_arr, m1, m2, m3) -> str:
        """Builds an off-screen pyqtgraph plot from the FULL recorded
        voltage series (not the live self.top, which is capped by
        VOLT_BUF_LEN to ~22 minutes of samples - a long test would render
        incomplete if we snapshotted the live widget directly), styled
        identically to the live dashboard (dark background, grid, the same
        GridBracketOverlay corner accents, 50%-opacity markers), and
        exports it to a temp PNG via pyqtgraph's ImageExporter for
        embedding in the PDF - guarantees pixel-parity with the live look
        without hand-duplicating the styling in matplotlib. Caller deletes
        the returned temp file once it's embedded."""
        plot = pg.PlotWidget()
        plot.resize(1800, 950)
        plot.setBackground("#1e1e1e")
        plot.showGrid(x=True, y=True, alpha=0.3)
        axis_font = QtGui.QFont()
        axis_font.setPointSize(13)
        for axis_name in ("bottom", "left"):
            axis = plot.getAxis(axis_name)
            axis.setStyle(tickFont=axis_font)
            axis.setTextPen("#aaaaaa")
        plot.setLabel("bottom", "Elapsed time (s)", color="#aaaaaa", size="13pt")
        plot.setLabel("left", "Voltage (V)", color="#aaaaaa", size="13pt")
        volt_smoothed = _trailing_moving_average(volt_arr, VOLT_REPORT_SMOOTH_N)
        plot.plot(elapsed_arr, volt_smoothed, pen=pg.mkPen("#ff5555", width=3))
        _inset_auto_button(plot)
        GridBracketOverlay(plot.getViewBox())

        marker_font = QtGui.QFont()
        marker_font.setPointSize(30)
        marker_font.setBold(True)
        marker_specs = [
            ("arm", m1, self.marker1_cellv, "ARM"),
            ("sag_end", m2, self.marker2_cellv, "PLATEAU"),
            ("knee", m3, self.marker3_cellv, "KNEE"),
        ]
        for key, x, cellv, label in marker_specs:
            if x is None:
                continue
            color = MARKER_COLORS[key]
            pen_color = QtGui.QColor(color)
            pen_color.setAlphaF(MARKER_LINE_OPACITY)
            label_txt = f"{label}\n{cellv:.2f}V/cell" if cellv is not None else label
            line = pg.InfiniteLine(
                pos=x, angle=90, movable=False,
                pen=pg.mkPen(pen_color, width=2, style=QtCore.Qt.DashLine),
                label=label_txt, labelOpts={
                    "color": QtGui.QColor(color), "position": MARKER_LABEL_Y_POS[key],
                    "fill": (20, 20, 20, 180)})
            line.label.setFont(marker_font)
            plot.addItem(line)

        # X fits the actual test span; Y uses the SAME fixed, cell-count
        # -locked range as the live dashboard (_lock_voltage_scale) rather
        # than autoranging tightly to this test's own min/max. A real but
        # small fluctuation (tens of mV) autoranged to fill the whole
        # visible height looks like alarming noise - it's a tiny fraction
        # of the pack's actual usable range, and the live view already
        # doesn't zoom in like that.
        if elapsed_arr.size:
            x_span = elapsed_arr[-1] - elapsed_arr[0]
            x_pad = max(x_span * 0.03, 1.0)
            plot.setXRange(elapsed_arr[0] - x_pad, elapsed_arr[-1] + x_pad, padding=0)
        if self.cell_count:
            plot.setYRange(self.cell_count * CELL_MIN_V,
                            self.cell_count * CELL_MAX_V + CELL_TOP_PAD_V, padding=0)
        else:
            plot.getViewBox().autoRange()

        # A freshly-constructed, never-shown PlotWidget doesn't get a real
        # layout/resize pass, so its AxisItem never finalizes the label's
        # position relative to the tick numbers - exporting at this point
        # renders the "Elapsed time (s)"/"Voltage (V)" titles overlapping
        # the tick text. Forcing one real show/layout cycle fixes it, but a
        # plain .show() would flash a window on screen during "Save Log";
        # a fully transparent Qt.Tool window gets the same layout pass
        # while being invisible.
        plot.setWindowFlags(QtCore.Qt.Tool | QtCore.Qt.FramelessWindowHint)
        plot.setWindowOpacity(0.0)
        plot.show()
        for _ in range(5):
            QtWidgets.QApplication.processEvents()

        from pyqtgraph.exporters import ImageExporter
        exporter = ImageExporter(plot.getPlotItem())
        exporter.parameters()["width"] = 1800
        tmp_path = os.path.join(
            tempfile.gettempdir(), f"_voltage_plot_{os.getpid()}_{id(plot)}.png")
        exporter.export(tmp_path)
        plot.hide()
        return tmp_path

    def save_report(self):
        # Unified save: CSV and PDF land together in
        # ~/Desktop/Bat_test_Reports/YYYY-MM-DD/HH-MM-SS_<BatteryName>_Log.*
        # (pathlib per spec - works the same on macOS and Windows).
        now = datetime.now()
        base_dir = Path.home() / "Desktop" / REPORT_DIR_NAME / now.strftime("%Y-%m-%d")
        base_dir.mkdir(parents=True, exist_ok=True)
        battery = _sanitize_filename_part(self.log_meta.get("name", ""))
        stem = f"{now.strftime('%H-%M-%S')}_{battery}_Log"
        csv_path = base_dir / f"{stem}.csv"
        pdf_path = base_dir / f"{stem}.pdf"

        df = pd.DataFrame(self.records,
                          columns=["Timestamp", "TimeBootMs"] + WANTED)

        # Elapsed axis from the FC clock (true measurement time); fall back
        # to PC wall clock if time_boot_ms is missing or went backwards
        # (FC reboot mid-test). This is recording-relative (row 0 = Rec LOG
        # pressed) - see the marker-time conversion below for how that
        # lines up with markers, which run on a different (connection-
        # relative) clock now.
        tbm = pd.to_numeric(df["TimeBootMs"], errors="coerce")
        if tbm.notna().all() and tbm.is_monotonic_increasing:
            elapsed = (tbm - tbm.iloc[0]) / 1000.0
        else:
            t = pd.to_datetime(df["Timestamp"])
            elapsed = (t - t.iloc[0]).dt.total_seconds()
        df.insert(2, "Elapsed_s", elapsed.round(3))
        df.to_csv(csv_path, index=False)

        elapsed_arr = elapsed.values.astype(float)
        volt_arr = df["ST_Volt"].values.astype(float)
        amp_arr = df["ST_Amp"].values.astype(float)
        watt_arr = df["ST_Watt"].values.astype(float)
        duration_s = float(elapsed_arr[-1] - elapsed_arr[0]) if elapsed_arr.size else 0.0

        # Markers run continuously from connect/Clear now (see
        # _init_markers), not from recording-start, so they're stored in
        # volt_x's connection-relative coordinate - rec_start_elapsed_s
        # (captured in start_test) is what actually corresponds to df's
        # Elapsed_s origin. A marker can legitimately fall outside the
        # recorded window (e.g. ARM, if the operator watched the curve for
        # a while before pressing Rec LOG) - clip those to None rather than
        # plot a marker line outside the chart's own data range.
        ref = self.rec_start_elapsed_s if self.rec_start_elapsed_s is not None else 0.0

        def _clip(marker_t):
            if marker_t is None:
                return None
            rel = marker_t - ref
            if elapsed_arr.size and not (elapsed_arr[0] <= rel <= elapsed_arr[-1]):
                return None
            return rel

        m1 = _clip(self.marker1_t)
        m2 = _clip(self.marker2_t)
        m3 = _clip(self.marker3_t)

        # Whole-test totals (not marker-window-limited): robust even if the
        # PLATEAU/KNEE heuristics never fire on a given run - see CLAUDE.md
        # Open items on marker threshold validation.
        if elapsed_arr.size >= 2:
            total_mah = np.trapz(amp_arr, elapsed_arr) / 3600.0 * 1000.0
            total_wh = np.trapz(watt_arr, elapsed_arr) / 3600.0
        else:
            total_mah = total_wh = 0.0
        weight_g = self.log_meta.get("weight_g") or 0
        energy_density = total_wh / (weight_g / 1000.0) if weight_g > 0 else None

        # Custom font (if a .ttf has been dropped into fonts/) applies to
        # PDF text too - see load_custom_font for the matching Qt-side load.
        pdf_font_family = None
        custom_ttf = custom_font_ttf_path()
        if custom_ttf:
            try:
                from matplotlib import font_manager
                font_manager.fontManager.addfont(custom_ttf)
                pdf_font_family = font_manager.FontProperties(
                    fname=custom_ttf).get_name()
            except Exception:
                pdf_font_family = None
        orig_font_family = plt.rcParams.get("font.family")
        if pdf_font_family:
            plt.rcParams["font.family"] = pdf_font_family

        img_path = self._render_voltage_curve_image(elapsed_arr, volt_arr, m1, m2, m3)
        try:
            with PdfPages(str(pdf_path)) as pdf:
                bg = "#121212"
                fig = plt.figure(figsize=(11, 8.5), facecolor=bg)
                # Meta row is short and hspace tight, so the meta block
                # sits close above the plot instead of floating in a large
                # gap under the title.
                gs = fig.add_gridspec(2, 1, height_ratios=[0.8, 3.2], hspace=0.06)

                # --- meta-data block (from Log Set) + calculated figures ---
                meta_ax = fig.add_subplot(gs[0])
                meta_ax.set_facecolor(bg)
                meta_ax.axis("off")
                name = self.log_meta.get("name") or "(unnamed)"
                cells = self.log_meta.get("cells") or 0
                cells_txt = f"{cells}S" if cells else "—"
                vmax = self.log_meta.get("v_max", 4.2)
                vmin = self.log_meta.get("v_min", 3.3)
                mins, secs = divmod(int(duration_s), 60)
                left_col = (
                    f"Battery Name:  {name}\n"
                    f"Weight:  {self.log_meta.get('weight_g', 0):.1f} g\n"
                    f"Cell Count:  {cells_txt}\n"
                    f"Voltage Range:  {vmax:.2f}V - {vmin:.2f}V")
                right_col = (
                    f"Total Test Duration:  {mins:d}:{secs:02d}\n"
                    f"Consumed:  {total_mah:.0f} mAh\n"
                    f"Total Energy:  {total_wh:.2f} Wh\n"
                    f"Energy Density:  "
                    f"{'—' if energy_density is None else f'{energy_density:.1f} Wh/kg'}")
                meta_ax.text(0.0, 0.5, left_col, transform=meta_ax.transAxes,
                             va="center", ha="left", fontsize=11, color="#e0e0e0")
                meta_ax.text(0.52, 0.5, right_col, transform=meta_ax.transAxes,
                             va="center", ha="left", fontsize=11, color="#e0e0e0")
                fig.text(0.02, 0.97, f"Test Stand Report — {stem}",
                         fontsize=15, color="#e0e0e0", weight="bold")

                # --- discharge curve, rendered from the live pyqtgraph
                # styling (dark bg, grid, bracket corners, 3 markers) ---
                ax = fig.add_subplot(gs[1])
                img = plt.imread(img_path)
                ax.imshow(img, aspect="auto")
                ax.axis("off")

                fig.patch.set_facecolor(bg)
                pdf.savefig(fig, dpi=150, facecolor=bg)
                plt.close(fig)
        finally:
            if orig_font_family is not None:
                plt.rcParams["font.family"] = orig_font_family
            try:
                os.remove(img_path)
            except OSError:
                pass

        return str(csv_path), str(pdf_path)

    def closeEvent(self, event):
        if self.worker is not None:
            self.worker.stop()
        event.accept()


def main():
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    autotest = 0.0
    for a in sys.argv[1:]:
        if a.startswith("--autotest"):
            autotest = float(a.split("=", 1)[1]) if "=" in a else 8.0

    app = QtWidgets.QApplication(sys.argv)
    apply_dark_theme(app)

    # Custom font (Zshan/fonts/*.ttf) - resolved once a QApplication exists
    # (QFontDatabase needs one), then propagated to the pre-built button
    # styles. Falls back to the Consolas/Menlo stack if no .ttf is present.
    global MONO_FONT, CONNECT_BTN_STYLE, DISCONNECT_BTN_STYLE
    MONO_FONT = load_custom_font()
    CONNECT_BTN_STYLE = _connect_btn_style(MONO_FONT)
    DISCONNECT_BTN_STYLE = _disconnect_btn_style(MONO_FONT)
    app.setFont(QtGui.QFont(MONO_FONT))

    cli_target = args[0] if args else ""
    cli_baud = int(args[1]) if len(args) > 1 else DEFAULT_BAUD

    win = Dashboard(cli_target, cli_baud, autotest_seconds=autotest)
    win.show()
    sys.exit(app.exec_())


if __name__ == "__main__":
    main()
