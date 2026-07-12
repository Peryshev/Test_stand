"""
Test Stand Telemetry App
========================
Reads NAMED_VALUE_FLOAT MAVLink telemetry (ST_Volt, ST_Amp, ST_Watt,
ST_WTarg, ST_PWM @ 15 Hz), shows a live dark-themed dashboard, and on
"Stop Test & Save Report" writes:

  reports/test_report_YYYYMMDD_HHMMSS.csv   (full data, pandas)
  reports/test_report_YYYYMMDD_HHMMSS.pdf   (full-duration plots, matplotlib)

The main window opens directly (no pre-dialog); connect from the top bar.
Protocols: Serial (COM), UDP (udpin/udpout), TCP.
Timestamps use the flight controller's time_boot_ms so elapsed time is the
real measurement time, immune to RC-link buffering bursts.

Usage:
  python test_stand_app.py                          # GUI, connect manually
  python test_stand_app.py COM5 [baud]              # prefill + auto-connect
  python test_stand_app.py udpin:127.0.0.1:14550    # simulator test
  (hidden) --autotest N : auto-connect, record N seconds, save, quit-ready
"""

import os
import sys
import time
from collections import deque
from datetime import datetime

import numpy as np
import pandas as pd
import pyqtgraph as pg

import matplotlib
matplotlib.use("Agg")  # render PDFs without needing a display backend
import matplotlib.pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages

from PyQt5 import QtCore, QtWidgets
from pymavlink import mavutil
from serial.tools import list_ports

DEFAULT_BAUD = 115200
BAUD_RATES = ["9600", "19200", "38400", "57600", "115200", "230400",
              "460800", "921600"]
WANTED = ["ST_Volt", "ST_Amp", "ST_Watt", "ST_WTarg", "ST_PWM"]
WINDOW = 500  # scrolling window (~33 s at 15 Hz)

# Voltage plot: fixed 10-minute x-axis. Trace fills left-to-right from a
# stationary window until the test passes VOLT_WINDOW_S, then the window
# slides forward with the newest sample pinned at the right edge.
VOLT_WINDOW_S = 600
VOLT_BUF_LEN = 20000  # generous cap so long tests don't grow memory unbounded


class MinutesAxis(pg.AxisItem):
    """Bottom axis for the voltage plot: values are seconds, labels are minutes."""

    def tickStrings(self, values, scale, spacing):
        return [f"{v / 60:.0f}" for v in values]


def app_dir() -> str:
    """Folder of the .exe when frozen, of the script otherwise."""
    if getattr(sys, "frozen", False):
        return os.path.dirname(sys.executable)
    return os.path.dirname(os.path.abspath(__file__))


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

            def _serial_no_reset(port=None, *args, **kwargs):
                s = _orig_serial(None, *args, **kwargs)
                s.dtr = False
                s.rts = False
                s.port = port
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

        # Full-test log: list of dicts (fast appends), one row per 15 Hz burst.
        # Telemetry always streams; rows are stored only while recording.
        self.records = []
        self.recording = False
        self.rec_start = None

        self.worker = None

        pg.setConfigOptions(antialias=True)
        central = QtWidgets.QWidget()
        root = QtWidgets.QVBoxLayout(central)
        self.setCentralWidget(central)

        # ---------- connection bar ----------
        conn_box = QtWidgets.QGroupBox("Connection")
        conn_box.setStyleSheet(
            "QGroupBox { color: black; background-color: white;"
            " border: 1px solid #bbbbbb; border-radius: 8px;"
            " margin-top: 8px; padding-top: 6px; font-weight: bold; }"
            "QGroupBox::title { subcontrol-origin: margin; left: 12px;"
            " background-color: white; }"
            "QLabel { color: black; background-color: white; }"
            "QComboBox, QLineEdit { min-height: 26px; background: white;"
            " color: black; border: 1px solid #999999; border-radius: 4px;"
            " padding: 0 6px; }"
            "QComboBox QAbstractItemView { background: white; color: black;"
            " selection-background-color: #cce4ff;"
            " selection-color: black; }"
            "QPushButton { min-height: 26px; background-color: #e8e8e8;"
            " color: black; border: 1px solid #999999; border-radius: 4px;"
            " padding: 0 10px; }"
            "QPushButton:hover { background-color: #d5d5d5; }")
        conn = QtWidgets.QHBoxLayout(conn_box)

        conn.addWidget(QtWidgets.QLabel("Protocol:"))
        self.proto_combo = QtWidgets.QComboBox()
        self.proto_combo.addItems(["Serial", "UDP", "TCP"])
        self.proto_combo.currentTextChanged.connect(self._proto_changed)
        conn.addWidget(self.proto_combo)

        # Serial widgets
        self.port_combo = QtWidgets.QComboBox()
        self.port_combo.setEditable(True)
        self.port_combo.setMinimumWidth(220)
        conn.addWidget(self.port_combo)
        self.baud_combo = QtWidgets.QComboBox()
        self.baud_combo.addItems(BAUD_RATES)
        self.baud_combo.setCurrentText(str(DEFAULT_BAUD))
        conn.addWidget(self.baud_combo)
        self.refresh_btn = QtWidgets.QPushButton("⟳ Refresh")
        self.refresh_btn.clicked.connect(self.refresh_ports)
        conn.addWidget(self.refresh_btn)

        # UDP / TCP widgets
        self.udp_mode = QtWidgets.QComboBox()
        self.udp_mode.addItems(["Listen (udpin)", "Send-to (udpout)"])
        conn.addWidget(self.udp_mode)
        self.addr_edit = QtWidgets.QLineEdit("127.0.0.1:14550")
        self.addr_edit.setMinimumWidth(180)
        conn.addWidget(self.addr_edit)

        conn.addStretch(1)
        self.conn_btn = QtWidgets.QPushButton("🔌 Connect")
        self.conn_btn.setMinimumHeight(32)
        self.conn_btn.setStyleSheet(
            "QPushButton { background-color: #1565c0; color: white;"
            " font-weight: bold; border-radius: 6px; padding: 4px 20px; }"
            "QPushButton:hover { background-color: #1e88e5; }")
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
        self.status_label.setStyleSheet("color: #aaaaaa; font-size: 12px;")
        bar.addWidget(self.status_label, stretch=1)

        btn_style = ("QPushButton {{ background-color: {0}; color: white;"
                     " font-size: 15px; font-weight: bold; border-radius: 6px;"
                     " padding: 6px 18px; }}"
                     "QPushButton:hover {{ background-color: {1}; }}"
                     "QPushButton:disabled {{ background-color: #555555; }}")

        self.start_btn = QtWidgets.QPushButton("▶  Start Test")
        self.start_btn.setMinimumHeight(42)
        self.start_btn.setStyleSheet(btn_style.format("#2e7d32", "#43a047"))
        self.start_btn.setEnabled(False)  # enabled once connected
        self.start_btn.clicked.connect(self.start_test)
        bar.addWidget(self.start_btn)

        self.stop_btn = QtWidgets.QPushButton("■  Stop Test && Save Report")
        self.stop_btn.setMinimumHeight(42)
        self.stop_btn.setStyleSheet(btn_style.format("#c62828", "#e53935"))
        self.stop_btn.setEnabled(False)
        self.stop_btn.clicked.connect(self.stop_and_save)
        bar.addWidget(self.stop_btn)
        layout.addLayout(bar)

        # Right side panel: big live readouts
        side = QtWidgets.QVBoxLayout()
        side.setSpacing(10)

        self.rec_label = QtWidgets.QLabel("● IDLE")
        self.rec_label.setAlignment(QtCore.Qt.AlignCenter)
        self.rec_label.setStyleSheet(
            "color: #888888; font-size: 16px; font-weight: bold;")
        side.addWidget(self.rec_label)

        tile_defs = [
            ("ST_Volt", "Voltage", "V", "#ff5555"),
            ("ST_Amp", "Current", "A", "#5599ff"),
            ("ST_Watt", "Power", "W", "#ffa040"),
            ("ST_WTarg", "Target Power", "W", "#55dd77"),
            ("ST_PWM", "PWM", "µs", "#ffee55"),
        ]
        self.tiles = {}
        for key, title, unit, color in tile_defs:
            box = QtWidgets.QFrame()
            box.setStyleSheet(
                "QFrame { background-color: #1e1e1e; border-radius: 8px; }")
            v = QtWidgets.QVBoxLayout(box)
            v.setContentsMargins(12, 8, 12, 8)
            t = QtWidgets.QLabel(f"{title} ({unit})")
            t.setStyleSheet(f"color: {color}; font-size: 12px; border: none;")
            val = QtWidgets.QLabel("--")
            val.setAlignment(QtCore.Qt.AlignRight)
            val.setStyleSheet(
                f"color: {color}; font-family: Consolas;"
                " font-size: 30px; font-weight: bold; border: none;")
            v.addWidget(t)
            v.addWidget(val)
            side.addWidget(box)
            self.tiles[key] = val

        # Link stats tile: bitrate / message rate / total bytes
        link_box = QtWidgets.QFrame()
        link_box.setStyleSheet(
            "QFrame { background-color: #1e1e1e; border-radius: 8px; }")
        lv = QtWidgets.QVBoxLayout(link_box)
        lv.setContentsMargins(12, 8, 12, 8)
        lt = QtWidgets.QLabel("Link")
        lt.setStyleSheet("color: #bbbbbb; font-size: 12px; border: none;")
        self.link_label = QtWidgets.QLabel("--")
        self.link_label.setStyleSheet(
            "color: #cccccc; font-family: Consolas; font-size: 14px;"
            " border: none;")
        lv.addWidget(lt)
        lv.addWidget(self.link_label)
        side.addWidget(link_box)

        self.elapsed_label = QtWidgets.QLabel("")
        self.elapsed_label.setAlignment(QtCore.Qt.AlignCenter)
        self.elapsed_label.setStyleSheet("color: #aaaaaa; font-size: 13px;")
        side.addWidget(self.elapsed_label)
        side.addStretch(1)

        side_widget = QtWidgets.QWidget()
        side_widget.setLayout(side)
        side_widget.setFixedWidth(210)
        outer.addWidget(side_widget)

        # Top plot: Voltage only
        self.top = pg.PlotWidget(title="Voltage",
                                  axisItems={"bottom": MinutesAxis(orientation="bottom")})
        self.top.setBackground("#1e1e1e")
        self.top.showGrid(x=True, y=True, alpha=0.3)
        self.top.setLabel("left", "ST_Volt", units="V", color="#ff5555")
        self.top.setLabel("bottom", "time (min)")
        self.top.getAxis("bottom").setTickSpacing(major=60, minor=5)
        self.curve_volt = self.top.plot(pen=pg.mkPen("#ff5555", width=2))
        self.volt_x = deque(maxlen=VOLT_BUF_LEN)
        self.volt_buf = deque(maxlen=VOLT_BUF_LEN)
        self.top.enableAutoRange(axis=pg.ViewBox.XAxis, enable=False)
        self.top.setXRange(0, VOLT_WINDOW_S, padding=0)

        # Bottom plot: PWM (yellow) + WTarg (green)
        self.bottom = pg.PlotWidget(title="PWM / Target Power")
        self.bottom.setBackground("#1e1e1e")
        self.bottom.showGrid(x=True, y=True, alpha=0.3)
        self.bottom.setLabel("left", "value")
        self.bottom.setLabel("bottom", "time (s)")
        self.bottom.addLegend()
        self.curve_pwm = self.bottom.plot(
            pen=pg.mkPen("#ffee55", width=2), name="ST_PWM")
        self.curve_wtarg = self.bottom.plot(
            pen=pg.mkPen("#55dd77", width=2), name="ST_WTarg")
        self.bottom.setXLink(self.top)

        layout.addWidget(self.top, stretch=1)
        layout.addWidget(self.bottom, stretch=1)
        self.setStyleSheet("QMainWindow, QWidget { background-color: #121212; }")

        self.refresh_ports()
        self._proto_changed(self.proto_combo.currentText())

        # Repaint timer (~15 Hz)
        self.timer = QtCore.QTimer()
        self.timer.timeout.connect(self.refresh_plots)
        self.timer.start(66)

        # CLI target: prefill and auto-connect (also used by --autotest)
        if cli_target:
            if cli_target.upper().startswith("COM") \
                    or cli_target.startswith("/dev/"):
                self.proto_combo.setCurrentText("Serial")
                self.port_combo.setEditText(cli_target)
                self.baud_combo.setCurrentText(str(cli_baud))
            else:
                # e.g. udpin:127.0.0.1:14550 / udpout:... / tcp:...
                proto, _, addr = cli_target.partition(":")
                if proto.startswith("udp"):
                    self.proto_combo.setCurrentText("UDP")
                    self.udp_mode.setCurrentIndex(
                        0 if proto == "udpin" else 1)
                else:
                    self.proto_combo.setCurrentText("TCP")
                self.addr_edit.setText(addr)
            self.toggle_connection()

        if autotest_seconds > 0:
            QtCore.QTimer.singleShot(2000, self.start_test)
            QtCore.QTimer.singleShot(int(autotest_seconds * 1000) + 2000,
                                     self.stop_and_save)

    # ---------------- connection handling ----------------
    def _proto_changed(self, proto: str):
        serial_mode = proto == "Serial"
        for w in (self.port_combo, self.baud_combo, self.refresh_btn):
            w.setVisible(serial_mode)
        self.addr_edit.setVisible(not serial_mode)
        self.udp_mode.setVisible(proto == "UDP")

    def refresh_ports(self):
        self.port_combo.clear()
        for p in list_ports.comports():
            self.port_combo.addItem(f"{p.device} — {p.description}", p.device)

    def _target(self) -> str:
        proto = self.proto_combo.currentText()
        if proto == "Serial":
            data = self.port_combo.currentData()
            txt = self.port_combo.currentText().strip()
            # currentData is stale after manual typing → prefer typed text
            if data and txt.startswith(data):
                return data
            return txt.split(" ")[0] if txt else ""
        addr = self.addr_edit.text().strip()
        if not addr:
            return ""
        if proto == "UDP":
            mode = "udpin" if self.udp_mode.currentIndex() == 0 else "udpout"
            return f"{mode}:{addr}"
        return f"tcp:{addr}"

    def toggle_connection(self):
        if self.worker is not None:
            self.disconnect_link()
            return
        target = self._target()
        if not target:
            self.status_label.setText("Select a port / address first.")
            return
        try:
            baud = int(self.baud_combo.currentText())
        except ValueError:
            baud = DEFAULT_BAUD
        self.worker = MavlinkWorker(target, baud)
        self.worker.sample.connect(self.on_sample)
        self.worker.status.connect(self.status_label.setText)
        self.worker.link.connect(self.on_link)
        self.worker.stats.connect(self.on_stats)
        self.worker.start()
        self.status_label.setText(f"Connecting to {target} ...")
        self.conn_btn.setText("✖ Disconnect")
        self.conn_btn.setStyleSheet(
            "QPushButton { background-color: #c62828; color: white;"
            " font-weight: bold; border-radius: 6px; padding: 4px 20px; }"
            "QPushButton:hover { background-color: #e53935; }")
        self._set_conn_inputs(False)

    def disconnect_link(self):
        if self.recording:
            self.stop_and_save()
        if self.worker is not None:
            self.worker.stop()
            self.worker = None
        self.on_link(False)
        self.status_label.setText("Disconnected")
        self.conn_btn.setText("🔌 Connect")
        self.conn_btn.setStyleSheet(
            "QPushButton { background-color: #1565c0; color: white;"
            " font-weight: bold; border-radius: 6px; padding: 4px 20px; }"
            "QPushButton:hover { background-color: #1e88e5; }")
        self._set_conn_inputs(True)
        self.link_label.setText("--")

    def _set_conn_inputs(self, enabled: bool):
        for w in (self.proto_combo, self.port_combo, self.baud_combo,
                  self.refresh_btn, self.udp_mode, self.addr_edit):
            w.setEnabled(enabled)

    def on_link(self, up: bool):
        self.start_btn.setEnabled(up and not self.recording)

    def on_stats(self, kbps: float, hz: float, total: float):
        if total >= 1048576:
            tot = f"{total / 1048576:.1f} MB"
        else:
            tot = f"{total / 1024:.1f} KB"
        self.link_label.setText(
            f"{kbps:6.1f} kbit/s\n{hz:6.1f} Hz\n{tot:>10s} total")

    # ---------------- data handling ----------------
    def on_sample(self, data: dict):
        tbm = data.pop("_tbm", None)
        self.latest.update(data)

        # Voltage curve: append the instant ST_Volt itself arrives, independent
        # of the rest of the burst — tiles update per-sample too, so the graph
        # must not wait on ST_PWM (which may lag or drop and freeze the plot).
        if "ST_Volt" in data:
            if tbm is not None:
                if self.first_tbm is None or tbm < self.first_tbm:
                    self.first_tbm = tbm  # also handles FC reboot
                self.volt_x.append((tbm - self.first_tbm) / 1000.0)
            else:
                self.volt_x.append(time.time())
            self.volt_buf.append(data["ST_Volt"])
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
                row = {"Timestamp":
                       datetime.now().isoformat(timespec="milliseconds"),
                       "TimeBootMs": tbm}
                row.update({n: self.latest[n] for n in WANTED})
                self.records.append(row)
            self._dirty = True

    def refresh_plots(self):
        if not self._dirty:
            return
        self._dirty = False
        self.curve_volt.setData(np.fromiter(self.volt_x, float),
                                 np.fromiter(self.volt_buf, float))
        t_now = self.volt_x[-1] if self.volt_x else 0.0
        hi = max(VOLT_WINDOW_S, t_now)
        self.top.setXRange(hi - VOLT_WINDOW_S, hi, padding=0)
        x = np.fromiter(self.x, dtype=float)
        self.curve_pwm.setData(x, np.fromiter(self.buffers["ST_PWM"], float))
        self.curve_wtarg.setData(x, np.fromiter(self.buffers["ST_WTarg"], float))
        for key, lbl in self.tiles.items():
            v = self.latest[key]
            lbl.setText("--" if v != v else f"{v:.2f}")  # v != v → NaN
        if self.recording:
            secs = time.time() - self.rec_start
            self.elapsed_label.setText(
                f"{len(self.records)} samples\n{secs:.0f} s recorded")

    # ---------------- start / stop ----------------
    def start_test(self):
        if self.recording or self.worker is None:
            return
        self.records = []
        self.recording = True
        self.rec_start = time.time()
        self.start_btn.setEnabled(False)
        self.stop_btn.setEnabled(True)
        self.rec_label.setText("● RECORDING")
        self.rec_label.setStyleSheet(
            "color: #ff4444; font-size: 16px; font-weight: bold;")
        self.status_label.setText("Test running — recording data ...")

    def stop_and_save(self):
        if not self.recording:
            return
        self.recording = False
        self.stop_btn.setEnabled(False)
        self.start_btn.setEnabled(self.worker is not None)
        self.rec_label.setText("● IDLE")
        self.rec_label.setStyleSheet(
            "color: #888888; font-size: 16px; font-weight: bold;")
        self.status_label.setText("Saving report ...")
        QtWidgets.QApplication.processEvents()

        if not self.records:
            self.status_label.setText("No data recorded — nothing to save.")
            return

        try:
            csv_path, pdf_path = self.save_report()
            self.status_label.setText(
                f"Saved: {os.path.basename(csv_path)} and "
                f"{os.path.basename(pdf_path)}")
            QtWidgets.QMessageBox.information(
                self, "Report saved",
                f"Test data saved:\n\n{csv_path}\n{pdf_path}")
        except Exception as e:
            self.status_label.setText(f"Save failed: {e}")
            QtWidgets.QMessageBox.critical(self, "Save failed", str(e))

    def save_report(self):
        out_dir = os.path.join(app_dir(), "reports")
        os.makedirs(out_dir, exist_ok=True)
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        csv_path = os.path.join(out_dir, f"test_report_{stamp}.csv")
        pdf_path = os.path.join(out_dir, f"test_report_{stamp}.pdf")

        df = pd.DataFrame(self.records,
                          columns=["Timestamp", "TimeBootMs"] + WANTED)

        # Elapsed axis from the FC clock (true measurement time); fall back
        # to PC wall clock if time_boot_ms is missing or went backwards
        # (FC reboot mid-test).
        tbm = pd.to_numeric(df["TimeBootMs"], errors="coerce")
        if tbm.notna().all() and tbm.is_monotonic_increasing:
            elapsed = (tbm - tbm.iloc[0]) / 1000.0
        else:
            t = pd.to_datetime(df["Timestamp"])
            elapsed = (t - t.iloc[0]).dt.total_seconds()
        df.insert(2, "Elapsed_s", elapsed.round(3))
        df.to_csv(csv_path, index=False)

        with PdfPages(pdf_path) as pdf:
            fig, axes = plt.subplots(3, 1, figsize=(11, 8.5), sharex=True)
            fig.suptitle(f"Test Stand Report — {stamp}\n"
                         f"{len(df)} samples, {elapsed.iloc[-1]:.1f} s",
                         fontsize=13)

            ax = axes[0]
            ax.plot(elapsed, df["ST_Volt"], color="tab:red", label="ST_Volt (V)")
            ax2 = ax.twinx()
            ax2.plot(elapsed, df["ST_Amp"], color="tab:blue", label="ST_Amp (A)")
            ax.set_ylabel("Voltage (V)", color="tab:red")
            ax2.set_ylabel("Current (A)", color="tab:blue")
            ax.grid(alpha=0.3)
            ax.set_title("Voltage / Current")

            ax = axes[1]
            ax.plot(elapsed, df["ST_Watt"], color="tab:orange", label="ST_Watt")
            ax.plot(elapsed, df["ST_WTarg"], color="tab:green",
                    linestyle="--", label="ST_WTarg")
            ax.set_ylabel("Power (W)")
            ax.legend(loc="best")
            ax.grid(alpha=0.3)
            ax.set_title("Power vs Target")

            ax = axes[2]
            ax.plot(elapsed, df["ST_PWM"], color="tab:olive", label="ST_PWM")
            ax.set_ylabel("PWM")
            ax.set_xlabel("Elapsed time (s)")
            ax.grid(alpha=0.3)
            ax.set_title("PWM")

            fig.tight_layout(rect=[0, 0, 1, 0.94])
            pdf.savefig(fig, dpi=150)
            plt.close(fig)

        return csv_path, pdf_path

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

    cli_target = args[0] if args else ""
    cli_baud = int(args[1]) if len(args) > 1 else DEFAULT_BAUD

    win = Dashboard(cli_target, cli_baud, autotest_seconds=autotest)
    win.show()
    sys.exit(app.exec_())


if __name__ == "__main__":
    main()
