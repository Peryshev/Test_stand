"""
Step 2: Real-time telemetry dashboard
-------------------------------------
Dark-themed PyQt5 + PyQtGraph GUI that plots the 5 NAMED_VALUE_FLOAT
variables from the test stand in real time (15 Hz stream).

  Top plot:    ST_Volt (red, left axis)  +  ST_Amp (blue, right axis)
  Bottom plot: ST_PWM (yellow)           +  ST_WTarg (green)

Scrolling window: last 500 samples (~33 s at 15 Hz).

Usage:
    python dashboard.py COM5
    python dashboard.py udpin:127.0.0.1:14550   (simulator test)
    python dashboard.py                          (prompts for port)
"""

import sys
import time
from collections import deque

import numpy as np
import pyqtgraph as pg
from PyQt5 import QtCore, QtWidgets
from pymavlink import mavutil
from serial.tools import list_ports

BAUD = 115200
WANTED = ["ST_Volt", "ST_Amp", "ST_Watt", "ST_WTarg", "ST_PWM"]
WINDOW = 500  # samples kept on screen (~33 s at 15 Hz)


# --------------------------------------------------------------------------
# Data layer (from Step 1) — runs in a background QThread
# --------------------------------------------------------------------------
class MavlinkWorker(QtCore.QThread):
    # Emits a dict {name: value} whenever a full/partial sample arrives
    sample = QtCore.pyqtSignal(dict)
    status = QtCore.pyqtSignal(str)

    def __init__(self, port: str):
        super().__init__()
        self.port = port
        self._running = True

    def _open(self):
        if self.port.upper().startswith("COM") or self.port.startswith("/dev/"):
            return mavutil.mavlink_connection(self.port, baud=BAUD)
        return mavutil.mavlink_connection(self.port)

    def run(self):
        master = None
        while self._running:
            if master is None:
                try:
                    master = self._open()
                    self.status.emit(f"Connected to {self.port} @ {BAUD}")
                except Exception as e:
                    self.status.emit(f"Connection failed ({e}), retrying ...")
                    time.sleep(2)
                    continue

            try:
                msg = master.recv_match(type="NAMED_VALUE_FLOAT",
                                        blocking=True, timeout=1)
            except Exception as e:
                self.status.emit(f"Read error ({e}), reconnecting ...")
                try:
                    master.close()
                except Exception:
                    pass
                master = None
                continue

            if msg is None:
                self.status.emit("Waiting for telemetry ...")
                continue

            name = msg.name
            if isinstance(name, bytes):
                name = name.decode("ascii", errors="ignore")
            name = name.rstrip("\x00").strip()

            if name in WANTED:
                self.sample.emit({name: float(msg.value)})

        if master is not None:
            try:
                master.close()
            except Exception:
                pass

    def stop(self):
        self._running = False
        self.wait(3000)


# --------------------------------------------------------------------------
# GUI layer
# --------------------------------------------------------------------------
class Dashboard(QtWidgets.QMainWindow):
    def __init__(self, port: str):
        super().__init__()
        self.setWindowTitle("Test Stand Telemetry Dashboard")
        self.resize(1000, 700)

        # Ring buffers for the scrolling window
        self.buffers = {n: deque(maxlen=WINDOW) for n in WANTED}
        self.latest = {n: float("nan") for n in WANTED}
        self.x = deque(maxlen=WINDOW)   # sample index
        self.n_samples = 0
        self._dirty = False

        pg.setConfigOptions(antialias=True)
        central = QtWidgets.QWidget()
        layout = QtWidgets.QVBoxLayout(central)
        self.setCentralWidget(central)

        self.status_label = QtWidgets.QLabel("Connecting ...")
        self.status_label.setStyleSheet("color: #aaaaaa; font-size: 12px;")
        layout.addWidget(self.status_label)

        self.value_label = QtWidgets.QLabel("")
        self.value_label.setStyleSheet(
            "color: #ffffff; font-family: Consolas; font-size: 14px;")
        layout.addWidget(self.value_label)

        # ---- Top plot: Volt (left axis, red) + Amp (right axis, blue) ----
        self.top = pg.PlotWidget(title="Voltage / Current")
        self.top.setBackground("#1e1e1e")
        self.top.showGrid(x=True, y=True, alpha=0.3)
        self.top.setLabel("left", "ST_Volt", units="V", color="#ff5555")
        self.top.setLabel("right", "ST_Amp", units="A", color="#5599ff")
        self.top.setLabel("bottom", "sample")
        self.curve_volt = self.top.plot(pen=pg.mkPen("#ff5555", width=2))

        # Second Y-axis via a linked ViewBox
        self.amp_vb = pg.ViewBox()
        self.top.scene().addItem(self.amp_vb)
        self.top.getAxis("right").linkToView(self.amp_vb)
        self.amp_vb.setXLink(self.top.getViewBox())
        self.curve_amp = pg.PlotCurveItem(pen=pg.mkPen("#5599ff", width=2))
        self.amp_vb.addItem(self.curve_amp)
        self.top.getViewBox().sigResized.connect(self._sync_views)

        # ---- Bottom plot: PWM (yellow) + WTarg (green) ----
        self.bottom = pg.PlotWidget(title="PWM / Target Power")
        self.bottom.setBackground("#1e1e1e")
        self.bottom.showGrid(x=True, y=True, alpha=0.3)
        self.bottom.setLabel("left", "value")
        self.bottom.setLabel("bottom", "sample")
        self.bottom.addLegend()
        self.curve_pwm = self.bottom.plot(
            pen=pg.mkPen("#ffee55", width=2), name="ST_PWM")
        self.curve_wtarg = self.bottom.plot(
            pen=pg.mkPen("#55dd77", width=2), name="ST_WTarg")
        self.bottom.setXLink(self.top)

        layout.addWidget(self.top, stretch=1)
        layout.addWidget(self.bottom, stretch=1)

        # Dark theme for the window chrome
        self.setStyleSheet("QMainWindow, QWidget { background-color: #121212; }")

        # Worker thread
        self.worker = MavlinkWorker(port)
        self.worker.sample.connect(self.on_sample)
        self.worker.status.connect(self.status_label.setText)
        self.worker.start()

        # Repaint timer at ~15 Hz — decouples redraws from packet arrival
        self.timer = QtCore.QTimer()
        self.timer.timeout.connect(self.refresh_plots)
        self.timer.start(66)

    def _sync_views(self):
        self.amp_vb.setGeometry(self.top.getViewBox().sceneBoundingRect())
        self.amp_vb.linkedViewChanged(self.top.getViewBox(), self.amp_vb.XAxis)

    def on_sample(self, data: dict):
        """Runs in GUI thread (queued signal). One NAMED_VALUE_FLOAT at a time;
        we append a full row whenever ST_PWM (last var in the burst) arrives."""
        self.latest.update(data)
        if "ST_PWM" in data:
            self.n_samples += 1
            self.x.append(self.n_samples)
            for n in WANTED:
                self.buffers[n].append(self.latest[n])
            self._dirty = True

    def refresh_plots(self):
        if not self._dirty:
            return
        self._dirty = False
        x = np.fromiter(self.x, dtype=float)
        self.curve_volt.setData(x, np.fromiter(self.buffers["ST_Volt"], float))
        self.curve_amp.setData(x, np.fromiter(self.buffers["ST_Amp"], float))
        self.curve_pwm.setData(x, np.fromiter(self.buffers["ST_PWM"], float))
        self.curve_wtarg.setData(x, np.fromiter(self.buffers["ST_WTarg"], float))
        self.value_label.setText("   ".join(
            f"{n}: {self.latest[n]:.2f}" for n in WANTED))

    def closeEvent(self, event):
        self.worker.stop()
        event.accept()


def pick_port() -> str:
    if len(sys.argv) > 1:
        return sys.argv[1]
    ports = list_ports.comports()
    if ports:
        print("Available serial ports:")
        for p in ports:
            print(f"  {p.device:8s}  {p.description}")
    return input("Enter COM port (e.g. COM5): ").strip()


def main():
    port = pick_port()
    app = QtWidgets.QApplication(sys.argv)
    win = Dashboard(port)
    win.show()
    sys.exit(app.exec_())


if __name__ == "__main__":
    main()
