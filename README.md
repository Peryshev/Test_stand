# Automated Propulsion & Battery Load Test Stand

Hardware-in-the-loop (HIL) test bench built on an ArduPilot flight controller and a Python ground-station telemetry app for repeatable motor, ESC, and battery load testing.

## System Architecture

1. **Onboard Lua Controller (`V1.2.0_HP_lowVcatch_newMathV1/stand_control_V1.1.lua`)**
   - Runs at 15 Hz on ArduPilot (`4.6.3`) as a closed-loop **Constant Power PI controller**, holding target wattage across battery voltage sag.
   - Implements hardware safety interlocks (RC link-loss cutoff, CH8 arming switch, CH5 auto-mode switch) and EMA-based voltage knee detection with automatic disarm on cell exhaustion.
   - Streams custom telemetry over MAVLink `NAMED_VALUE_FLOAT` (`ST_Volt`, `ST_Amp`, `ST_Watt`, `ST_WTarg`, `ST_PWM`).

2. **Python Ground Station & Reporting (`Zshan/test_stand_app.py`)**
   - Real-time `PyQt5` + `PyQtGraph` telemetry dashboard (`pymavlink`, `pyserial`, `pandas`, `matplotlib`) supporting Serial and UDP/TCP simulator links.
   - Uses flight controller `time_boot_ms` timestamps for jitter-free logging and includes a `--autotest` CLI mode for automated runs.
   - Automatically exports timestamped **CSV logs** and **PDF discharge-curve reports** with per-cell voltage markers upon test completion.
