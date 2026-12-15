# Automated Propulsion & Battery Load Test Stand — Prototype (ArduPilot / Lua / mLRS)

A scaled-down desktop prototype of a wireless automated test bench for benchmarking UAV motors, propellers, ESCs, and battery packs. Built around an **ArduPilot + Lua** onboard controller, **DroneCAN** power sensing, a unified **mLRS** bidirectional radio link, and a **Python** ground station that logs live telemetry and generates PDF discharge reports automatically.

The goal of this prototype was to validate the full control, safety, and data-logging pipeline on the bench before scaling up to full-power 3 kW – 6 kW rigs.

---

## Hardware Prototype (Stage 1)

<img width="903" height="1200" alt="Bench Prototype" src="https://github.com/user-attachments/assets/dc858e8d-043c-4be6-a413-e4d6a8e9e5ad" />

Built on a custom 3D-printed modular test frame to verify wireless isolation, closed-loop power control, and telemetry stability:
- **Flight Controller:** Pixhawk 6C running ArduPilot (`4.6.3`), reconfigured from a flight autopilot into a deterministic static test driver.
- **Power Sensing:** Holybro `PM08 DroneCAN` digital current/voltage module—using the CAN bus instead of analog ADC lines eliminates noise from high-frequency ESC switching.
- **Powertrain:** 4-in-1 ESC (`DShot300`) driving a compact 4-motor load rig.
- **Radio & Telemetry:** `mLRS` receiver paired with a RadioMaster Boxer transmitter, carrying hardware safety switches and a 15 Hz MAVLink stream over a single RF link.

---

## How It Works

### 1. Single Wireless Link for Control & Telemetry (`mLRS`)
A key design choice here is complete wireless isolation between the spinning test rig and the operator's laptop using **mLRS (MAVLink Radio System)**:
- **Why mLRS instead of standard ELRS:** Standard ExpressLRS is built for one-way RC control with minimal telemetry. mLRS gives a native, transparent, bidirectional MAVLink tunnel alongside deterministic RC channels on the same radio link—no extra telemetry radios or protocol converters needed.
- **Safety & Electrical Isolation:** No USB cable tethered to the bench means the operator stays clear of the props, and high-current switching noise / ground loops never reach the PC.
- **Simultaneous Overrides & Telemetry:** Transmits hardware RC switches (`CH2` throttle, `CH5` Auto mode, `CH8` hardware ARM/kill-switch) while streaming 15 Hz `NAMED_VALUE_FLOAT` packets (`ST_Volt`, `ST_Amp`, `ST_Watt`, `ST_WTarg`, `ST_PWM`) and `STATUSTEXT` alerts straight to the ground station.
- **Jitter-Free Timestamps:** The Python logger anchors every sample to the flight controller's internal `time_boot_ms` clock, keeping discharge curves immune to RF packet-buffering bursts.

### 2. ArduPilot Reconfigured as a Bench Driver
Standard drone stabilization breaks on a rigid test stand because PID loops wind up when the frame can't move. To turn ArduPilot into a clean signal driver:
- **Zeroed Mixer PIDs:** Set Roll, Pitch, and Yaw P/I/D gains to `0`, reducing the mixer equation (`MotorOut = ThrottleBase ± PID`) to direct, uniform throttle translation (`MotorOut = ThrottleBase`).
- **Bench Setup:** Runs in `ACRO` mode with `DShot300` output and flight failsafes disabled (`FS_CRASH_ENABLE = 0`, `MOT_HOVER_LEARN = 0`).

### 3. Autonomous Onboard Control (`V1.2.0_HP_lowVcatch_newMathV1/stand_control_V1.1.lua`)
All critical test logic runs directly inside the flight controller at 15 Hz (`66 ms` loop), so a test continues—or fails safe—even if the radio link drops:
- **Constant Power Mode:** A closed-loop PI controller continuously adjusts motor PWM as battery voltage drops, holding a flat target wattage (`Target_Watts`) to simulate real cruise-flight load.
- **Chemistry-Agnostic "Knee" Cutoff ($dV/dt$):** Tracks the smoothed voltage drop rate with persistence filtering to catch the exact onset of terminal cell collapse. Once detected, it holds load for a 2-second graph tail and triggers an automatic `DISARM`—no hardcoded cutoff voltages needed across different battery chemistries.
- **Hardware Interlocks:** Instant disarm on RC link loss, `CH8` hardware switch override, or exiting `CH5` Auto mode.

### 4. Python Ground Station & Auto-Reporting (`Zshan/test_stand_app.py`)

<img width="917" height="522" alt="Real-Time Knee Detection Telemetry" src="https://github.com/user-attachments/assets/dfbe4cb7-8cbf-460e-b456-a79a85dfa7d8" />

*Live capture of a constant-power discharge run: real-time detection of the terminal voltage knee (~8.2 min), followed by automatic `DISARM` and voltage rebound.*

- **Live Telemetry GUI:** Built with `PyQt5` and `PyQtGraph` (`pymavlink`, `pyserial`, `pandas`, `matplotlib`), supporting mLRS serial passthrough as well as UDP/TCP links for simulator testing.
- **Automated Logging & Reports:** Infers cell count automatically, supports headless `--autotest` CLI runs, and exports raw timestamped **CSV logs** alongside formatted **PDF discharge-curve reports** on test completion.

---

## Status & Next Steps

- **Stage 1 — Scaled Desktop Prototype & Software Pipeline (v1.2): Done**
  - Validated the 3D-printed test rig, zero-PID ArduPilot mixer setup, Constant Power Lua controller, $dV/dt$ knee cutoff, mLRS link, and automated CSV/PDF reporting.
- **Stage 2 — Full-Scale High-Power Rig (3 kW – 6 kW): In Progress**
  - Scaling up to a heavy-duty frame with a ballistic safety cage, high-current DroneCAN Hall-effect sensing (`ACS772ECB-400B`), and motor/battery thermal monitoring.
