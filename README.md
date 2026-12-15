<img width="903" height="1200" alt="Screenshot 2026-12-15 at 2 26 46 PM" src="https://github.com/user-attachments/assets/10348911-4373-4d35-a89e-1d83ba912abf" /># Automated Propulsion & Battery Load Test Stand — Prototype (mLRS / ArduPilot HIL)

A functional **scaled-down desktop prototype** of a wireless hardware-in-the-loop (HIL) test facility designed for automated benchmarking of UAV motors, propellers, ESCs, and battery packs. Built around an **ArduPilot + Lua** edge controller, a **DroneCAN** power sensor, a unified **mLRS bidirectional wireless link**, and a **Python** ground-station analytics suite to validate the full control and telemetry pipeline prior to scaling up to 3 kW – 6 kW high-power loads.

---

## Hardware Prototype Overview

![Bench Prototype]<img width="903" height="1200" alt="Screenshot 2026-12-15 at 2 26 46 PM" src="https://github.com/user-attachments/assets/9d4e15a9-27d5-41e2-bd3d-6616745f04af" />![Uploading Screenshot 2026-12-15 at 2.27.30 PM.png…]()


The Stage 1 desktop rig validates electrical isolation, closed-loop power regulation, and wireless telemetry on a custom 3D-printed modular test frame:
- **Flight Controller:** Pixhawk 6C running ArduPilot (`4.6.3`) reconfigured as a deterministic static test driver.
- **Power Sensing:** Holybro `PM08 DroneCAN` digital current/voltage sensor (`ACS772ECB-400B` Hall-effect core) eliminating analog ADC switching noise.
- **Actuation:** 4-in-1 ESC driven via `DShot300` driving a compact 4-motor load rig.
- **Wireless Control & Telemetry:** `mLRS` receiver paired with a RadioMaster Boxer transmitter, carrying both hardware safety switches and a full-duplex 15 Hz MAVLink telemetry tunnel.

---

## Key Architectural Highlights

### 1. Unified Wireless Control & Full-Duplex MAVLink Tunnel via mLRS
A core design decision of the prototype is complete wireless isolation between the power rig and the operator's ground station using the **mLRS (MAVLink Radio System)** ecosystem:
- **Why mLRS over Standard ELRS:** Unlike standard ExpressLRS—which is optimized for unidirectional RC control with minimal telemetry—mLRS provides a native, transparent, bidirectional MAVLink tunnel alongside deterministic RC channels over a single radio link.
- **Physical & Electrical Isolation:** Eliminates physical USB/serial cables between the bench and the laptop, keeping the operator safely away from spinning propellers and preventing ESC switching noise and ground loops from reaching the PC.
- **Simultaneous Command & High-Rate Telemetry:** Carries real-time hardware safety overrides (`CH2` throttle, `CH5` Auto mode, `CH8` hardware ARM/kill-switch) while streaming 15 Hz `NAMED_VALUE_FLOAT` telemetry (`ST_Volt`, `ST_Amp`, `ST_Watt`, `ST_WTarg`, `ST_PWM`) and `STATUSTEXT` alerts via TX serial passthrough straight into the Python ground station.
- **Wireless Jitter Immunity:** The ground-station logger anchors every incoming sample to the flight controller's internal `time_boot_ms` clock, keeping discharge curves and energy integrals completely immune to RF packet-buffering bursts.

### 2. Core Control: ArduPilot as a Deterministic Test Driver
To achieve rapid deployment and industrial reliability without relying on a continuous PC link during runs, the control loop runs directly on the flight controller:
- **Direct Mixer Translation:** Eliminated sensor feedback windup under rigid bench constraints by mathematically zeroing Roll, Pitch, and Yaw PID gains (`MotorOut = ThrottleBase`).
- **Bench Configuration:** Configured in `ACRO` mode with `DShot300` output and flight-specific failsafes disabled (`FS_CRASH_ENABLE = 0`, `MOT_HOVER_LEARN = 0`).

### 3. Autonomous Onboard Logic (`V1.2.0_HP_lowVcatch_newMathV1/stand_control_V1.1.lua`)
A custom Lua script executes at 15 Hz inside the flight controller, ensuring tests continue or fail-safe cleanly even if the RF link is interrupted:
- **Constant Power Mode:** Closed-loop software PI controller dynamically increments motor PWM as battery voltage sags, maintaining a flat target wattage (`Target_Watts`) to replicate real-world endurance flight.
- **Chemistry-Agnostic "Knee" Cutoff ($dV/dt$):** Detects the onset of critical terminal voltage drop via smoothed derivative calculation with persistence filtering, triggering an instantaneous `DISARM` without needing hardcoded per-chemistry cutoff voltages.
- **Hardware Safety Interlocks:** Immediate disarm on RC link loss, CH8 hardware arming switch override, CH5 mode switch, or voltage/thermal threshold breach.

### 4. Python Ground Station & Automated Reporting (`Zshan/test_stand_app.py`)

![Real-Time Knee Detection Telemetry](ВСТАВЬ_СЮДА_ФОТО_ГРАФИКА)

*Live telemetry capture showing a constant-power discharge curve, real-time detection of the terminal voltage knee (~8.2 min), and immediate automatic `DISARM` rebound.*

- **Real-Time Analytics GUI:** Built with `PyQt` and `PyQtGraph` (`pymavlink`, `pyserial`, `pandas`, `matplotlib`), supporting mLRS serial passthrough as well as UDP/TCP simulator links.
- **Automated Calculations & Exports:** Computes integral energy (`Wh`), specific energy density (`Wh/kg`), and plateau voltage in real time, and supports headless `--autotest` CLI execution.
- **Standardized Reports:** Automatically exports raw timestamped **CSV logs** and formatted **PDF discharge-curve reports** with per-cell knee markers upon test completion.

---

## Project Roadmap & Status

- **Stage 1 — Scaled Desktop Prototype & Core Software Pipeline (v1.2): COMPLETED**
  - Validated low-power hardware rig, closed-loop Constant Power Lua controller, $dV/dt$ knee cutoff, unified mLRS control/telemetry link, and automated CSV/PDF report generation.
- **Stage 2 — Full-Scale High-Power Deployment (3 kW – 6 kW): IN PROGRESS**
  - Scaling the validated architecture to a heavy-duty structural frame with a ballistic safety containment cage, thermal sensor array, and high-load PID tuning.
