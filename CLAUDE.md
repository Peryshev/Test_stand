# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Overview

An engineering test stand for motor/battery load testing on an ArduPilot-based
flight controller (e.g. a bench-mounted ESC + motor rig, not a real vehicle).
The project has two halves that communicate over MAVLink:

1. **Lua control scripts** (`stand_control*.lua`) — run on the ArduPilot flight
   controller as an ArduPilot scripting driver. They implement a "Constant
   Power" closed-loop controller: hold motor power (Watts) at a target value
   set by the operator's throttle stick, using RC channels for control/arm
   and PWM servo outputs to drive the ESC(s). Telemetry is pushed back over
   MAVLink `NAMED_VALUE_FLOAT` messages.
2. **Python ground-station app** (`Zshan/`) — a PyQt5 + PyQtGraph desktop app
   that connects to the flight controller (serial/UDP/TCP), plots the live
   telemetry, and on "Stop Test" saves a CSV + PDF report of the run. **This
   is the main code that gets edited going forward.**

There is no build system or test suite in this repo (no `README`, no CI
config) — it's a working electronics/firmware bench project, not a packaged
library. `Zshan/requirements.txt` covers Python dependencies (see
[Dependencies](#dependencies)).

## Repository layout

- **`Zshan/`** — the Python ground-station app. This is the active
  development target.
  - `test_stand_app.py` — the current full app; run this one.
  - `dashboard.py`, `named_value_reader.py` — earlier prototypes, kept for
    reference (see [Architecture](#python-ground-station-app-zshan)).
  - `mavlink_logger.py` — standalone CSV logger, independent tool.
  - `build/`, `dist/` — PyInstaller output for a frozen Windows executable
    (`TestStandTelemetry.exe`). Build artifacts, not source.
  - `dist/reports/` — sample CSV/PDF test reports from a prior run. Output,
    not input.
- `V1.0.0_HP_lowVcatch_basicV1/stand_control_V1.0.lua` and
  `V1.2.0_HP_lowVcatch_newMathV1/stand_control_V1.1.lua` — the two most
  recent Lua controller versions, kept live in the repo root. `V1.2.0` (newer
  math, voltage-sag detection) is the most complete; see
  [Architecture](#lua-controller-stand_controllua) for what changed between
  them.
- `Ardupilot settings /2.params` — full ArduPilot parameter dump for the
  bench vehicle (`Vehicle-Id Component-Id Name Value Type` format). Useful
  for cross-referencing RC channel functions, servo output functions, and
  safety parameters referenced by the Lua scripts.
- **`0_Start .zip`** — archived. This was the old staging folder holding the
  full Lua version history (V1–V4) and an earlier nested copy of the Python
  app. It has been compressed and is **out of scope** — don't unpack it or
  treat it as a source of truth; everything currently relevant has been
  promoted out of it into the folders above.

## Architecture

### Lua controller (`stand_control*.lua`)

Each file is a self-contained ArduPilot scripting driver with a single
`update()` function ArduPilot calls on a `LOOP_RATE_MS` (66 ms → 15 Hz)
schedule via `return update, LOOP_RATE_MS`. There is no module system —
`V1.2.0`'s script is a copy-edit of `V1.0.0`'s, not a shared-code refactor,
so behavior differences must be diffed file-by-file rather than assumed.

Common structure:
- **RC inputs**: ch2 = throttle stick, ch5 = AUTO mode switch (>1500 = on),
  ch8 = ARM switch (>1500 = armed). Loss of valid RC input forces motors off.
- **Safety gate**: if not armed or ch8 < 1500, output is forced to idle
  (`SPIN_ARM_PWM`, 1060 µs) or hard zero (1000 µs), integrator/state is reset,
  and telemetry is still sent before returning early.
- **AUTO mode (ch5 > 1500)**: on entry, latches `target_watts` to the current
  measured power and computes a `base_pwm` from the current throttle stick
  position. Then each tick computes `watt_error = target_watts - watts` and
  adjusts PWM output via a PI controller, clamped to `[SPIN_ARM_PWM, 2000]`.
  - Leaving AUTO mode (or losing arm) triggers `arming:disarm()` as a safety
    interlock — this is intentional, not a bug.
- **Manual mode**: throttle stick is linearly scaled from `[1000,2000]` into
  `[SPIN_ARM_PWM, 2000]` and sent straight to the servo output(s).
- **Telemetry**: `send_custom_telemetry()` pushes named floats over
  `gcs:send_named_float()`: `ST_Volt`, `ST_Amp`, `ST_Watt`, `ST_WTarg`,
  `ST_PWM`. **The Python app's `WANTED` list must match whatever the Lua
  script actually sends** — check both sides when changing telemetry fields.

`V1.0.0_HP_lowVcatch_basicV1` → `V1.2.0_HP_lowVcatch_newMathV1`: the PI
controller fans out to four servo output functions (94–97, for multiple
ESCs/motors) in both; `V1.2.0` adds "deep knee" voltage-sag detection on top
— an EMA-smoothed voltage derivative (`ema_v`, `ema_dv_dt`) detects a hard
voltage collapse (cell exhaustion), requires `DROP_TICKS_REQUIRED`
consecutive ticks above `MIN_DROP_RATE` to confirm it (debounce against
noise), then waits `GRAPH_DELAY_MS` (2 s) to let the tail of the sag render
on the live graph before calling `arming:disarm()`. Treat `V1.2.0` as the
version to build on.

Deploying a script: copy the chosen `stand_control*.lua` onto the flight
controller's SD card scripting directory (standard ArduPilot Lua scripting
workflow) — there is no build step.

### Python ground-station app (`Zshan/`)

Three files represent an evolution of the same idea, kept side by side — this
mirrors the incremental "vibecoding" process the app was originally built
with (see [History of decisions](#history-of-decisions)), so the step
numbering below is literal, not just descriptive:
- `named_value_reader.py` — "Step 1", a minimal CLI that prints incoming
  `NAMED_VALUE_FLOAT` values to the terminal. Good starting point for
  understanding the MAVLink message parsing (name is null-padded bytes/str,
  must be decoded/stripped).
- `dashboard.py` — "Step 2", adds a PyQt5 + PyQtGraph live dashboard
  (scrolling 500-sample window) but no recording/reporting.
- `test_stand_app.py` — "Step 3", **the current full app; edit this one.**
  Adds: connection UI (Serial/UDP/TCP, with port auto-refresh), start/stop
  recording, and CSV+PDF report generation on stop.
- `mavlink_logger.py` — a separate, simpler standalone CLI that logs raw
  `BATTERY_STATUS`/`SYS_STATUS` MAVLink messages (not the custom `ST_*` named
  floats) to CSV. Independent tool, not part of the dashboard pipeline.

Architecture of `test_stand_app.py`:
- **`MavlinkWorker`** (`QThread`) — owns the MAVLink connection
  (`pymavlink.mavutil`), runs a blocking `recv_match` loop, and emits Qt
  signals (`sample`, `status`, `link`, `stats`) back to the GUI thread. Never
  touches Qt widgets directly — all UI updates happen in slot callbacks on
  the main thread.
  - Serial opens have a special-case: DTR/RTS are deasserted before opening,
    because the target hardware (RadioMaster ESP32 telemetry passthrough)
    resets on DTR/RTS assert, which pyserial does by default on open. See
    the DTR/RTS decision record below for the full story.
- **`Dashboard`** (`QMainWindow`) — builds the connection bar, live value
  tiles, and two linked `pyqtgraph` plots (voltage on a fixed 10-minute
  scrolling window; PWM/target-power on a 500-sample scrolling window).
  `refresh_plots()` runs on a 66 ms (~15 Hz) `QTimer`, decoupled from
  message arrival via a `_dirty` flag — this avoids redrawing on every
  single MAVLink packet.
- **Timestamps**: elapsed time uses the flight controller's `time_boot_ms`
  (from each message), not wall-clock `time.time()`, so plots/reports reflect
  true measurement time even if RC-link buffering causes bursty delivery.
  Falls back to wall-clock only if `time_boot_ms` is missing or non-monotonic
  (e.g. FC reboot mid-test). See the FC-clock decision record below.
  - Recording: a "row" is committed to `self.records` once `ST_PWM` arrives
    (it's the last field of each 15 Hz telemetry burst) — don't reorder the
    `WANTED` list in the Lua script without checking this assumption.
- **Reports**: `save_report()` writes `reports/test_report_<timestamp>.csv`
  (via pandas) and a 3-panel matplotlib PDF (Voltage/Current,
  Power vs Target, PWM), into a `reports/` folder next to the script (or next
  to the frozen `.exe` when packaged — see `app_dir()`).
- CLI usage: `python test_stand_app.py [PORT_OR_ADDR [BAUD]]` prefills and
  auto-connects; hidden `--autotest[=N]` flag auto-starts/stops a recording
  after connecting (used for smoke-testing without manual clicking).

## Dependencies

**Software (Python).** Listed in [`Zshan/requirements.txt`](Zshan/requirements.txt) (unpinned) — `pip install -r Zshan/requirements.txt` into a venv. Verified working on macOS/Apple Silicon: `pip install` resolves arm64 wheels for every package, and PyQt5 (5.15.11, tested) successfully loads the `cocoa` platform plugin and constructs the `Dashboard` window — the usual Apple Silicon failure mode (missing/incompatible Qt platform plugin) does not occur here.
- `pymavlink` — MAVLink parser/encoder. Chosen over hand-rolling the binary
  protocol; understands the Pixhawk's telemetry natively (checksums,
  little-endian decoding, `NAMED_VALUE_FLOAT` extraction).
- `pyqtgraph` + `PyQt5` — real-time plotting and GUI. Chosen over plain
  Matplotlib for the live view because it doesn't lag/drop frames on a
  continuous 15 Hz stream (Matplotlib is still used, but only for the
  static, non-real-time PDF report).
- `pandas` — CSV export and report data prep.
- `matplotlib` — static PDF report generation (`Agg` backend, no display
  needed).
- `pyserial` — underlies `pymavlink`'s serial transport; also used directly
  for the DTR/RTS workaround (see below) and port listing.

**Hardware / link.** Telemetry travels Pixhawk (running ArduPilot 4.6.3, see
`Ardupilot settings /2.params`) → RC link → RadioMaster TX → USB Type-C
(virtual COM port) → laptop. The RF link uses **ELRS hardware flashed with
the [mLRS](https://github.com/olliw42/mLRS) firmware**, not stock
ExpressLRS/CRSF telemetry passthrough — relevant when debugging link-layer
issues (baud settings, telemetry passthrough behavior, module reboots).

**Running the app:**
```
cd Zshan
python test_stand_app.py                          # GUI, connect manually
python test_stand_app.py COM5 115200               # prefill + auto-connect (serial)
python test_stand_app.py udpin:127.0.0.1:14550      # simulator test (e.g. SITL)
```

There are no automated tests in this repo — verify changes by running the
app against a real flight controller or a SITL/simulated MAVLink stream
(`udpin:...`) and checking the live plots/telemetry tiles.

## History of decisions

Context that shaped the current design, captured from project discussion so
it isn't lost. Read this before "fixing" something that looks odd — it's
often deliberate.

1. **Python stack over LabVIEW.** LabVIEW's visual block-diagram approach
   bottlenecks on continuous binary streams like MAVLink. The Python stack
   (pymavlink + pyqtgraph + pandas) was chosen so the whole pipeline —
   parse → plot → detect voltage-sag disarm → auto-generate a PDF report —
   can be fully automated end to end, which isn't practical in LabVIEW.

2. **The app was built incrementally ("vibecoding"), one layer at a time,
   each tested before moving on** — this is *why* `named_value_reader.py`,
   `dashboard.py`, and `test_stand_app.py` exist as three separate files
   instead of one: Step 1 (data layer: connect + parse + print
   `NAMED_VALUE_FLOAT`), Step 2 (add `QThread` worker + PyQtGraph dual-plot
   GUI on top of the working Step 1 code), Step 3 (add recording, CSV export,
   matplotlib PDF report on top of the working Step 2 code). New features
   should generally follow the same pattern: get the data/logic layer right
   and tested before layering UI or export on top.

3. **Elapsed time uses the FC clock (`time_boot_ms`), never the laptop wall
   clock.** Using `time.time()` at packet-arrival time introduces jitter,
   because USB/Windows serial buffering delivers packets in bursts even when
   the FC sent them evenly — this showed up as visible "steps"/stalls on the
   live graph. `time_boot_ms` is a hardware timestamp taken at the moment the
   FC sampled the sensor, so it's immune to USB buffering and radio-link
   (mLRS) latency. Elapsed seconds = `(time_boot_ms - T_start) / 1000.0`,
   where `T_start` is the `time_boot_ms` of the first packet after "Start
   Test". Implemented in `test_stand_app.py` via `first_tbm`.

4. **DTR/RTS must be deasserted before opening the serial port
   ("bootloop" fix).** The mLRS module (ESP32-based) resets when DTR/RTS are
   asserted, because that's the standard auto-reset trigger used for
   flashing firmware. Default pyserial/Windows driver behavior asserts these
   lines on port open, causing the module to continuously reboot on connect.
   Fix: explicitly set `dtr = False; rts = False` immediately when opening
   the serial connection — implemented in `MavlinkWorker._open()` in
   `test_stand_app.py` via a monkey-patched `serial.Serial` constructor.

5. **A second, separate cause of the same reboot symptom: USB power
   brownout.** Even with the DTR/RTS fix applied, a laptop with a weak/USB
   2.0/battery-powered port may not supply enough current when the module's
   RF amplifier wakes up, triggering a brownout reset on the module itself
   (unrelated to DTR/RTS). If the bootloop persists after the DTR/RTS fix,
   the next thing to check is the USB port/hub, not the software.

6. **The USB baud rate to the mLRS module is a dummy value.** The
   Type-C connection is a virtual COM port (VCP); actual transfer happens at
   native USB bus speed, not UART speed. `pyserial`/`pymavlink` still require
   *some* number to open the port — 115200 is used for consistency with the
   FC-side telemetry baud, but it doesn't need to match any hardware
   setting (there is no radio-side "USB baud" parameter to tune).

7. **`pymavlink` is intentionally used passively.** Unlike Mission Planner,
   `mavutil` does not auto-send `REQUEST_DATA_STREAM` or otherwise alter FC
   telemetry rates — it only listens. This is relied upon: the app must not
   start requesting standard streams (GPS/attitude/etc.), since that would
   compete with the custom 15 Hz `ST_*` telemetry for radio bandwidth.

## Open items / what's left

- **USB brownout reboot risk is not fully eliminated** — only the DTR/RTS
  cause (decision #4) has a code fix. If a bootloop is reported on a new
  laptop after that fix, suspect USB power delivery (decision #5) and test
  with a powered hub / USB 3.0 or Type-C port before assuming a regression.
- **`requirements.txt` is unpinned** — package names only, no version pins.
  Works today (verified on macOS/arm64, see Dependencies), but a future
  upstream release could break something silently; worth pinning versions
  once the app is stable.
- **No automated tests** — all verification is manual, either against real
  hardware or a SITL/simulated MAVLink stream (`--autotest` flag exists for
  smoke-testing the record/save flow without manual clicking, but nothing
  asserts correctness automatically).
- **Earlier Lua versions (V1, V2) and the pre-cleanup Python app copy** only
  exist inside the archived `0_Start .zip` — if the full version history is
  ever needed again, it has to be unzipped explicitly; it's not part of the
  active tree.
