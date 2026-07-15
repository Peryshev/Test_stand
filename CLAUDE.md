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
  - `fonts/` — custom UI/PDF font assets, loaded at runtime (not compiled
    in) via `QFontDatabase` — see the "Custom font" bullet under
    [Architecture](#python-ground-station-app-zshan). Currently holds
    **Share Tech Mono** (`ShareTechMono-Regular.ttf` + its `OFL.txt`
    license) — drop in a different `.ttf` to switch fonts app-wide, no
    code changes needed.
  - `build/`, `dist/` — PyInstaller output for a frozen Windows executable
    (`TestStandTelemetry.exe`) and macOS `TestStandTelemetry.app`. Build
    artifacts, not source.
  - `dist/reports/` — sample CSV/PDF test reports from a much earlier run.
    Output, not input, and now stale as a location — see the next bullet.
    **Test reports are no longer written under `Zshan/` at all** — both the
    CSV and PDF now save together to `~/Desktop/Bat_test_Reports/
    YYYY-MM-DD/` (see the "PDF report" bullet under
    [Architecture](#python-ground-station-app-zshan)); there is no local
    `reports/` folder any more.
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
    resets on DTR/RTS assert, which pyserial does by default on open. The
    *how* differs by platform - plain pre-open assignment on Windows,
    an atomic ioctl on macOS/Linux - see decisions #4 and #8 below.
  - Baud is fixed (`DEFAULT_BAUD`, 115200 — a dummy value, see decision #6)
    with no visual selector; a CLI positional arg can still override it for
    scripted/simulator invocations (`self._connect_baud`).
- **`Dashboard`** (`QMainWindow`) — builds the connection bar, live value
  tiles, and two `pyqtgraph` plots: voltage (top, growing time window - see
  decision #3-era notes) and measured-vs-target power (bottom, independent
  auto-centering window, SMA-smoothed for display only — see the "power
  curve smoothing" bullet). `refresh_plots()` runs on a 66 ms (~15 Hz)
  `QTimer`, decoupled from message arrival via a `_dirty` flag — this avoids
  redrawing on every single MAVLink packet.
  - **Port list filtering**: `refresh_ports()` only lists ports with a real
    USB `vid`/`pid` (drops Bluetooth-Incoming-Port, debug-console, paired
    Bluetooth audio devices — all report `vid=None`). It does **not**
    dedupe by `(vid, pid, serial_number)` any more — see decision #20; two
    `/dev/cu.*` aliases for what looks like the same chip are not
    guaranteed interchangeable in practice.
  - **Power curve smoothing**: `_trailing_moving_average()` (a causal,
    ramp-up-aware moving average, `WATT_SMOOTH_N` samples ≈0.67s) is applied
    to `curve_watt`/`curve_wtarg` **for display only** — raw sensor noise at
    bench power levels otherwise buried the PID's actual tracking behavior.
    `self.buffers`/CSV/PDF keep the raw, unsmoothed values.
  - **Bracket accents**: `GridBracketOverlay` is a `pg.GraphicsWidget`
    parented directly to each plot's `ViewBox` (not the outer widget), sized
    to the ViewBox's own pixel rect via `sigResized` — this pins the corner
    accents to the actual grid/data area, not the axis-label gutters or the
    footer strip below. The small pyqtgraph "A" autoscale button is
    similarly nudged inward from its default flush-corner position via
    `_inset_auto_button()` (wraps `autoBtn.setPos`).
  - **Status label**: locked to a single line (`setWordWrap(False)`); all
    status text funnels through `_set_status()`, which elides long text
    (full text still in the tooltip) and suppresses the connect-retry-loop's
    raw `"Connection failed (...), retrying ..."` spam in favor of an
    animated `"Establishing Link..."` indicator
    (`_start/_stop_connecting_animation`) — the raw spam used to make the
    label flash and grow to several lines during a slow handshake.
- **Discharge-curve markers** (ARM / PLATEAU / KNEE): three `pg.InfiniteLine`
  markers on the voltage plot, drawn at `MARKER_LINE_OPACITY` (50%, so they
  don't overpower the grid), each labeled with per-cell voltage computed
  via a **Betaflight-style cell count** (`_betaflight_cell_count`,
  `ceil(V/4.3)`) that is separate from `_detect_cell_count` (which drives
  the voltage-axis autoscale/lock and is untouched). Labels sit near the
  bottom of the chart (`MARKER_LABEL_Y_POS`, a per-marker dict, not a single
  shared value) — PLATEAU is staggered a bit higher than ARM/KNEE because
  ARM and PLATEAU are usually close together in time (both early in a
  test), and same-height labels would otherwise overlap. Detected
  incrementally in `_update_markers()`, called once per `ST_Volt` sample
  while recording:
  - **ARM** = the instant "Rec LOG" is pressed (`start_test()`). There is no
    ARM flag in the MAVLink telemetry stream (the Lua's `ch8` arm switch is
    read FC-side only), so recording-start is the closest operationally
    meaningful "armed, tracking consumption" instant — mAh/Wh accumulation
    starts here too.
  - **KNEE** (plateau exit / terminal drop) is a direct port of the Lua
    controller's deep-knee drop detector (`ema_v`/`ema_dv_dt`/
    `DROP_TICKS_REQUIRED`, same alphas/thresholds — see `MARKER_*`
    constants) so the Python-side marker lands on the same event the FC
    itself would disarm on.
  - **PLATEAU** (sag settling down) is a **new** detector, not a port of
    existing code — same shared EMA-smoothed rate signal as KNEE, but
    watching for the opposite condition (rate near zero, sustained). Its
    thresholds (`MARKER_SAG_*`) are a first-pass heuristic, not yet tuned
    against real pack data — see Open items.
  - `_reset_markers()` clears all three (and the EMA detector state) on
    `reset_curve()`/each new `start_test()`; it does **not** touch
    `self.log_meta` (Log Set data persists across Clear).
- **Log Set modal** (`LogSetDialog`, a `QDialog`): battery meta-data
  (Battery Name, Weight (g), Cells, Voltage Range) entered once via the
  "Log Set" button, stored in `self.log_meta`, consumed by the PDF report's
  meta-data block. Styled to match the main dashboard, not the OS-native
  dialog look.
- **Live consumption tiles**: `self.total_mah`/`self.total_wh` are simple
  Euler/rectangular coulomb-counting accumulators (dt between committed
  15 Hz samples × `ST_Amp`/`ST_Watt`), reset at `start_test()`/`reset_curve()`
  and displayed in the side panel. This is a quick live readout, distinct
  from the PDF's more precise trapezoidal (`np.trapz`) post-hoc integration
  over the full recorded series — see the PDF bullet.
- **Custom font**: `load_custom_font()` scans `Zshan/fonts/*.ttf` and loads
  the first one found via `QFontDatabase.addApplicationFont`, applied
  globally (dashboard, Log Set modal, and PDF text via matplotlib's
  `font_manager`) by resolving it once in `main()` — before `Dashboard()` is
  constructed — and rebuilding the pre-computed `CONNECT_BTN_STYLE`/
  `DISCONNECT_BTN_STYLE` constants (originally built from the bare
  `MONO_FONT` string at import time, before a `QApplication`/
  `QFontDatabase` can exist) via `_connect_btn_style()`/
  `_disconnect_btn_style()` factory functions. Falls back to the
  Consolas/Menlo stack if no `.ttf` is present. **On a frozen macOS `.app`,
  the bundled `fonts/` folder is NOT next to the executable** — PyInstaller's
  `BUNDLE()` step relocates `datas` into `Contents/Resources/`, a sibling of
  `Contents/MacOS/` where `sys.executable` actually lives — so `_fonts_dir()`
  checks both locations. `TestStandTelemetry.spec` must list
  `datas=[('fonts', 'fonts')]` for the folder to be bundled at all.
- **Timestamps**: elapsed time uses the flight controller's `time_boot_ms`
  (from each message), not wall-clock `time.time()`, so plots/reports reflect
  true measurement time even if RC-link buffering causes bursty delivery.
  Falls back to wall-clock only if `time_boot_ms` is missing or non-monotonic
  (e.g. FC reboot mid-test). See the FC-clock decision record below.
  - Recording: a "row" is committed to `self.records` once `ST_PWM` arrives
    (it's the last field of each 15 Hz telemetry burst) — don't reorder the
    `WANTED` list in the Lua script without checking this assumption.
- **PDF report + unified save** (`save_report()`): CSV and PDF now save
  **together**, both via `pathlib.Path`, to
  `~/Desktop/Bat_test_Reports/YYYY-MM-DD/HH-MM-SS_<BatteryName>_Log.{csv,pdf}`
  (`REPORT_DIR_NAME = "Bat_test_Reports"`, date folder created on demand via
  `Path.mkdir(parents=True, exist_ok=True)`). `_sanitize_filename_part()`
  turns the Log Set battery name into a filesystem-safe segment (falls back
  to `"Battery"` if the name field was never filled in). There is no longer
  a `reports/` folder next to the app at all — see Repository layout.
  - **PDF content**: a **dark-themed, single-curve** matplotlib page styled
    to match the app's palette — ONLY the voltage discharge curve, plus a
    meta-data block (from Log Set) positioned close above the plot (not
    floating in dead space near the top), and calculated figures: Total
    Test Duration, Consumed (mAh) and Total Energy (Wh) — both via
    trapezoidal (`np.trapz`) integration over the **whole recorded series**,
    not limited to the PLATEAU–KNEE window — and Energy Density (Wh/kg,
    requires a nonzero Weight in Log Set). "Average Plateau Voltage" and
    the old plateau-window-limited "Useful Energy" were removed — tying a
    customer-facing number to whether the (unvalidated, see Open items)
    PLATEAU/KNEE heuristics happened to fire on a given run was judged not
    worth the fragility; the simpler whole-test totals are always
    computable.
  - **The curve itself is a snapshot of a live-styled pyqtgraph widget, not
    a hand-drawn matplotlib line** — `_render_voltage_curve_image()` builds
    an off-screen `pg.PlotWidget` from the **full** recorded series (not
    `self.top`, which is capped by `VOLT_BUF_LEN` to ~22 minutes of
    samples — snapshotting the live widget directly would silently
    truncate a longer test), styled identically to the dashboard (dark
    background, grid, the same `GridBracketOverlay` corner accents,
    50%-opacity markers with per-cell labels), and exports it via
    `pyqtgraph.exporters.ImageExporter` to a temp PNG that gets `imshow`'d
    into the matplotlib page (`ax.axis("off")`, since the image already has
    its own axes/ticks baked in). This guarantees the PDF looks exactly
    like the live view instead of hand-duplicating the styling in a second
    rendering engine that could drift out of sync. A never-shown
    `PlotWidget` doesn't get a real Qt layout pass, though, which left the
    axis-title text overlapping the tick numbers — fixed by forcing one
    layout cycle through a fully transparent (`setWindowOpacity(0.0)`)
    `Qt.Tool` window before exporting, so there's no visible flicker on
    screen during "Save Log" (a literal off-screen position doesn't work —
    macOS clamps out-of-bounds window positions back onto the primary
    screen). Marker times stored on `Dashboard` are connection-relative
    (`self.volt_x` coordinates); they're converted to recording-relative
    (`df`'s `Elapsed_s` origin) by subtracting `self.marker1_t` before use
    in both `save_report()` and `_render_voltage_curve_image()`.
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

**Building a macOS app bundle (parallel to the existing Windows `.exe`):**
PyInstaller is a build-only tool, not a runtime dependency — it's not in
`requirements.txt`; install it in the venv separately (`pip install
pyinstaller`). Build for the platform you're on (PyInstaller does not
cross-compile — the existing `Zshan/dist/TestStandTelemetry.exe` was built on
Windows, not here):
```
cd Zshan
pyinstaller --windowed --name TestStandTelemetry test_stand_app.py
# or, to reuse the exact same recipe: pyinstaller TestStandTelemetry.spec
```
Output: `Zshan/dist/TestStandTelemetry.app` (already covered by
`.gitignore`, same as `build/`/`dist/`). `TestStandTelemetry.spec` (the
generated build recipe) *is* checked in, so the build is reproducible —
prefer `pyinstaller TestStandTelemetry.spec` over the bare CLI form above
when rebuilding, since the spec carries `datas=[('fonts', 'fonts')]`
(needed for the custom-font feature, see Architecture) that the plain CLI
invocation wouldn't include.

- **Use `--windowed` alone, not `--windowed --onefile` together.**
  PyInstaller itself deprecates that combination on macOS ("a .app bundle
  can not be a single file... clashes with macOS's security", becomes a
  hard error in PyInstaller v7) — a `.app` is inherently a directory, so
  onedir (the default without `--onefile`) is the only supported shape here.
- **First launch after a fresh build is slow (tens of seconds) with no
  window visible yet — this is expected, not a hang.** matplotlib rebuilds
  its font cache the first time it runs from a new build output path,
  which blocks on the `import matplotlib.pyplot` line inside
  `test_stand_app.py`, before `QApplication`/`Dashboard()` are even
  created. Confirmed via a minimal frozen diagnostic that isolated imports
  one at a time: every other import (numpy, pandas, pyqtgraph, PyQt5,
  pymavlink, pyserial) was near-instant; `matplotlib.pyplot` alone took
  20–40+ seconds. Don't judge a fresh build as broken from a `ps`/log check
  in the first ~10 seconds — wait it out (or open Console.app and watch
  for the `qt.qpa.fonts` line, which prints right after `Dashboard()`
  finishes constructing).
- **Unsigned build — Gatekeeper will warn on any *other* Mac.** No Apple
  Developer signing/notarization is set up, so copying the `.app` to
  another machine (AirDrop, download, etc.) gets it the
  `com.apple.quarantine` flag, and macOS will refuse to open it via normal
  double-click ("cannot be opened because the developer cannot be
  verified"). Fix on the receiving Mac: right-click → Open once, or `xattr
  -d com.apple.quarantine TestStandTelemetry.app`. A fresh local build
  (like the one made during development) doesn't have this flag and opens
  normally on the machine that built it.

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
   ("bootloop" fix) — the Windows mechanism.** The mLRS module (ESP32-based)
   resets when DTR/RTS are asserted, because that's the standard auto-reset
   trigger used for flashing firmware. Default pyserial/Windows driver
   behavior asserts these lines on port open, causing the module to
   continuously reboot on connect. Fix: explicitly set `dtr = False; rts =
   False` immediately when opening the serial connection — implemented in
   `MavlinkWorker._open()` in `test_stand_app.py` via a monkey-patched
   `serial.Serial` constructor. **This plain version is Windows-only** —
   see decision #8 for why macOS needs a different mechanism for the same
   underlying problem.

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

8. **The Windows DTR/RTS fix (decision #4) doesn't carry over to macOS as-is
   — it needs an atomic ioctl instead.** Discovered when the bootloop
   reappeared on the first macOS build/test of this app, even with decision
   #4's fix in place. Root cause: the mLRS module's ESP32 uses the standard
   two-pin auto-reset circuit (same one esptool/Arduino use), which is
   deliberately built so that DTR+RTS asserted *together*, or deasserted
   *together*, does **not** reset the chip — only a *mismatch* between them
   (even a transient one) does. `pyserial`'s own `Serial.open()` applies a
   pre-set `dtr`/`rts` value as two **separate** ioctls
   (`_update_dtr_state()` then `_update_rts_state()`), which is exactly
   such a mismatch window - and it happens inside `open()` itself, so
   correcting `.dtr`/`.rts` again afterwards (the first thing tried) is
   already too late. On Windows this two-step application apparently
   doesn't produce a mismatch the ESP32 notices (different COM port driver
   internals), which is why decision #4's plain version was enough there
   but not here.
   Fix (macOS/Linux only, gated on the target starting with `/dev/`):
   monkey-patch the freshly-constructed `Serial` instance's
   `_update_dtr_state`/`_update_rts_state` to no-ops *before* calling
   `.open()`, so pyserial's own per-line updates never run, then clear
   both DTR and RTS bits in a single `fcntl.ioctl(fd, TIOCMSET, ...)` call
   right after opening - one atomic transition, no in-between mismatched
   state for the reset circuit to catch. Falls back to the old plain
   `dtr = False; rts = False` if the ioctl raises (e.g. a device that
   doesn't support `TIOCM*`). Implemented in `MavlinkWorker._open()`;
   confirmed fixing the reboot loop on the real mLRS/ESP32 module.

9. **Marker 1 (ARM) is recording-start, not a real ARM signal.** MAVLink
   telemetry from the Lua controller has no arm/disarm flag — `ch8` (the arm
   switch) is only read FC-side. Rather than invent an unreliable proxy
   (e.g. a PWM threshold — `SPIN_ARM_PWM` 1060 vs. hard-zero 1000 is a very
   tight gap to detect reliably over noisy telemetry), the moment "Rec LOG"
   is pressed is treated as the operationally meaningful "armed, tracking
   consumption" instant. mAh/Wh accumulation and Marker 1 both anchor here.

10. **Marker 3 (KNEE) reuses the Lua's exact drop-detection constants;
    Marker 2 (PLATEAU) is a new, untuned heuristic.** The user's spec
    explicitly said to reuse "existing drop-detection code" for the
    terminal-drop marker, so `MARKER_ALPHA_V`/`MARKER_ALPHA_DV`/
    `MARKER_DROP_MULTIPLIER`/`MARKER_MIN_DROP_RATE`/
    `MARKER_DROP_TICKS_REQUIRED` are ported 1:1 from the Lua's `ema_v`/
    `ema_dv_dt`/`DROP_TICKS_REQUIRED` (same alphas and thresholds), so the
    Python-side marker lands on the same event the FC itself would disarm
    on. There's no equivalent existing code for detecting the *end* of the
    initial sag (Marker 2/PLATEAU), so `MARKER_SAG_*` is a new, symmetric
    detector built in the same style (shares the same EMA-smoothed rate
    signal) but with thresholds that are a first-pass guess, not validated
    against a real discharge curve yet — see Open items.

11. **Bracket corner accents moved from the outer widget to the ViewBox
    itself.** The original `BracketPanel` (a `QFrame.paintEvent` override)
    wrapped the *entire* plot container, including the axis-label gutters
    and the footer strip below — so the accents didn't actually frame the
    grid/data area the way they looked like they should. Fix: 
    `GridBracketOverlay`, a `pg.GraphicsWidget` set as a direct child of
    the `ViewBox` (`setParentItem`-style via the `parent=` constructor arg)
    and sized to the ViewBox's own pixel rect (`vb.width()`/`vb.height()`,
    resynced on `sigResized`) — a `ViewBox`'s own rect *is* exactly the
    grid/data area by construction (axis labels live in separate
    `AxisItem`s in the `PlotItem`'s layout), so this needs no manual
    axis-width bookkeeping and stays correct through zoom/resize
    automatically. `BracketPanel` was removed since nothing else used it.

12. **PDF reports moved off `reports/` and onto the Desktop.** Per a
    specific ask to route reports somewhere more discoverable for a
    non-technical operator, `save_report()` now writes the PDF to
    `~/Desktop/Bat_test_Report/` (created on demand) while the CSV stays in
    the original `reports/` folder next to the app/exe — the CSV is treated
    as the raw-data artifact (fine buried next to the app), the PDF as the
    human-facing one (should be somewhere obvious).

13. **Custom font must be resolved after `QApplication` exists, before
    `Dashboard()` is constructed.** `QFontDatabase.addApplicationFont`
    requires a live `QApplication`, but `CONNECT_BTN_STYLE`/
    `DISCONNECT_BTN_STYLE` were originally plain module-level constants
    built from `MONO_FONT` at *import time* — before any `QApplication`
    could exist. Fixed by turning them into factory functions
    (`_connect_btn_style()`/`_disconnect_btn_style()`) called from `main()`
    right after `load_custom_font()` resolves the real font family, so
    every f-string elsewhere in `Dashboard.__init__` (which only runs after
    `main()` has already updated the module-level `MONO_FONT`) picks up the
    resolved value automatically.

14. **PyInstaller's macOS `BUNDLE()` splits the executable from bundled
    `datas`.** Caught before it could ship as a silent failure: a first
    `datas=[('fonts','fonts')]` build looked fine in `find`'s file listing,
    but the executable lives in `Contents/MacOS/` while `BUNDLE()`
    (macOS-only; plain `COLLECT()` on Windows doesn't do this) relocates all
    `datas` into `Contents/Resources/`, a *sibling* of `Contents/MacOS`, not
    a subfolder of it — so the then-current `app_dir()/fonts` lookup
    wouldn't have found it at runtime. `sys._MEIPASS` doesn't point at
    `Resources/` either (checked via a minimal diagnostic build — it
    resolved to `Contents/Frameworks`, also not where `datas` land). Fixed
    by checking both `app_dir()/fonts` (source runs, Windows onedir) and
    `dirname(app_dir())/Resources/fonts` (macOS `.app`, only when
    `sys.frozen`) in `_fonts_dir()`, then verified the real font family
    resolves correctly in the rebuilt frozen app.

15. **A bug report describing UI freezing/lag on connect ("serial parsing
    blocking the GUI thread") did not reproduce.** `MavlinkWorker` has been
    a proper `QThread` reporting back via queued Qt signals since the
    project's first version (see decision #1's era) — it was never running
    on the main thread. Rather than "fix" already-correct threading,
    verified it under a synthetic stress test: a second `QThread` flooding
    `Dashboard.on_sample()` with 37,500 signal emissions in ~1 second (far
    beyond anything a real 15 Hz mLRS link could produce) — the main
    thread's own 15 ms UI timer never gapped by more than ~51 ms, and a
    button click fired mid-flood registered in ~65 ms. The described
    symptoms (rapid status flashing, multi-line handshake text) match the
    already-fixed status-label bug (see the "connection handshake" bullet
    under Architecture) — likely observed on a build from before that fix,
    or before the ESP32 reboot-loop fix (decision #8), both of which
    produce exactly this kind of connect-time instability from the link
    layer, not from GUI threading.

16. **PDF discharge curve is a snapshot of a live-styled pyqtgraph widget
    (`ImageExporter`), not redrawn in matplotlib.** Explicitly suggested as
    the preferred approach, and it solves a real problem: matplotlib and
    pyqtgraph are two different rendering engines, so hand-maintaining
    matching dark-theme/grid/corner-bracket styling in both would drift out
    of sync over time. Rendering from the full recorded series (not the
    live-capped `self.top`) was a deliberate choice over the literal
    "snapshot the live widget" reading of the suggestion, to avoid a
    silent correctness bug on any test longer than `VOLT_BUF_LEN`'s
    ~22-minute cap — see the "PDF report" bullet under Architecture for the
    off-screen-layout-pass wrinkle this approach ran into and how it was
    fixed (a transparent `Qt.Tool` window, not a literal off-screen
    position — confirmed macOS clamps out-of-bounds window positions back
    onto the primary screen, so that would have flashed visibly).

17. **Marker labels all moved to the bottom of the chart — but not all to
    the exact same height.** The ask was literally "move labels to the
    bottom," but ARM and PLATEAU commonly land close together in time
    (both early in a test, since PLATEAU is "sag settling down" shortly
    after ARM), so identical label heights collided into unreadable
    overlapping text in testing. `MARKER_LABEL_Y_POS` became a per-marker
    dict (PLATEAU staggered higher) rather than one shared value, still
    satisfying "near the bottom" for all three.

18. **Report save-path and energy metrics both changed to be simpler and
    less marker-dependent.** The save folder is now plural
    (`Bat_test_Reports`, replacing the earlier singular
    `Bat_test_Report`) with a `YYYY-MM-DD` subfolder and unified CSV+PDF
    filenames — a deliberate, explicit spec (see the "PDF report + unified
    save" bullet under Architecture) rather than an incremental tweak, so
    it fully replaces the earlier single-folder PDF-only version rather
    than layering on top of it. Energy figures moved from a
    PLATEAU-to-KNEE-window calculation to whole-test integration for the
    same reason as decision #16's marker-window remark above: a
    customer-facing PDF number probably shouldn't silently go missing
    just because an unvalidated marker heuristic didn't fire.

19. **A flapping `link` signal was rewriting the status label and Rec
    LOG's enabled state dozens of times a second - fixed with a single
    symmetric debounce, not two one-sided ones.** A real bug, confirmed via
    a synthetic flapping-link stress test (149,609 rapid up/down cycles in
    2 seconds): `on_link()` used to react to every single transition
    immediately, and `_set_status()` independently reset the connecting
    animation on the "Connected to ..."/"Read error ..." messages that
    accompany each flap - together these fought each other and rewrote the
    label ~2x per flap cycle (133,672 times measured in one run). The fix
    that actually worked: `on_link()` now only records the latest state
    (`self._pending_link_up`) and (re)arms one singleShot timer
    (`_link_debounce_timer`, `LINK_DOWN_DEBOUNCE_MS` = 400ms); only
    `_apply_link_state()`, run once the timer actually fires (i.e. the
    link has been quiet for 400ms), touches the UI - so a flap faster than
    400ms produces **zero** UI updates until it settles. `_set_status()`
    now suppresses `"Connection failed"`, `"Read error"`, and `"Connected
    to"` entirely (`_apply_link_state` owns that text instead) - the first
    attempt only suppressed `"Connection failed"`, which wasn't enough
    since the other two messages independently reset the animation timer
    on every cycle. A separate, always-incrementing `self._reconnect_count`
    (not debounced) is surfaced in the status tooltip as a diagnostic - if
    it climbs fast on a real unit, that's the flapping-link symptom this
    fixes the *display* of, not necessarily the underlying cause (see
    decision #15 and the USB-brownout open item below).
    `disconnect_link()` bypasses this debounce entirely and applies its
    "down" state immediately, since a user clicking Disconnect is a
    deliberate, final action that shouldn't wait ~400ms to be reflected.

20. **Port-list dedup (part of decision from an earlier session) was
    reverted while chasing a low/fluctuating-throughput report — the
    actual cause turned out to be two app instances open at once, both
    competing for the same serial port.** After decision #19 fixed the
    status-flashing symptom, real bench testing still showed persistently
    low/fluctuating kb/s and Hz, and the operator noticed the port
    dropdown had gone from 2 entries to 1 compared to a known-good earlier
    build — a real, independent observation, but a red herring for *this*
    incident. The actual cause: two running instances both had the port
    open simultaneously, splitting/corrupting the byte stream between them
    (pyserial doesn't enforce exclusive locking on macOS/Linux), and quite
    possibly each instance's own DTR/RTS-deassert-on-open sequence (see
    decision #8) fighting the other's, re-triggering the exact kind of
    reset-pin mismatch that sequence exists to avoid.
    The dedup-by-`(vid, pid, serial_number)` logic (see the now-corrected
    "Port list filtering" bullet under Architecture) was originally built
    and tested only against this project's dev machine, where two
    `/dev/cu.*` aliases for one chip were confirmed identical hardware —
    that doesn't generalize (macOS can list the same VID/PID under a
    generic driver's alias and a vendor-driver alias backed by *different
    kernel driver paths*, which could in principle behave differently even
    with identical USB identifiers). The dedup removal is kept anyway —
    showing every real port with a `vid`/`pid` is strictly safer than
    guessing which alias to hide, even though it wasn't the fix for this
    particular incident. **Takeaway for next time a "connection is
    flaky/slow" report comes in: check for a second running instance of
    the app *first*, before assuming a code regression** — `ps aux | grep
    TestStandTelemetry` (or Activity Monitor) is the fastest way to rule
    this in or out.

21. **First real bench-hardware PDF report exposed raw voltage-sense noise
    dominating the discharge curve, and undersized marker-label text.**
    Both bugs only showed up against real hardware data, not the synthetic
    test signals used earlier — real `ST_Volt` noise is much larger
    relative to a short test's voltage range than any synthetic curve had
    modeled, and the report renders the *entire* test at a fixed 1800px
    width regardless of duration, so a short test gives each sample far
    more horizontal space than the live dashboard's wider default time
    window does - individual sample jitter that's visually compressed away
    live was fully exposed in the report. Fixed with the same "smooth for
    display only" approach as `WATT_SMOOTH_N` (decision predates this
    entry): `VOLT_REPORT_SMOOTH_N` (15 samples ≈ 1s) applied to the
    voltage curve inside `_render_voltage_curve_image()` only — the CSV's
    `ST_Volt` column and the marker-detection EMA are untouched, so
    detection accuracy and recorded data aren't affected. Separately, the
    `pg.InfiniteLine` marker labels had no explicit font set (pyqtgraph's
    small default), and shrank further from being downscaled to fit the
    PDF page - fixed via `line.label.setFont()` with an explicit 20pt bold
    `QFont`, confirmed via a rendered crop that the label text is now
    clearly legible at the actual size it appears in the PDF.

22. **Decision #21's smoothing wasn't the real fix for "noisy" reports -
    the Y-axis scale was.** A follow-up real-hardware report still looked
    jagged even with `VOLT_REPORT_SMOOTH_N` applied; the actual cause was
    `_render_voltage_curve_image()` calling `plot.getViewBox().autoRange()`
    for the Y axis, which zooms tightly to *this test's own* observed
    min/max. A genuinely small, real fluctuation (tens of mV, e.g. ESR
    noise from current draw) autoranged to fill the entire visible chart
    height reads as alarming "noise," even though it's a tiny fraction of
    the pack's actual usable range - and the live dashboard never does
    this (its voltage plot uses a fixed, cell-count-locked Y range via
    `_lock_voltage_scale`, never autoranged to the live data). Fixed by
    reusing that exact same fixed range (`self.cell_count * CELL_MIN_V` to
    `self.cell_count * CELL_MAX_V + CELL_TOP_PAD_V`) for the report's Y
    axis too, falling back to `autoRange()` only if `self.cell_count` is
    somehow unset. X axis still fits the actual test span (`setXRange`
    with a small padding) - only Y needed the fixed-range treatment.
    Verified both ways: a small real fluctuation (~0.07V on a 2S pack)
    now renders as a correctly-flat line, and a real multi-cell full
    discharge (sag/plateau/knee) still reads clearly against the same
    fixed scale. Marker label font bumped further, 20pt → 30pt, per a
    second explicit ask to make it bigger still.

23. **Markers decoupled from Rec LOG - they now run continuously from
    connect/Clear, independent of recording state.** Previously ARM was
    literally "the instant Rec LOG is pressed" and PLATEAU/KNEE detection
    only ran `if self.recording`. Per an explicit ask, markers should be
    visible on the live graph just from watching telemetry, whether or not
    the operator is recording a report. `_init_markers()` (new) now arms
    on the first `ST_Volt` sample of a session, same trigger as
    `_lock_voltage_scale`/cell-count detection - `start_test()` no longer
    touches marker state at all. This broke an assumption `save_report()`
    relied on (`marker1_t` == recording-start, used to convert marker
    times into the CSV's `Elapsed_s` origin) - fixed by capturing a
    separate `self.rec_start_elapsed_s` in `start_test()` for that
    conversion, and clipping any marker whose converted time falls outside
    `[0, duration_s]` (e.g. ARM, if the operator watched the live curve for
    a while before pressing Rec LOG - it's real, but it isn't *in* the
    recorded window, so the report can't sensibly place a line for it).
    Separately, PLATEAU gained a precondition: it now requires an actual
    elevated fall-rate event (`MARKER_SAG_DETECT_RATE`, 0.08 V/s sustained
    `MARKER_SAG_DETECT_TICKS`/~330ms) before a later "stabilized" reading
    is allowed to count - replacing a cumulative-drop check
    (`MARKER_SAG_MIN_DROP_FRAC`) that could false-positive on a battery
    that starts already partially discharged: ordinary gentle drift can
    coast under the stable-rate threshold on its own with no real sag
    beforehand, which isn't a plateau, it's just the whole curve. Verified
    with three synthetic cases: markers detect correctly with recording
    never started at all; a gentle sag-free decline (mimicking an
    already-partial battery) no longer produces a false PLATEAU; and
    `save_report()` correctly clips an ARM that occurred before Rec LOG was
    pressed instead of erroring or misplacing it. The threshold needed one
    recalibration pass during testing - an initial 0.12 V/s guess was too
    strict for a realistic ~5-second sag ramp and never fired at all.
    `VOLT_REPORT_SMOOTH_N` also bumped 15 → 25 (~1.7s) as a further
    defensive smoothing increase per a repeated "still noisy" report -
    the Y-scale fix (decision #22) was confirmed still in place and is
    likely doing most of the real work here. **Both of these needed a
    second pass once real hardware data was available - see decision #24.**

24. **First real-hardware test after decision #23 exposed two more bugs:
    KNEE firing on the initial loading sag instead of a terminal collapse,
    and the report curve visibly over-smoothed.** Comparing a live-dashboard
    screenshot against its own saved PDF for the same run made both
    obvious: the live curve showed a sharp initial sag immediately
    misidentified as KNEE (with the real PLATEAU landing shortly after it,
    backwards from the intended ARM → sag → PLATEAU → ... → KNEE order),
    and the PDF's curve had visibly rounded-off corners the live view
    didn't have.
    - **Over-smoothing**: `VOLT_REPORT_SMOOTH_N`'s decision-#23 bump to 25
      (~1.7s) was the wrong direction - reverted to 10 (~0.67s, matching
      `WATT_SMOOTH_N`), light enough to preserve real multi-second
      transitions like a sharp sag corner or fast recovery.
    - **KNEE-on-initial-sag**: the drop detector (ported from the Lua, see
      decision #10) has no concept of "early in the test" vs. "late" - any
      sufficiently fast, sustained voltage drop qualifies, and a fresh
      pack's initial ESR-driven sag when load is first applied can easily
      be fast enough to qualify. Fixed by requiring KNEE to only arm after
      a **prior** sag episode has been seen and has since calmed for
      `MARKER_KNEE_ARM_TICKS` (~1s, new constant) - shorter than PLATEAU's
      full 3s stabilization, just enough to establish "not still mid-sag."
      The "was calm" state has to be snapshotted at the *start* of an
      elevated-rate episode (when rate first crosses the lower
      `MARKER_SAG_DETECT_RATE`, 0.08 V/s), not when the stricter
      `MARKER_MIN_DROP_RATE` (0.25 V/s) drop-detector itself first fires -
      a ramping rate crosses the lower bar first, so checking at the
      higher bar reads calm-ticks that this same episode has *already*
      zeroed out, silently blocking every drop from ever qualifying. This
      took two implementation passes to get right; a synthetic replay of
      exactly the reported curve shape (flat → sharp sag → plateau →
      gentle decline → recovery, no genuine terminal collapse) confirmed
      KNEE now correctly stays unset, while a separate synthetic case with
      a real post-plateau collapse still fires KNEE correctly.
    - **Known remaining gap, not fixed**: a battery that starts with *zero*
      initial transient (flat from t=0) and then goes straight into what
      *is* a genuine terminal collapse - with no earlier sag episode at
      all - won't fire KNEE either, since nothing in the voltage curve
      alone distinguishes "this is the first-ever elevated-rate event
      because it's a normal loading transient" from "...because it's
      already the terminal one." This is the "already-partial battery"
      case raised as a secondary consideration in decision #23 - tried a
      few candidate discriminators (a minimum starting voltage, a fixed
      grace period after ARM) and rejected all of them as too fragile
      (the real reported bug's own ARM voltage, 3.94V/cell, sits right in
      the ambiguous zone between "resting full" and "already partial," so
      voltage alone can't reliably tell them apart). Left as an open item
      rather than shipping an untested heuristic - flag it if it comes up
      in practice.

25. **Status label content redesigned around an old-school terminal/sci-fi
    aesthetic, and the link-stats side-panel tile removed.** Per explicit
    style direction: pre-connection now reads `AWAITING TELEMETRY` with a
    blinking solid block cursor (`▊`, ~1 Hz - `AWAITING_BLINK_MS`) instead
    of running dots, evoking an old DOS/terminal prompt. Post-connection
    reads `TELEMETRY FLOW` followed by a small traveling size-wave
    (`. . . o O o . .`, `FLOW_WAVE_TICK_MS`=150ms) and then the live
    Hz/kb-s/total stats inline, replacing the separate side-panel tile
    that used to show those numbers (removed entirely - `on_stats` now
    just updates the flow line's text, re-rendering it immediately if the
    flow animation is active). The wave was originally unicode dot
    variants (`· ∙ •` - middle dot / bullet operator / bullet) but those
    render at near-identical visual weight in the app's monospace font, so
    the "wave" wasn't visible; switched to plain `.`/`o`/`O`, which step
    unambiguously in any monospace font. `_set_status()` now stops both
    animations (not just the connecting one) before showing any other
    message, so e.g. "Saving report ..." doesn't fight with a still-ticking
    flow animation.

26. **KNEE still didn't fire on a real terminal collapse after decision
    #24 - `_m_calm_ticks` was being reset by noise, not just real sags.**
    A second real-hardware report (a clean V-shaped collapse-and-partial-
    recovery, exactly the shape KNEE exists to catch) showed the marker
    missing on both the live view and the PDF. Root-caused by reasoning
    through the state machine rather than re-running synthetic tests (per
    the standing "minimize testing" preference): `_m_calm_ticks` was
    zeroed on *every* tick where `rate` merely crossed the low
    `MARKER_SAG_DETECT_RATE` bar (0.08 V/s), not only on a *confirmed*
    sag episode (`MARKER_SAG_DETECT_TICKS` sustained). Real telemetry is
    noisy enough that brief 1-2 tick crossings of that low bar happen
    often during an otherwise-calm decline, without ever amounting to a
    real sag - each one was silently zeroing the calm counter, so it could
    go long stretches (in this case, ~100s of genuinely calm decline)
    without ever reaching `MARKER_KNEE_ARM_TICKS`, permanently blocking
    KNEE from arming even after a long, genuinely calm plateau. Fixed by
    only zeroing `_m_calm_ticks` once an episode is actually confirmed
    (`_m_sag_ticks >= MARKER_SAG_DETECT_TICKS`), not on every momentary
    threshold crossing - a one-line move, verified by compiling only (no
    synthetic re-test), on the reasoning that the failure mode is now
    structurally the same class of bug as decision #19's flapping-link
    fix (a debounced counter reset by noise instead of confirmed state).

## Open items / what's left

- **USB brownout reboot risk is not fully eliminated** — only the DTR/RTS
  cause (decision #4) has a code fix. If a bootloop is reported on a new
  laptop after that fix, suspect USB power delivery (decision #5) and test
  with a powered hub / USB 3.0 or Type-C port before assuming a regression.
- **No safeguard against two app instances running at once** — this was
  the actual root cause behind decision #20's investigation (both
  instances held the same serial port open, splitting/corrupting the
  data). Nothing currently stops or even warns about launching a second
  instance while one is already connected. A single-instance guard (e.g.
  a lock file, or checking for an already-running process before allowing
  a connection) would prevent a repeat of this exact confusion, but hasn't
  been requested/built — worth raising if it recurs.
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
- **Marker 2 (PLATEAU) thresholds are still unvalidated against a real
  pack.** `MARKER_SAG_STABLE_RATE`/`MARKER_SAG_STABLE_TICKS`/
  `MARKER_SAG_DETECT_RATE`/`MARKER_SAG_DETECT_TICKS` were chosen by
  reasoning about the shape of a typical discharge curve and confirmed
  against synthetic sag/plateau/knee test signals (decisions #10 and #23),
  not a real battery run — expect to retune these once real test data is
  available. `MARKER_SAG_DETECT_RATE` in particular already needed one
  recalibration (0.12 → 0.08 V/s) after a first guess didn't fire on a
  synthetic sag that was, in hindsight, fairly gentle - a real pack's
  actual sag steepness is still an open question. Decision #24's first
  real-hardware test already caught (and fixed) KNEE firing on the initial
  sag instead of a terminal collapse - treat this class of bug as
  expected until more real packs have been run through it.
- **KNEE won't fire for a battery with zero initial transient that goes
  straight into a genuine terminal collapse** (see decision #24's "known
  remaining gap"). Nothing in the voltage curve alone distinguishes a
  first-ever elevated-rate event that's a normal loading transient from
  one that's already the real thing - candidate fixes (starting-voltage
  cutoff, fixed grace period) were tried and rejected as too fragile
  against the one real data point available so far. If this recurs on
  real hardware, that's the evidence needed to design a better fix.
- **Betaflight-style marker cell count (`_betaflight_cell_count`) and the
  axis-autoscale cell count (`_detect_cell_count`) are two independent
  detectors that can disagree** — e.g. right at a boundary voltage, one
  might round up where the other doesn't. This is intentional (see the
  Architecture bullet on markers) but worth knowing if a marker's per-cell
  voltage label ever looks inconsistent with the voltage axis's scale.
- **The custom-font feature is live** (Share Tech Mono, in `Zshan/fonts/`) —
  if a different font is ever wanted, just swap the `.ttf` there; no code
  change needed. If `Zshan/fonts/` is ever emptied, the app silently falls
  back to the Consolas/Menlo stack rather than erroring.
- **The report save location has moved twice now** (`Zshan/reports/` →
  `~/Desktop/Bat_test_Report/` PDF-only → `~/Desktop/Bat_test_Reports/
  YYYY-MM-DD/` for both files, decision #18) — if reports ever seem to be
  "missing," check whether they're actually sitting in one of the earlier
  locations from a build made before this change, not actually lost.
  `Zshan/dist/reports/` is a stale sample from a much earlier run, not a
  live output path at all.
- **The link-debounce fix (decision #19) addresses the *display* of a
  flapping connection, not necessarily its root cause.** If
  `self._reconnect_count` climbs quickly during real bench testing, that
  confirms the link genuinely is dropping/reconnecting rapidly - at that
  point, treat it like any other reboot-loop report (decisions #4/#5/#8):
  suspect USB power delivery first (try a powered hub / USB 3.0 port)
  before assuming a code regression, since the DTR/RTS fix only covers
  one of the two known reboot triggers.
