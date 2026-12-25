# Desktop app internals

`perpetual_app/` is the Qt (PySide6) desktop app for Windows. This page is for people changing
the app. How to use it is in the [app guide](../APP_GUIDE.md); the commands it sends are defined in
[USB/Bluetooth](USB.md).

## Principles

- **The board decides.** Arming readiness, configuration validity, calibration acceptance and
  the arming state always come from firmware replies. Python never duplicates those checks and
  never shows an optimistic state before the board acknowledges it.
- **Nothing is saved implicitly.** Rule edits stay in a local draft until Apply;
  each device setting has its own Save. There is no auto-save and no save-all.
- **No fake data.** Missing measurements stay missing in live views and plots. The only
  exception is the illustrative battery trace of simulated recordings, which is display-only.
- **Behavior never depends on displayed text.** Use codes, job kinds and flags; texts are
  translated.

## Running, testing and packaging

From the repository root:

```powershell
.\.venv\Scripts\python.exe perpetual_app/main.py                 # normal start
.\.venv\Scripts\python.exe perpetual_app/main.py --port COMx     # connect to one port only
.\.venv\Scripts\python.exe perpetual_app/main.py --arm-preview   # ARM/DISARM hold animation, no board
```

`--smoke-test <folder>` (hidden) runs offscreen, saves a screenshot of each page and
`result.json`, then exits; it stays offline unless `--port` is given.

The desktop tests (`test/integration/desktop_*.py`, one area per process) are run as described in
the [test guide](../testing/README.md). `tools/profile_desktop.py --flight <CSV>` measures page
and plot timing offline.

`tools/docs_screenshots.py` regenerates the guide screenshots in `docs/images/app/` with the PC
firmware (build it first with `python tools/run_tests.py --suite desktop`), in English; the sensor window replays `tools/docs_screenshot_sensors.json`. The
simulation and download shots need a real board: `--port COMx`.

`perpetual_app/build.ps1 [-SkipInstall]` deletes any previous ZIP, builds the portable app with
PyInstaller into `.pio/desktop_dist/Perpetual/` and runs `package.py`, which adds
[PORTABLE.txt](../../perpetual_app/PORTABLE.txt) as `README.txt` plus the dependency license
notices and writes `.pio/desktop_dist/Perpetual-Windows.zip`: the app, its README and the notices,
nothing else. That ZIP is the only file to share. Dependencies are pinned in
[requirements.txt](../../perpetual_app/requirements.txt).

## Structure

| Change | Start here |
|---|---|
| Startup, palette, window geometry, smoke test, relaunch after a language change | `main.py` |
| Colours, selection, scrollbars, spacing | `assets/style.qss` |
| USB/Bluetooth search, choice, connect/close lifecycle | `connection.py`; detection/order in `ports.py` |
| App state, operations, firmware replies and polling | `controller.py` |
| Applying operation results to app state | `controller.py`: `_complete` and the `_apply_*` helpers |
| What is re-read after a command | `controller.py`: `_command_effects` and `_read` |
| Window shell, connection bar, Simulation and Console views | `window.py`; shared widgets and `restyle()` in `widgets.py` |
| Hold-to-ARM gesture, animation and isolated preview | `arm_button.py`; `main.py --arm-preview` |
| Dashboard: configuration summary, sensors, preflight, pyro/servo preparation, ARM | `dashboard_page.py`; navigation to other pages via its signals in `window.py` |
| Live sensor detail window and 60-second history/plots | `sensor_details.py`; polling in `controller.py` |
| Configuration view, rule/channel editing, draft footer | `configuration_page.py`; editors in `dialogs.py` |
| Pure configuration model and firmware draft transactions | `configuration.py` |
| Six-face IMU calibration and saved verification | `imu_calibration_page.py`; board picture from `board_preview` in `orientation.py` |
| Control surface editor and recorded conditions | `surface_dialog.py`, `surfaces.py` |
| Recorded flight curves, actuator markers and phase overlays | `flight_plot.py`; CSV loading in `flight_data.py`, view in `recorded_flights_page.py` |
| Euler display convention | `orientation.py`: ZYX in an X-up reference; stored NAV Z-up angles and BODY gyro axes stay unchanged |
| Device settings, bistage and maintenance | `settings_page.py`; board operations in `controller.py` |
| Board orientation preview and selector | `orientation.py`, embedded in `settings_page.py` |
| Bluetooth name card and the reconnection after a radio restart | `settings_page.py`; `rename_bluetooth` and `_bluetooth_restart` in `controller.py` |
| UI language and Italian catalog | `i18n.py`, `translations_it.py`; relaunch in `main.py` |

The serial protocol, request ordering and heartbeat belong to the shared
[`tools/device_client.py`](../../tools/device_client.py); flight download uses
[`tools/replay/download_flight.py`](../../tools/replay/download_flight.py), which decodes raw log
blocks with [`tools/replay/flight_log.py`](../../tools/replay/flight_log.py) (packaged with the
app). Widgets never own serial IO.

## Controller and jobs

Every board operation is a job run on a single worker thread, so requests never interleave.
A job has a kind (`operation`, `poll`, `servo_preview`, `download`, `simulation_start`) that
drives behavior; its name is only a label. Foreground operations show progress and block other
operations; background polls never overwrite the feedback of the user's last operation.
Results are applied in `_complete` and the `_apply_*` helpers; `_command_effects` and `_read`
decide what is read back after a command.

Background polling runs only while no job is active, one request at a time:

| What | When | Interval |
|---|---|---|
| `status`, `control status` | Always | 4 s |
| `sim status` | Simulation running or its page open | 1.2 s |
| `imu status` | Configuration open or a calibration running | 0.75 s |
| `sensors` | Live sensor window open | 0.25 s USB, 1 s Bluetooth |

The app never reads `surface status`: the control surfaces do not move on the pad, so the Dashboard
shows only configuration hints, and the recorded flight shows what they did. Every board reply is
prepared on the flight loop's core, so polling is kept sparse.

`preflight` is read again after wake, after a run ends and after a calibration ends, so cached
readiness never outlives a state change.

## Connection

Connect searches native RP2350 USB CDC ports first, then paired outgoing Bluetooth SPP ports
whose name looks like a Perpetual or JDY-34 module. The last verified identity of each transport
is preferred; if several equal candidates remain, the user chooses from a list that shows each
paired Bluetooth name. The app never pairs devices. `--port` replaces the automatic search.

At startup the app makes one quiet automatic attempt: its failures are not shown. Manual
attempts, errors after a successful handshake and link loss are shown: the badge turns red, with the
reason in its tooltip and at the bottom of the window. When Windows cannot open the Bluetooth port, the
app says what to do and keeps the raw system error in the Console.

The JDY-34 often misses a connection (Windows error 121 after about 5 s) and accepts a later one
([Bluetooth diagnostics](../testing/README.md#bluetooth-diagnostics)). A manual Bluetooth connection
is therefore repeated for up to a minute with 8 s pauses, and Connect becomes Cancel. Error 1231,
seen when Windows logs a rejected authentication, is repeated once; then the app says to pair the
board again. A missing reply to a read-only command is first recovered by resending the same
numbered request ([lost replies](USB.md#connecting-from-a-pc)); only when that fails too is the
link reported lost.
Commands that change the board are never resent. Nothing reconnects after a loss, and no command is replayed
under a new ID. A failed
session cleans itself up, so Connect works again without a Disconnect. The only automatic
reconnection is after a Bluetooth rename, when the module restarts on purpose.

## Behavior by page

**Dashboard.** ARM always requests a normal physical flight and is enabled only when `preflight`
reports `ready:true`; Recheck refreshes it. ARM and DISARM need a continuous 1.5-second hold
(mouse, Space or Enter); releasing, leaving the button, losing focus, navigating away or a stalled
UI cancels it, and one gesture sends one request. Pyro continuity (`pyro continuity`) is informational and never approves ARM. Servo
preparation lists only applied assignments: **Prepare selected** sends `servo arm`, **Release
servos** sends `servo release`, and a normal flight needs that explicit preparation; an unconfigured servo turns its action into a red **Go
to configuration** that opens Configuration → Channels with that servo selected. POWER SAVE ACTIVE appears during firmware sleep; there are no sleep/wake controls.

**Configuration.** Editors change a local `Plan`. Apply stages the draft in the board's RAM, validates
it and saves it, then reads it back; a validation error saves nothing and leaves the draft open on the
board (`staged`) until the next Apply or Discard. A draft owned by
another connection is read-only and never discarded silently. Rule IDs are internal and stable;
users see and reference rules by name. Condition editors offer second-stage phases only when the
board's bistage setting is on; "All in-flight phases" is mask 14 in normal mode and 110 in
bistage, and existing masks are never rewritten when an editor opens. The servo editor previews positions with
`servo preview` at most 10 Hz, one request in flight, keeping only the latest value; closing it
releases the servo. Confirm saves only that servo: the applied plan with this servo changed goes
through the usual staging and `config apply`, and the local draft keeps the other unsaved edits. It
refuses when a configuration draft is open on the board, or when the board changed since it was read.

**Test and simulation.** One run at a time. The firmware chooses the profile: the embedded Hoppino
flight in normal mode, a 25 s two-boost synthetic profile in bistage; there is no selector. The
page sends `sim begin [physical] [record]`. Physical outputs is unticked by default and fixed
while running; the actual mode always comes from the firmware reply. A virtual run first releases
any held servo preparation. If a physical run is rejected by preflight, an "Arming blocked" link
opens the Dashboard and runs Recheck.

**Recorded flights.** The board sends raw [flight log v4](STORAGE_FORMAT.md#samples-and-blocks-v4)
blocks (`flights block`, four 448-byte chunks per block); only the PC decodes them. Downloads write
a CSV and a JSON file and replace existing files only when the transfer completes. The CSV has one
row per IMU sample with `t_us` time, `imu_seq`, `pad_history` and `gap_before`, the raw sensor
codes (`raw_*`, empty for simulated BODY input) and calibrated BODY `accel*`/`gyro*` rebuilt with
the frozen calibration in the JSON, using the firmware's float32 arithmetic. Pressure and
temperature are filled only on rows with a new barometer reading; state, battery and control surface
columns carry their last value forward; missing values are empty cells. `flight_data.py` requires
`t_us`, `z_est` and `vz_est`, so v3 CSVs (`t_ms`) are not opened. Plots share the time axis,
show phases as bands and output starts from the recorded metadata as markers, and are decimated to about 1200 points for display without
changing the files. Gyro rates are converted from rad/s to °/s only for display. The orientation
plot uses `orientation.py`: stored Z-up ZYX Euler angles are re-expressed in an X-up reference,
so the rocket standing nose-up reads zero.

**Settings.** Orientation, state machine and control surface enable are saved one by one and verified by
the board. Factory reset and Format memory ask for confirmation and are blocked during runs. A
Bluetooth rename restarts the module; the app reconnects to the same port (after 6 s, then every
3 s for up to 30 s) and checks the name.

**Sensor window.** Opens on demand, keeps 60 seconds of board timestamps, pauses on disconnect
and clears on reconnect or reboot.

## Language

English is the text written in the code; Italian comes from `translations_it.py`. Wrap every
user-facing string in `t('English text')` at display time, never at import, and pass values as
placeholders. Error messages, exports and firmware reasons stay in English and are not wrapped.
The `translations` test area fails on missing, unused or mismatched entries. The language is saved
in QSettings and applied after a restart.
