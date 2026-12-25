# Perpetual app: rules for contributors and coding agents

Design decisions for the Qt desktop app in this folder. How the app behaves, and which file owns
what, is in [Desktop](../docs/technical/DESKTOP.md); behavior the firmware owns is in the
[technical docs](../docs/README.md). This page keeps only the rules for changing it.

## Contents

- [Working on the app](#working-on-the-app)
- [General principles](#general-principles)
- [Connection](#connection)
- [Dashboard](#dashboard)
- [Configuration](#configuration)
- [Test and simulation](#test-and-simulation)
- [Recorded flights](#recorded-flights)
- [Settings](#settings)
- [Language](#language)

## Working on the app

- **Launch from source** during development: `.venv/Scripts/python.exe perpetual_app/main.py` from
  the repository root. Build the portable ZIP only for a release (the delivery procedure in
  `CLAUDE.md`) or when asked.
- **Scope.** Read and search the relevant component first; widen the scope only for real
  dependencies. Keep the existing compact Python style unless an expression clearly benefits from
  expansion. Extract further pages only when that makes their ownership clearer.
- **Tests.** The commands are in the [test guide](../docs/testing/README.md). Iterate with
  `--area NAME`; run `python tools/run_tests.py --changed` once at the end and do not repeat
  unchanged suites after it. For style-only changes use a source preview; do not rebuild firmware
  or portable artifacts.
- **Writing tests.** Add them to the matching area module (`test/integration/desktop_*.py`,
  registered in `desktop_test.py`). Each area must pass alone: create state with `session()` from
  `desktop_support.py`. Areas run in parallel, so write only to temporary folders and never to the
  real QSettings.
- **Performance.** Profile with `tools/profile_desktop.py --flight <CSV>`. FlightPlot geometry
  caches must invalidate on new data, curve changes and resize, while preserving gaps, hover and
  angular wraps.
- **Documentation.** Keep it proportional: update the
  [file map](../docs/technical/DESKTOP.md#structure) for structural changes and the canonical
  component docs for behavior, without duplicating descriptions or adding per-edit reports.
- **Branding.** The official artwork is in `assets/`. Preserve the folded P / infinity symbol as the
  defining brand mark: the full circular logo with the name for branding, the symbol alone for the
  app icon. Keep the original images intact.

## General principles

The board decides, nothing saves implicitly, no fake data, and behavior never depends on displayed
text: see [Desktop principles](../docs/technical/DESKTOP.md#principles). In addition:

- **Close confirmation** is generic: no list of changed groups, navigation dots, save-all action or
  automatic save. SIGINT/Ctrl+C skips it and follows the normal asynchronous cleanup.
- **Window.** The main window reopens as it was last closed (size, position, screen, maximized),
  and maximized on the first start. `main.py` restores and saves it, so tests and smoke runs never
  touch the saved geometry.
- **One configuration codec (v3)** across firmware, app and exporters. Format changes use an
  explicit fresh start, not legacy decoding or hidden compatibility settings.
- **Power saving.** Do not add sleep/wake buttons. Background polling stays passive; operational
  commands wake the board through the firmware. Clear cached preflight and continuity on power
  transitions.

## Connection

- Show transport and port as read-only text. While searching or closing, keep Connect disabled and
  show progress. Manual port selection is non-editable and hidden by default.
- Startup failures stay silent in the UI and console. No periodic retry and no reconnect on loss;
  manual Connect stays available.
- The connection bar has one main row: link and port on the left, a large centered uppercase
  DISARMED (green) / ARMED (red), connection controls on the right. No second row of
  mode/output/reply-age badges. Unknown or disconnected arming state stays neutral; connection
  progress uses the existing feedback area.

## Dashboard

**Layout.** Two aligned rows. Above, the rule summary and the sensors share the same height. Below,
preflight fills the height beside one shared actuator card, which holds the Pyro check and Servo
preparation subsections separated by a subtle divider, each with its commands.

**Summary.** The board-reported Bluetooth name is the large title, also over USB, with an em dash
when disconnected or unavailable. Bistage/Control surfaces badges sit on the right, in ochre, only
for the corresponding acknowledged, ready and enabled setting; hide disabled or unknown badges.
Below, in normal text, only the applied-rule count: no rule names, no Configuration title, no
large validity indicator. Configuration failures belong in the preflight list, with the firmware
reason and a link to Configuration or Settings. The name and rule count stay grouped above the
ARM/DISARM toggle.

**ARM / DISARM.** One prominent centered toggle with the same large dimensions in both states: ARM
green (solid when enabled, faded when disabled), DISARM red, with an animated fill during the hold.
Consume the release across the ARM→DISARM state change. `main.py --arm-preview` opens a standalone
demo that toggles after each completed hold, without a controller or hardware.

**Preflight.** Shows `controller.REASONS` and `dashboard_page.CONFIG_ERRORS` through `t()`: it is
status, not an error message. Simulation rejection reasons must never replace the physical
preflight.

**Sensors.** The Dashboard shows availability only. Measurements appear only in the separate live
window: acceleration XYZ, angular rate XYZ and pressure plots, with the temperature as a number at
the top right.

**Power save.** The POWER SAVE ACTIVE badge sits at the right of the Dashboard title row. During
sleep, keep the last awake sensor availability labels; this display cache never changes sensor
data or preflight checks, and is cleared for a new connection.

**Pyro and servos.** Servo rows show channel names and preparation state, never opening
percentages or bars, also during runs. **Release servos** sits beside **Prepare selected**. An
idle Disarm does not release preparation, and held preparation does not block other idle
operations.

## Configuration

**Rules.** Show rule names, never the internal IDs. Selecting a rule highlights the whole group
(heading, conditions and outputs) subtly; clicking any child selects its parent rule; keyboard
navigation moves between rules. Keep row separators and expansion arrows visible, and keep the
selected rule across local edits. The pyro pulse length is firmware policy, not a GUI setting.

**Servos.** A servo configuration holds only the configured flag and the initial/final PWM. The
position editor shows a centered PWM label with a prominent number, adjusted by sliders and ±1/±10
steps. Each endpoint has **Apply** and **Live**; only one Live can be active, highlighted green, and
the other movement buttons are disabled meanwhile.

**Layout.** The Configuration page itself never scrolls: the rules tree and channels table scroll
inside their cards, and the IMU calibration tab has its own scroll area. The draft bar (Apply/
Discard) appears only on the Rules and Channels tabs, never on IMU calibration.

**Control surfaces.** The continuous AND gate belongs to Configuration → Rules. Its servos are
listed as output rows under the conditions, like the outputs of ordinary rules. Servos reserved for
control surfaces cannot belong to ordinary rules. Endpoint captions are Rest 0% / Full travel 100%.

## Test and simulation

- **Record to memory**, then **Physical outputs** (unchecked by default, fixed while starting or
  running). A physical simulation prepares the assigned servos itself; both modes share
  OutputExecutor.
- Show **Arming blocked / Go to checks** only after the firmware's preflight rejects a physical
  simulation start. Keep it hidden otherwise, and keep simulation rejection separate from
  real-flight readiness.

## Recorded flights

- Plots include `battery_v` in volts, labelled Battery voltage in both modes. Simulation recordings
  show only an illustrative 2S trace (8.4 to 8.2 V), display-only, never written to exports.
- The details show Flight type from the saved `sensor_mode`, or Not available when missing.
- The control surface card sits directly below vertical velocity/acceleration and appears only
  when that flight's saved enable flag is true. It shows the commanded opening and the saved AND
  conditions, from the recorded metadata rather than current device settings. Opening percentages
  appear only here.

## Settings

- Saved/unsaved status is communicated only by the Save/Saved button. Keep the label beside it
  hidden except for errors. Exception: the orientation card always states the axis saved on the
  board, or that the selection is an unsaved preview.
- While Settings is open, the bottom feedback area shows only errors. Other pages keep normal
  feedback.
- Cards share the `settingsTitle` style and heading alignment; no category headings such as
  Configuration/Storage. The orientation heading sits at the card's top left above its image, with
  ROCKET NOSE and its arrow above the image. The short transition note below the flight diagram is
  shared by normal and bistage; ABORT details stay in the bistage box.
- **Control surface enable** is off after reset, with a warning that a compiled control law is
  required (the default law commands zero).
- **Bluetooth name**: "Perpetual" by default, or "Perpetual-" plus up to 4 letters, digits or `-`;
  BLE adds "_BLE". Over Bluetooth the expected link drop is shown as a restart, not an error.

## Language

- Wrap every user-facing text in `t('English text')` at display time, never at import. Pass values
  as placeholders (`t('{count} rules applied', count=n)`) and add the Italian entry to
  `translations_it.py`.
- Texts kept in tables (e.g. `STATES`, `controller.REASONS`) stay English and are translated with
  `t(value)` when shown; list new tables in `desktop_i18n.table_keys()`.
- Error messages always stay English and are never wrapped in `t()`: exceptions, `state.error`
  (including firmware reasons inside refusals) and IMU procedure errors.
- Numbers use a decimal point in every language (`use_decimal_point()`). Exported CSV/JSON stay
  English.
- The language is confirmed with **Apply**, enabled only when the choice differs from the saved
  one; the window offers to restart, then `main.py` relaunches after the normal close.
- Behavior test areas run in Italian (`start_app('it')`), so their assertions also check the
  catalog; `desktop/translations` checks the English default.
