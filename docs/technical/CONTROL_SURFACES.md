# Control surfaces

The firmware provides a continuous servo control interface for control surfaces: any surface a
servo moves during flight, such as airbrakes, flaps, canards or movable fins. It decides **when**
control is allowed and turns a normalized opening into servo PWM; the control law that decides
**how much** to move them is yours. The supplied law in
[`src/control/SurfaceLaw.cpp`](../../src/control/SurfaceLaw.cpp) returns zero on every channel,
so the control surfaces stay at rest until you write one. On the `hil` branch it returns a fixed
0.5 instead, to test the closed loop with Simulink
([Simulation](../testing/SIMULATION.md#closed-loop-hil-with-simulink)); that law is not for flight.

On this page, **closed** means the 0% rest position and **open** the 100% end of travel, both
calibrated per servo. For airbrakes that is literally closed and fully open; for a flap or a fin
it is neutral and full deflection. Every safety action below returns the surfaces to 0%.

## Writing a control law

Implement `updateSurfaces(const ControlInput &, LawState &)` and increment `SurfaceLawVersion`
in [`SurfaceLaw.h`](../../include/control/SurfaceLaw.h) whenever the law changes; the version is
stored with every flight.

| Input | Meaning |
|---|---|
| `state[0..2]` | Kalman altitude above launch (m), vertical velocity (m/s), vertical acceleration bias (m/s²) |
| `covariance[3][3]` | Full covariance of those three states after this cycle's prediction and corrections |
| `acceleration` | Net vertical acceleration used by the prediction (m/s²), gravity and bias removed. Derived, not a fourth state |
| `timeUs`, `dtSeconds` | Time since the run started, and the accepted integration interval |
| `phase` | Current flight phase, normal or bistage |
| `quaternion` | Attitude w, x, y, z, rotating BODY to NAV (Z up). BODY +X points from tail to nose |
| `euler` | Roll, pitch, yaw in radians, the same angles the flight CSV stores in degrees |
| `tiltRadians` | Angle between the rocket's +X axis and the vertical |
| `bodyRates` | Calibrated gyroscope, BODY axes, rad/s |
| `channelMask` | Servos reserved for the control surfaces in the app (bit 0 = SERVO 1); outputs for other channels are ignored |
| `valid` | Always true when the law is called; invalid estimates close the control surfaces without calling it |

The law returns four `opening` values (index 0 is SERVO 1), one per servo, so each surface can be commanded differently from the same inputs: airbrakes from altitude and vertical speed, fins from attitude and rates. It also returns a `valid` flag. 0 means the
calibrated closed position and 1 the calibrated open position. Values are clamped to [0, 1] and
quantized to 0.0001. A non-finite value, or `valid=false`, on any used channel closes **all**
control surfaces for that cycle. The law never sees PWM: `OutputExecutor` maps the opening between the
servo's saved closed and open positions, which may be reversed.

`LawState` is the law's memory. It is cleared at every run and whenever the gate disables control,
so each enabled period starts fresh; extend it as your controller needs. The law runs inside the
navigation loop: keep it bounded, with no blocking IO, delays, heap allocation or hardware access.
There is no covariance threshold in the wrapper; the law can use the uncertainty as it sees fit.

## When control is allowed

The configuration holds one **control surface gate**: a mask of reserved servo channels and up to eight
conditions combined with AND, using the [condition types](CONFIGURATION.md#rules) of ordinary
rules. A separate device setting, `config surfaces on|off`, enables control; it is off by default
and after a factory reset. Turning it off keeps the channels, conditions and servo positions.

The law is called on a cycle only when all of these hold:

- control surfaces enabled and at least one channel reserved;
- an airborne phase (never PAD or LANDED) and every gate condition true;
- navigation is not inhibiting starts (for example the bistage velocity window);
- finite Kalman state, acceleration and covariance (non-negative diagonal), and `0 < dt ≤ 0.1 s`.

Otherwise the control surfaces are commanded closed in that same cycle. Unlike ordinary rules the gate has
no latch and no delays: control switches on and off as the conditions change. It is evaluated after
the ordinary rules, so a `since_rule_ms` condition sees a rule triggered in the same cycle. ABORT
closes the control surfaces for the rest of the run. If no sensor frame is processed for more than 100 ms,
the control surfaces close as well; this relies on the main loop running and is not a hardware watchdog.

Reserved channels cannot be used by ordinary rules. Like ordinary servo rules, a channel can be
reserved before its closed and open positions are set: preflight, ARM and a physical run refuse it
until they are, while a virtual simulation does not need them. For every servo, saved positions
must differ (`ServoPositionsEqual` otherwise). A configuration with only control surfaces is valid.

## Outputs at the end of a run

At stop or DISARM the executor commands the closed position and keeps holding it, like a
prepared servo; `servo release` lets it go. A failed servo write closes every reserved channel as
far as possible and ends the run with `OUTPUT_ERROR`. Physical flight needs the reserved servos
prepared like any other; a physical simulation prepares them itself, and a virtual simulation runs
the same controller and logs its commands without driving PWM. The configuration is locked during
a run.

## Configuration commands

Gate edits use the normal [draft](CONFIGURATION.md#drafts): `config begin`, edits,
`config validate`, `config apply`.

| Command | Effect |
|---|---|
| `config surfaces [on\|off]` | Read or save the enable setting (disarmed, idle, no draft) |
| `surface status` | Passive live snapshot: enabled, active, physical, `channel_mask`, flags, failed conditions and commanded openings in % |
| `surface show [index]` | The gate, or one of its conditions |
| `surface channels <mask>` | Reserve servo channels (bit 0 = SERVO 1); 0 releases them and keeps the conditions |
| `surface add <condition>` | Append a condition |
| `surface replace <index> <condition>` | Replace a condition |
| `surface remove <index>` | Remove a condition |

Example: reserve SERVO 3 and allow control during COAST (or COAST 1 / COAST 2) above 20 m.

```text
config begin
servo set 3 1100 1900
surface channels 4
surface add phase 68
surface add altitude > 20
config validate
config apply
config surfaces on
```

In the app: **Settings → Control surfaces** for the enable, **Configuration → Rules → Configure
control surfaces** for the gate, **Configuration → Channels** for the closed/open positions.

## Logging

Every flight stores the full configuration, the enable setting and the law version. Each sample
adds the four commanded openings, the control flags, a bitmask of failed gate conditions and the
reserved channel mask. In the CSV export the openings are `surface_1_pct` … `surface_4_pct`
(0–100 %, empty for unreserved channels) and bit *i* of `surface_failed_conditions` marks
condition *i* as false. Byte layout: [Storage format](STORAGE_FORMAT.md).

| Flag | Meaning |
|---|---|
| 1 | Channels reserved |
| 2 | Control enabled this cycle |
| 4 | A gate condition or the phase is false |
| 8 | Invalid estimate or integration interval |
| 16 | ABORT latched |
| 32 | Invalid law output |
| 64 | Servo write failure |
| 128 | No sensor frame for more than 100 ms |
| 256 | Navigation inhibits control |

Openings are commanded values, not measured positions: the servos have no feedback. Transitions
are reconstructed from successive samples, so a very short change between two saved samples can
be missed. The app's Recorded flights page shows the opening plot and the gate conditions for
flights that had control surfaces enabled.
