# Documentation map

Start with the [project README](../README.md) to build, flash and launch. To learn the desktop app,
follow the [app guide](APP_GUIDE.md). The rest of this folder is reference material:

- `technical/` explains the current implementation, including the normal and bistage machines.
- `testing/` contains repeatable procedures and dated evidence.
- [Hardware](HARDWARE.md) covers the pin map, board circuits, sensors, outputs, battery sense and
  datasheets. The
  schematics and PCB are in the [perpetual_pcb](https://github.com/rotellini9809/perpetual_pcb)
  repository.

An implemented feature is not automatically qualified for flight.

## Technical references and ownership

Each detailed rule has one owner below; other pages link to it. The source code is the final
reference.

| Document | Owns |
|---|---|
| [Architecture](technical/ARCHITECTURE.md) | Source map, processing path, runs and arming, cores and flash, main loop |
| [State machines](technical/STATE_MACHINES.md) | Normal and bistage flight machines, ABORT, machine selection and the arming machine |
| [Navigation](technical/NAVIGATION.md) | Frames and units, input freshness, estimator parameters, IMU calibration (`imu` commands), gyro collection at arming and mounting |
| [Configuration](technical/CONFIGURATION.md) | Rule model and timing, drafts, editing commands, device settings and factory reset |
| [Control surfaces](technical/CONTROL_SURFACES.md) | Control law interface, the continuous gate, closure policy, control surface commands and logged fields |
| [Storage behavior](technical/STORAGE.md) | Allocation, queue handoff, close, recovery, corruption and deletion/format contracts |
| [Storage formats](technical/STORAGE_FORMAT.md) | Memory map, versioned fields, CRC/commit and frozen flight calibration metadata |
| [USB/Bluetooth](technical/USB.md) | Transports, framing and retries, ownership, PC client, command index, board state, power, arming/output commands and the Bluetooth module |
| [Desktop](technical/DESKTOP.md) | App internals: views, local drafts, acknowledged UI state, source ownership and packaging |

## Run and verify

| Read | Purpose |
|---|---|
| [Test guide](testing/README.md) | Host suites, fixtures, build flags and manual diagnostics |
| [Bluetooth diagnostics](testing/README.md#bluetooth-diagnostics) | Connection errors, lost replies, module diagnostic firmware and recovery |
| [Simulation/replay](testing/SIMULATION.md) | Estimate replay, sensor HIL and embedded Hoppino simulation |
| [Recording/download](testing/RECORDING.md) | Memory initialization/format, retained flight export and timing commands |
| [Validation](testing/VALIDATION.md) | Dated measurements, artifacts, fault-model evidence and physical limits |

What is still open, from bistage qualification to the control surface law, the watchdog and
flight acceptance, is listed in
[Validation → Remaining work and limits](testing/VALIDATION.md#remaining-work-and-limits).
