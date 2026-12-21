# Bluetooth diagnostics

In normal use the JDY-34 needs no procedure: MAIN configures it at boot and the app renames it from
**Settings**. This page is for when the link misbehaves: what each symptom means, how to check
it, and how to recover the module. The module's protocol, startup and `bluetooth status` fields
are defined in [USB/Bluetooth](../technical/USB.md#bluetooth-module); the dated measurements
behind this page are in [Validation](VALIDATION.md#bluetooth-link-quality---december-2026).

In the commands below, `COMx` is the board's USB port and `COMy` the **outgoing** Bluetooth SPP
port that Windows created when the board was paired. Port numbers differ between computers. When
in doubt, match the MAC reported by `at AT+LADDR` to the paired device.

## What MAIN expects

| Setting | Value | Set by |
|---|---|---|
| UART | 230400 baud, 8N1, CRLF; MCU TX GP4 → module RXD, module TXD → GP5 (MCU RX) | MAIN, once, on a factory module |
| PWRC | GP17: low for AT commands, high for data once the module is ready | MAIN |
| Mode | `BTMODE1` (SPP or BLE, one link at a time) | MAIN refuses any other mode (`SINGLE_LINK_MODE_REQUIRED`) |
| Notifications | `ENLOG1` (`+CONNECTED`, `+DISCONNECTED`) | MAIN refuses `ENLOG0` |
| SPP packet size | `MTU1` | MAIN, at every boot with no radio link |
| Names | `Perpetual` / `Perpetual_BLE`, or `Perpetual-<suffix>` after a rename | MAIN setup, app **Settings** |
| Pairing | No password (`TYPE0`; PIN `1234` if Windows asks) | Factory default |

A factory module answers at 9600: MAIN sets it up once (names, `BTMODE1`, `ENLOG1`, 230400),
restarts it and checks it like any other. A module left at any other baud rate does not answer MAIN;
recover it with the [module diagnostic](#module-diagnostic-bluetooth_name_test).

## By symptom

### The app cannot connect

Read the Windows error in the app's **Console**.

| Error | Meaning | What to do |
|---|---|---|
| **121** (semaphore timeout), after about 5 s | The PC called the module and got no answer within the Bluetooth page timeout (5.12 s). The module never sees the attempt. | Wait and try again. The app already retries for a minute with 8 s pauses. On the bench this board accepts roughly half the attempts, whatever the settings. |
| **1231** (network path unreachable), with *authentication rejected* in the Windows log | The PC's saved pairing no longer matches the module. Changing the module's mode (and possibly other module changes) invalidates it. | Remove the board from the Windows Bluetooth devices and pair it again. Waiting does not help. |
| Write timeout | The port opened but the module did not take the data. | As for 121. |
| Access denied, port busy | Another program has the port open. | Close the Serial Monitor or the other program. |

To see what Windows logged, open **Event Viewer → Windows Logs → System**, filtered by source
`BTHUSB`:

| Event ID | Meaning |
|---|---|
| 16, 37 | Authentication failed or rejected: the pairing is no longer valid |
| 8 | Pairing completed |
| 10 | Pairing removed |
| 3 | The PC's Bluetooth adapter did not answer Windows: an adapter or driver problem |

With the board on USB, `bluetooth status` tells the two sides apart: `ready:true` and
`connected:false` during the attempts means the module is running but never noticed the PC.
`radio_connects` counts only the connections the module reported.

### Connected, but replies are lost or the link drops

The app resends a read-only command whose reply is lost and logs it in the Console. With MAIN
on USB, read `bluetooth status`:

| Field | Points to |
|---|---|
| `repeated_requests` rising | The board answered, but the reply never reached the PC: the radio link |
| `damaged_lines` rising | Bytes lost on the way to the board |
| `uart_rx_overflows` rising | The MCU's UART buffer: a firmware problem, not the radio |
| `mtu` not `1` | The module is not at `MTU1`: restart the board with no radio link |

`MTU1` and up-to-date PC Bluetooth drivers fixed this on every PC tested in December 2026. MTU0
is faster but lost replies on several PC adapters.

### The module does not answer MAIN

`bluetooth status` over USB reports `ready:false`, with `error` and `stage` showing where startup
stopped. `NO_RESPONSE` at `Handshake` usually means the module is at another baud rate. Recover it
with the [module diagnostic](#module-diagnostic-bluetooth_name_test): `run_bluetooth_name_test.py --scan`
finds the rate, `module baud 230400` sets it, then flash MAIN again.

## Checks with MAIN

With MAIN uploaded, the board paired, and both ports closed in other programs:

```powershell
python tools/run_bluetooth_test.py --main --port COMx --radio-port COMy
python tools/replay/run_simulation_usb.py --port COMy
```

The first checks the protocol and IDs over both links, a RAM-only draft, rejection of a change
from the other link, and disconnect and reconnect of each link; it never saves settings. The
second runs the onboard simulation over Bluetooth. Both are manual hardware checks, separate from
`run_tests.py`.

## Diagnostic firmware

Two diagnostic builds talk to the module directly. Neither initializes sensors, storage or the
flight runtime; pyro, enable and servo pins stay low. To use one, change `build_flags = -D MAIN`
in `platformio.ini` to the diagnostic flag, upload, and set it back to `MAIN` and upload when
finished.

### Module diagnostic (`BLUETOOTH_NAME_TEST`)

For reading and changing the module's settings. It starts at 9600 baud; send `baud 230400` first
for a module configured by MAIN. The module often ignores the first request after a quiet
period, so send `at AT` before a command that changes something. Commands, from a serial terminal at 115200:

| Command | Effect |
|---|---|
| `status`, `help` | Pins, UART state and the command list |
| `probe` | `AT`, version and both names |
| `at <query>` | Read-only queries: `AT`, `AT+VERSION`, `AT+NAME`, `AT+NAMB`, `AT+BAUD`, `AT+MTU`, `AT+STAT`, `AT+LADDR`, `AT+BTMODE`, `AT+ENLOG`, `AT+TYPE`, `AT+PIN`, `AT+PARITY` |
| `baud <rate>` | MCU side only |
| `gate low\|high`, `eol crlf\|cr\|lf\|none` | PWRC level and line ending for queries |
| `name set "<name>"` | Writes and reads back both names |
| `module baud 9600\|230400\|600000` | Changes the module's baud rate, with no radio link |
| `module mtu 0\|1` | SPP packet size, read back |
| `module btmode 1\|3` | `1` SPP or BLE (required by MAIN), `3` SPP only. Restarts the module; the PC must pair again |
| `module reboot` | `AT+RESET`; drops radio links |
| `module default` | `AT+DEFAULT` with no radio link: factory settings (9600, names `JDY-34`, MTU0), restart, read-back |

Every byte sent and received is shown. Setters are sent once and never retried. After
`module default` or `module btmode`, flash MAIN, which sets the module up again, then pair the PC
again and rename the board from **Settings** if needed.

The same checks from a script, with a transcript saved under `.pio`:

```powershell
python tools/run_bluetooth_name_test.py --port COMx            # read-only probe
python tools/run_bluetooth_name_test.py --port COMx --scan     # search rates, control levels, line endings
python tools/run_bluetooth_name_test.py --port COMx --name "Perpetual"
python tools/run_bluetooth_name_test.py --port COMx --reboot   # AT+RESET, then read the names again
```

### Radio echo (`BLUETOOTH_TEST`)

Probes the module at the usual rates with read-only queries, then echoes over the radio: from a
phone Bluetooth terminal, `ping` answers `PONG` and `echo hello` answers `ECHO hello`; `send hello`
from USB arrives on the phone.

```powershell
python tools/run_bluetooth_test.py --port COMx --radio-port COMy
```

## Measuring how often the module accepts a connection

The December 2026 investigation used this method; there is no script in the repository yet.

1. Flash `BLUETOOTH_NAME_TEST` so that no firmware logic is involved, and keep USB open.
2. Repeat 10 times, about 3 s apart: open `COMy`, write a short marker such as `probe3`, close it.
3. After each attempt, send `at AT` over USB. The module's output appears as `STALE_ASCII`: a
   `+CONNECTED>>0x<PC MAC>,<channel>` line, the marker and `+DISCONNECTED=<channel>` show an
   accepted connection.

Keep other devices' Bluetooth off during the test: the module accepts one link at a time. The
channel number simply increases with each connection and starts again from 1 when the module
restarts. Change one setting at a time and pair the PC again after any change to the module's
mode.

## What has been ruled out

From the December 2026 bench work on one board ([details](VALIDATION.md#bluetooth-link-quality---december-2026)):
the missed connections (error 121) were not caused by MAIN's firmware, the MTU, the module's saved
settings, BLE sharing the radio (mode 3), restarting the module, or the antenna layout. Still
open: signal strength, the module hardware or its supply under load, and the PC's adapter. The next
tests are the acceptance count at 10 cm and at 2 m, and from a second PC.
