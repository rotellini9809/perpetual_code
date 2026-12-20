"""Closed-loop HIL bridge: Simulink (UDP) <-> board sensor HIL over USB.

Replaces MA_CS_NEWSIM's scripts/HIL/hilbridge.py without changing the Simulink model:
the same UDP ports, sensor packets and handshake, but the board side speaks the
firmware's own `hil begin` / `hil sample` commands. Run it, then start
HIL_Deterministic_Simulation.m.

Simulink -> bridge (UDP, default port 5000), one datagram per sensor reading,
little-endian, value = raw * resolution + offset:
  id 1  acc0LG  3 x int16   m/s^2     used as the board accelerometer
  id 3  gyro0   3 x int16   rad/s     used as the board gyroscope
  id 8  baro    1 x int32   Pa        offset at the middle of the range
  other ids (acc0HG, mag, GNSS...) are counted and ignored.
A 1-byte datagram is the handshake: the bridge resets and, only if the board is ready
for HIL (plan applied, no draft, no other run), answers 14 copies of it.

Bridge -> Simulink (UDP, default port 5001), 14 bytes at --reply-rate (100 Hz, the rate
of the HILcommunicator UDP Receive block, so its queue never grows):
  uint8 phase (firmware FlightPhase), uint8 pyro flags (bit 1 main, bit 0 drogue),
  float32 z_est [m], float32 vz_est [m/s], float32 control surface opening 0..1.

Each accelerometer + gyroscope pair becomes one `hil sample`, with time counted
from the sample index (nominal --rate), not from the PC clock. The barometer goes
with the next pair; pairs without a new barometer reading send `nan`, which the
firmware treats as "no new pressure". The first --settle seconds are held back to
compute the reference pressure altitude, then sent before the live samples.
Outputs stay VIRTUAL on the board: Simulink simulates the pyros and surfaces.
"""
import argparse
import collections
import csv
import importlib.util
import json
import math
from pathlib import Path
import socket
import struct
import sys
import time
import uuid

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import device_client as transport

ACC_ID, GYRO_ID, BARO_ID = 1, 3, 8
GRAVITY = 9.81  # The value MA_CS_NEWSIM uses for the sensor ranges.
REPLY_BYTES = 14
COMMAND_LIMIT = 128
UNASSIGNED_SURFACE = 65535


def sensor_scales():
    """Resolutions of HFunctions.setupCerereSensors('Cerere', ...): range / 2^bits."""
    return dict(
        accel=2 * 16 * GRAVITY / 2**16,           # acc0LG +-16 g, 16 bit
        gyro=2 * math.radians(1000) / 2**16,      # gyro0 +-1000 dps, 16 bit
        pressure=(126000 - 26000) / 2**24,        # baro 26000..126000 Pa, 24 bit
        pressure_offset=(126000 - 26000) / 2 + 26000,
    )


def decode(datagram, scales):
    """Return (id, values) for a used sensor packet, (id, None) for an ignored one."""
    if not datagram:
        raise ValueError('Empty datagram')
    sensor, payload = datagram[0], datagram[1:]
    if sensor in (ACC_ID, GYRO_ID):
        if len(payload) != 6:
            raise ValueError(f'Sensor {sensor}: expected 6 bytes, got {len(payload)}')
        scale = scales['accel' if sensor == ACC_ID else 'gyro']
        return sensor, tuple(raw * scale for raw in struct.unpack('<3h', payload))
    if sensor == BARO_ID:
        if len(payload) != 4:
            raise ValueError(f'Barometer: expected 4 bytes, got {len(payload)}')
        (raw,) = struct.unpack('<i', payload)
        return sensor, (raw * scales['pressure'] + scales['pressure_offset'],)
    return sensor, None


def pressure_altitude(pressure_pa):
    """Same standard-atmosphere formula as replay_navigation.load_sensor_samples."""
    return 44330 * (1 - (pressure_pa / 101325) ** 0.1903)


class SampleAssembler:
    """Pairs accelerometer and gyroscope readings into timed board samples."""
    def __init__(self, rate_hz):
        if not 0 < rate_hz <= 1000:
            raise ValueError('Rate must be in (0, 1000] Hz: sample time is whole milliseconds')
        self.rate_hz = rate_hz
        self.index = 0
        self.accel = self.gyro = self.pressure = None
        self.replaced = self.ignored = 0

    def time_ms(self, index):
        return round(index * 1000 / self.rate_hz)

    def feed(self, sensor, values):
        """Return (t_ms, accel, gyro, pressure) once a pair is complete, else None."""
        if values is None:
            self.ignored += 1
            return None
        if sensor == BARO_ID:
            self.pressure = values[0]
            return None
        slot = 'accel' if sensor == ACC_ID else 'gyro'
        if getattr(self, slot) is not None:
            self.replaced += 1  # The other sensor of the pair never came: keep the newer reading.
        setattr(self, slot, values)
        if self.accel is None or self.gyro is None:
            return None
        sample = (self.time_ms(self.index), self.accel, self.gyro,
                  math.nan if self.pressure is None else self.pressure)
        self.index += 1
        self.accel = self.gyro = self.pressure = None
        return sample


def number(value, decimals):
    if math.isnan(value):
        return 'nan'
    text = f'{value:.{decimals}f}'.rstrip('0').rstrip('.')
    return '0' if text in ('-0', '') else text


def sample_command(t_ms, accel, gyro, pressure):
    """Decimals below each Simulink resolution: the ADC step survives, the line stays short."""
    command = (f'hil sample {t_ms} ' + ' '.join(number(v, 4) for v in accel) + ' '
               + ' '.join(number(v, 6) for v in gyro) + ' ' + number(pressure, 3))
    if len(('@4294967295 ' + command).encode('ascii')) > COMMAND_LIMIT:
        raise ValueError(f'Sample exceeds the {COMMAND_LIMIT}-byte command limit: {command}')
    return command


class OutputState:
    """Pyro flags latch on the first start of their channel; the surface follows each reply."""
    def __init__(self, drogue_pyro, main_pyro, surface_channel):
        self.drogue_pyro, self.main_pyro, self.surface_channel = drogue_pyro, main_pyro, surface_channel
        self.flags = 0

    def update(self, response):
        for _rule, kind, channel, _time in response.get('starts', []):
            if kind == 'pyro' and channel == self.drogue_pyro:
                self.flags |= 1
            if kind == 'pyro' and channel == self.main_pyro:
                self.flags |= 2
        return self.flags

    def surface(self, response):
        opening = response.get('surfaces', [UNASSIGNED_SURFACE] * 4)[self.surface_channel - 1]
        return 0.0 if opening == UNASSIGNED_SURFACE else opening / 10000


def finite_or_nan(value):
    return math.nan if value is None else float(value)


def reply_interval(rate_hz, reply_rate_hz):
    """Board samples per reply to Simulink; the rates must divide exactly."""
    every = rate_hz / reply_rate_hz if reply_rate_hz > 0 else 0
    if every < 1 or abs(every - round(every)) > 1e-9:
        raise ValueError('--reply-rate must divide --rate exactly, for example 200 and 100 Hz')
    return round(every)


DROGUE_RULE, MAIN_RULE = 10, 20
SURFACE_PHASES = 2 | 4  # BOOST + COAST phase mask (thrust and coast); see CONFIGURATION.md.


def plan_commands(args, existing_rules, surface_conditions):
    """Commands that replace the draft with the HIL plan: drogue at apogee, main below an
    altitude in descent, control surface on one servo during BOOST and COAST."""
    channel = args.surface_channel
    return [
        *(f'rule remove {rule}' for rule in existing_rules),
        'surface channels 0',  # Frees the servos of the old plan.
        # From the last condition down, so the indices still to remove do not shift.
        *(f'surface remove {index}' for index in reversed(range(surface_conditions))),
        f'rule add {DROGUE_RULE} "HIL DROGUE"', f'condition add {DROGUE_RULE} apogee',
        f'output assign {DROGUE_RULE} pyro {args.drogue_pyro}',
        f'rule add {MAIN_RULE} "HIL MAIN"', f'condition add {MAIN_RULE} phase descent',
        f'condition add {MAIN_RULE} altitude < {args.main_altitude:g}',
        f'output assign {MAIN_RULE} pyro {args.main_pyro}',
        f'servo set {channel} 1000 2000',  # Control surfaces need end points, even with VIRTUAL outputs.
        f'surface channels {1 << (channel - 1)}', f'surface add phase {SURFACE_PHASES}',
    ]


def load_plan(client, args):
    """Overwrite the board's applied plan with the HIL plan and enable control surfaces.
    The previous plan is not kept: this is for a bench board."""
    client.request('config begin')
    try:
        rules = client.request('config draft').get('rule_ids', [])
        conditions = client.request('surface show').get('conditions', 0)
        for command in plan_commands(args, rules, conditions):
            client.request(command)
        client.request('config validate')
        client.request('config apply', timeout=30)
    except BaseException:
        try:
            client.request('config discard')
        except Exception:
            pass
        raise
    if not client.request('config surfaces').get('enabled'):
        client.request('config surfaces on', timeout=30)
    # Single-stage rocket: the bistage machine would ABORT in COAST above 40 degrees of tilt.
    client.request('config machine normal', timeout=30)
    print(f'HIL plan applied: normal state machine, drogue pyro {args.drogue_pyro} at apogee, main pyro {args.main_pyro} '
          f'below {args.main_altitude:g} m in descent, control surface servo {args.surface_channel} in BOOST and COAST.', flush=True)


def board_not_ready(client):
    """Why the board cannot start a HIL run now, or None when it can."""
    try:
        view = client.request('config show')
        if not view.get('available'):
            return 'no applied plan'
        if view.get('draft_active'):
            return 'a configuration draft is open'
        if client.request('hil status').get('active'):
            return 'a HIL run is still active'
    except transport.CommandError as error:
        return f'board refused: {error}'
    return None


def encode_reply(response, outputs):
    flags = outputs.update(response)
    return struct.pack('<BBfff', response['phase'], flags, finite_or_nan(response.get('z_est')),
                       finite_or_nan(response.get('vz_est')), outputs.surface(response))


class SampleStream:
    """`hil sample` requests with up to `window` in flight on the client's own link and IDs.

    One request at a time costs a full USB round trip per sample (about 6.4 ms on Windows, so
    about 156 samples/s), while the board itself needs about 4.2 ms: with the next request
    already waiting in the board's USB input buffer, 200 Hz fits. The board still handles one
    line at a time, so replies come back in order. Samples change the board, so they are never
    resent. The client's request() must not be used while requests are in flight: drain first.
    """
    def __init__(self, client, window):
        if window < 1:
            raise ValueError('At least one request in flight')
        self.client, self.window = client, window
        self.pending = collections.deque()  # (request ID, command, t_ms, send time)
        self.buffer = bytearray()

    def send(self, command, t_ms):
        client = self.client
        if client.request_id == 0xFFFFFFFF:
            raise transport.ConnectionLost('Request IDs exhausted; reconnect')
        wire = f'@{client.request_id + 1} {command}\n'.encode('ascii')
        if len(wire) - 1 > COMMAND_LIMIT:
            raise ValueError('Request exceeds board line limit')
        client.request_id += 1
        if client.link.write(wire) != len(wire):
            raise transport.ConnectionLost('Incomplete sample write')
        self.pending.append((client.request_id, command, t_ms, time.perf_counter()))

    def full(self):
        return len(self.pending) >= self.window

    def ready(self):
        """A reply is complete without waiting for more bytes."""
        if not self.pending:
            return False
        waiting = getattr(self.client.link, 'in_waiting', 0)
        if waiting:
            self.buffer += self.client.link.read(waiting)
        return b'\n' in self.buffer

    def receive(self, timeout=5):
        """(response, t_ms, round trip in us) for the oldest request in flight."""
        request_id, command, t_ms, sent = self.pending.popleft()
        deadline = time.monotonic() + timeout
        while b'\n' not in self.buffer:
            if time.monotonic() > deadline:
                raise transport.ReplyTimeout(f'No reply to sample @{request_id}; outcome unknown', command, False)
            link = self.client.link
            self.buffer += link.read(max(1, getattr(link, 'in_waiting', 0)))
        line, _, rest = bytes(self.buffer).partition(b'\n')
        self.buffer = bytearray(rest)
        round_trip = round((time.perf_counter() - sent) * 1e6)
        try:
            response = json.loads(line.decode('utf-8'))
        except (ValueError, UnicodeError) as error:
            raise transport.ProtocolError('Malformed JSON reply to a sample') from error
        if not isinstance(response, dict) or response.get('id') != request_id:
            raise transport.ProtocolError(f'Expected the reply to @{request_id}, got {line[:80]!r}')
        if not response.get('ok'):
            raise transport.CommandError(command, response)
        return response, t_ms, round_trip


class Run:
    """One Simulink run: reference settling, `hil begin`, live samples, `hil stop`."""
    FIELDS = ['t_ms', 'phase', 'imu_valid', 'baro_updated', 'z_est', 'vz_est', 'ba_est', 'surface',
              'pyro_flags', 'surface_flags', 'triggered', 'starts', 'round_trip_us']

    def __init__(self, client, args, send_reply, output, stream=None):
        self.client, self.args, self.send_reply = client, args, send_reply
        self.stream = stream or SampleStream(client, args.in_flight)
        self.assembler = SampleAssembler(args.rate)
        self.reply_every = reply_interval(args.rate, args.reply_rate)
        self.outputs = OutputState(args.drogue_pyro, args.main_pyro, args.surface_channel)
        self.held, self.started, self.output = [], False, output
        self.file = self.writer = None
        self.samples = self.starts = 0
        self.previous_phase = None
        self.max_round_trip_us = 0
        self.wall_start = None

    def feed(self, sensor, values):
        sample = self.assembler.feed(sensor, values)
        if sample is None:
            return
        if self.started:
            self.process(sample)
            return
        self.held.append(sample)
        settle_ms = self.args.settle * 1000
        if sample[0] >= settle_ms:
            pressures = [s[3] for s in self.held if not math.isnan(s[3])]
            if pressures:
                self.begin(sum(pressure_altitude(p) for p in pressures) / len(pressures))
            elif sample[0] >= 10 * settle_ms + 10000:
                raise RuntimeError('No barometer packets (id 8) from Simulink: cannot set the reference altitude')

    def begin(self, reference):
        view = self.client.request('config show')
        if not view.get('available') or view.get('draft_active'):
            raise RuntimeError('Apply a valid plan and close any draft before HIL')
        command = f'hil begin {reference:.9g} {self.args.rate:.9g} logged_body'
        if self.args.record:
            print(f'Preparing {self.args.record_bytes} sample bytes on flash; this can take a while.', flush=True)
            begin = self.client.request(command + f' record {self.args.record_bytes}', timeout=600)
        else:
            begin = self.client.request(command)
        if begin.get('output_mode') != 'VIRTUAL' or begin.get('frame') != 'logged_body':
            raise RuntimeError('Unexpected HIL mode')
        self.started = True
        self.file = self.output.open('x', newline='', encoding='utf-8')
        self.writer = csv.DictWriter(self.file, fieldnames=self.FIELDS)
        self.writer.writeheader()
        print(f'HIL started: reference pressure altitude {reference:.2f} m; sending {len(self.held)} held samples.', flush=True)
        held, self.held = self.held, []
        self.wall_start = time.perf_counter() - held[-1][0] / 1000
        for sample in held:
            self.process(sample)

    def process(self, sample):
        """Send one sample; handle the replies that are due, without waiting for this one."""
        self.stream.send(sample_command(*sample), sample[0])
        while self.stream.full() or self.stream.ready():
            self.handle(*self.stream.receive())

    def drain(self):
        """Handle every reply still in flight: before other commands, or when Simulink pauses."""
        while self.stream.pending:
            self.handle(*self.stream.receive())

    def handle(self, response, t_ms, round_trip):
        self.max_round_trip_us = max(self.max_round_trip_us, round_trip)
        if response.get('t_ms') != t_ms or response.get('output_mode') != 'VIRTUAL':
            raise RuntimeError('Unexpected sample time or output mode in the board reply')
        if self.samples % self.reply_every == 0:
            self.send_reply(encode_reply(response, self.outputs))
        else:
            self.outputs.update(response)  # A pyro start between replies still latches.
        self.samples += 1
        if response['phase'] != self.previous_phase:
            print(f'{t_ms} ms: phase {response["phase"]}', flush=True)
            self.previous_phase = response['phase']
        for rule in response['triggered']:
            print(f'{t_ms} ms: rule {rule} triggered', flush=True)
        for _rule, kind, channel, _time in response['starts']:
            self.starts += 1
            print(f'{t_ms} ms: VIRTUAL {kind} {channel}', flush=True)
        self.writer.writerow(dict(
            t_ms=t_ms, phase=response['phase'], imu_valid=response['imu_valid'], baro_updated=response['baro_updated'],
            z_est=response.get('z_est'), vz_est=response.get('vz_est'), ba_est=response.get('ba_est'), surface=self.outputs.surface(response),
            pyro_flags=self.outputs.flags, surface_flags=response.get('surface_flags'),
            triggered=json.dumps(response['triggered']), starts=json.dumps(response['starts']), round_trip_us=round_trip))

    def lag_ms(self):
        """How far the last answered sample is behind the PC clock: Simulink and board delays together."""
        if not self.started or not self.samples:
            return 0
        return (time.perf_counter() - self.wall_start) * 1000 - self.assembler.time_ms(self.assembler.index - 1)

    def stop(self, completed):
        if not self.started:
            return
        self.started = False
        try:
            try:
                self.drain()
            finally:
                self.stream.pending.clear()  # A failed drain still lets the stop go out.
            command = 'hil stop completed' if completed else 'hil stop'
            final = self.client.request(command, timeout=60)
            print(f'HIL stopped: {self.samples} samples, {self.starts} virtual starts, '
                  f'{final.get("cancelled_pending", 0)} pending starts cancelled; '
                  f'max board compute {final.get("max_compute_us")} us, max USB round trip {self.max_round_trip_us} us.', flush=True)
            if self.args.record:
                print(f'Recording sequence {final.get("recording_sequence")}: the board finishes closing it in the background.', flush=True)
        finally:
            if self.file:
                self.file.close()
            print(f'Bridge CSV: {self.output}', flush=True)


def new_output(args):
    output = args.output if args.output else ROOT / '.pio' / f'simulink_hil_{uuid.uuid4().hex}.csv'
    if output.exists():
        raise FileExistsError(output)
    output.parent.mkdir(parents=True, exist_ok=True)
    return output


def serve(client, args):
    scales = sensor_scales()
    receiver = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    receiver.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 1 << 20)
    receiver.bind((args.host, args.udp_in))
    receiver.settimeout(0.1)
    sender = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    destination = (args.host, args.udp_out)
    send_errors = 0

    def send_reply(payload):
        nonlocal send_errors
        try:
            sender.sendto(payload, destination)
        except OSError:  # Windows can report a closed receiver port; Simulink may not be listening yet.
            send_errors += 1

    run = None
    refusal = None  # Last handshake refusal reason, printed once per change.
    last_packet = report_at = time.monotonic()
    received = ignored = 0
    print(f'Waiting for Simulink on UDP {args.host}:{args.udp_in}; replies to port {args.udp_out}.', flush=True)
    try:
        while True:
            try:
                datagram, _ = receiver.recvfrom(2048)
            except socket.timeout:
                datagram = None
                if run and run.started:
                    run.drain()  # Simulink paused: deliver the replies still in flight now.
            now = time.monotonic()
            if datagram is not None and len(datagram) == 1:
                if run:
                    run.stop(completed=False)
                    run = None
                reason = board_not_ready(client)
                if reason is None:
                    send_reply(datagram * REPLY_BYTES)
                    print(f'Handshake 0x{datagram[0]:02X} answered; waiting for sensor packets.', flush=True)
                elif reason != refusal:
                    print(f'Handshake not answered, board not ready for HIL: {reason}.', flush=True)
                refusal = reason
            elif datagram is not None:
                if run is None:
                    run = Run(client, args, send_reply, new_output(args))
                    print('Sensor packets arriving: holding the first '
                          f'{args.settle:g} s for the reference altitude.', flush=True)
                sensor, values = decode(datagram, scales)
                received += 1
                ignored += values is None
                last_packet = now
                run.feed(sensor, values)
            if run and now - last_packet > args.idle_stop:
                print(f'No sensor packets for {args.idle_stop:g} s: run finished.', flush=True)
                run.stop(completed=True)
                run = None
            if now - report_at >= 1:
                if run and run.started:
                    print(f'{received} packets/s ({ignored} ignored), sample {run.assembler.index}, '
                          f'{run.lag_ms():.0f} ms behind the PC clock, unpaired {run.assembler.replaced}'
                          + (f', {send_errors} replies not delivered' if send_errors else ''), flush=True)
                received = ignored = send_errors = 0
                report_at = now
    finally:
        if run:
            run.stop(completed=False)
        receiver.close()
        sender.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--port', required=True, help='Board USB serial port, for example COM7')
    parser.add_argument('--host', default='127.0.0.1')
    parser.add_argument('--udp-in', type=int, default=5000, help='Port Simulink sends sensor packets to')
    parser.add_argument('--udp-out', type=int, default=5001, help='Port Simulink receives the 14-byte reply on')
    parser.add_argument('--rate', type=float, default=200, help='Simulink accelerometer/gyroscope rate, Hz')
    parser.add_argument('--reply-rate', type=float, default=100,
                        help='Replies to Simulink per second; must divide --rate (UDP Receive block rate)')
    parser.add_argument('--in-flight', type=int, default=2,
                        help='Samples sent before waiting for the oldest reply (1 = one at a time)')
    parser.add_argument('--settle', type=float, default=1.0, help='Seconds of PAD data averaged for the reference altitude')
    parser.add_argument('--idle-stop', type=float, default=2.0, help='Seconds without sensor packets that end a run')
    parser.add_argument('--drogue-pyro', type=int, default=1, choices=range(1, 5))
    parser.add_argument('--main-pyro', type=int, default=2, choices=range(1, 5))
    parser.add_argument('--surface-channel', type=int, default=1, choices=range(1, 5),
                        help='Control surface channel sent to Simulink as the airbrake opening')
    parser.add_argument('--load-plan', action='store_true',
                        help='Overwrite the board plan with the HIL plan and enable control surfaces (previous plan lost)')
    parser.add_argument('--main-altitude', type=float, default=300, help='With --load-plan: main below this altitude, m')
    parser.add_argument('--record', action='store_true', help='Also record the run to board flash')
    parser.add_argument('--record-bytes', type=int, default=1048576, help='Reserved sample capacity, multiple of 4096')
    parser.add_argument('--output', type=Path, help='Bridge CSV (default: a new file under .pio); one run only')
    args = parser.parse_args()
    if args.record and (args.record_bytes <= 0 or args.record_bytes % 4096):
        raise ValueError('--record-bytes must be a positive multiple of 4096')
    if args.drogue_pyro == args.main_pyro:
        raise ValueError('Drogue and main must be different pyro channels')
    reply_interval(args.rate, args.reply_rate)  # Reject a bad pair before connecting.
    if args.main_altitude <= 0:
        raise ValueError('--main-altitude must be positive')
    if args.in_flight < 1:
        raise ValueError('--in-flight must be at least 1')
    # The bridge owns the port directly: DeviceConnection's worker allows one request at a time.
    link = transport.open_serial(args.port)
    try:
        time.sleep(0.15)  # Same settling as DeviceConnection after DTR.
        link.reset_input_buffer()
        client = transport.Client(link)
        info = client.request('info', timeout=8, retries=0)
        if info.get('device') != 'Perpetual' or info.get('protocol_version') != transport.PROTOCOL_VERSION:
            raise RuntimeError(f'{args.port} is not a Perpetual board with protocol {transport.PROTOCOL_VERSION}')
        if client.request('control status').get('transport') != 'usb':
            raise RuntimeError('Use the board USB port: closed-loop HIL needs its speed')
        if args.load_plan:
            load_plan(client, args)
        if args.record:
            recovered = client.request('flights recover', timeout=600)
            if recovered.get('corrupt_flights', 0):
                print(f'Warning: {recovered["corrupt_flights"]} corrupt flight(s) retained.', flush=True)
        serve(client, args)
    finally:
        link.close()


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        print('Bridge stopped.', file=sys.stderr)
    except Exception as error:
        print(f'Bridge failed: {error}', file=sys.stderr)
        sys.exit(1)
