"""Simulink HIL bridge against the PC firmware command endpoint; run through tools/run_tests.py."""
import contextlib
import io
import math
from pathlib import Path
import struct
import subprocess
import sys
import tempfile
from types import SimpleNamespace

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'test/fixtures'))
from client_fixture import ProcessLink, load_tool

bridge = load_tool('tools/replay/simulink_hil_bridge.py')
SCALES = bridge.sensor_scales()
RATE = 200


def packet16(sensor, values, resolution):
    """As MA_CS_NEWSIM's encodeSensor16 builds it."""
    return bytes([sensor]) + struct.pack('<3h', *(max(-32768, min(32767, round(v / resolution))) for v in values))


def baro_packet(pressure):
    """As MA_CS_NEWSIM's encodeSensor32 builds it, offset at the middle of the range."""
    return bytes([bridge.BARO_ID]) + struct.pack('<i', round((pressure - SCALES['pressure_offset']) / SCALES['pressure']))


def pressure_at(altitude):
    return 101325 * (1 - altitude / 44330) ** (1 / 0.1903)


def flight_packets():
    """Vertical flight at 200 Hz: 2 s PAD, 3 s at 6 g specific force, then ballistic, down to 150 m.
    Accelerometer and gyroscope every step, barometer every fourth (50 Hz), mag ignored."""
    dt, altitude, velocity, step = 1 / RATE, 0.0, 0.0, 0
    apogee = False
    while True:
        t = step * dt
        force = 9.81 if t < 2 else 60.0 if t < 5 else 0.0  # Specific force along +X (tail -> nose).
        if step % 4 == 0:
            yield baro_packet(pressure_at(altitude))
        yield packet16(bridge.ACC_ID, (force, 0, 0), SCALES['accel'])
        yield packet16(bridge.GYRO_ID, (0, 0, 0), SCALES['gyro'])
        yield bytes([7]) + bytes(6)
        if t >= 2:
            velocity += (force - 9.81) * dt
            altitude += velocity * dt
        apogee = apogee or velocity < 0
        if apogee and altitude < 150:
            return
        step += 1


def check_simulink_bridge_on_firmware():
    process = subprocess.Popen([str(ROOT / '.pio/tests/bin/command_device.exe')], stdin=subprocess.PIPE, stdout=subprocess.PIPE)
    try:
        client = bridge.transport.Client(ProcessLink(process))
        args = SimpleNamespace(rate=RATE, reply_rate=100, settle=1.0, drogue_pyro=1, main_pyro=2, surface_channel=1,
                               main_altitude=300, record=False, record_bytes=0, in_flight=2)
        # The fixture plan is replaced; loading again over the HIL plan gives the same result.
        names = lambda: [client.request(f'rule show {rule}')['name'] for rule in client.request('config show')['rule_ids']]
        assert names() and not any(name.startswith('HIL') for name in names())
        # A bistage selection left on the board would ABORT a tilted single-stage coast.
        assert client.request('config machine bistage 30')['bistage']
        for _ in range(2):
            with contextlib.redirect_stdout(io.StringIO()):
                bridge.load_plan(client, args)
            assert names() == ['HIL DROGUE', 'HIL MAIN']
            surface = client.request('surface show')
            assert surface['channel_mask'] == 1 and surface['conditions'] == 1
            assert client.request('config surfaces')['enabled'] and not client.request('config machine')['bistage']
        assert client.request(f'rule show {bridge.MAIN_RULE}')['conditions'] == 2
        assert bridge.board_not_ready(client) is None

        replies = []
        with tempfile.TemporaryDirectory() as folder, contextlib.redirect_stdout(io.StringIO()):
            run = bridge.Run(client, args, replies.append, Path(folder) / 'run.csv')
            for datagram in flight_packets():
                run.feed(*bridge.decode(datagram, SCALES))
            run.drain()  # The bridge never sends other commands with samples in flight.
            assert bridge.board_not_ready(client) == 'a HIL run is still active'
            run.stop(completed=True)
        assert bridge.board_not_ready(client) is None
        decoded = [struct.unpack('<BBfff', reply) for reply in replies]
        assert len(decoded) == (run.samples + 1) // 2
        phases = [phase for phase, *_ in decoded]
        gated = [surface for phase, _, _, _, surface in decoded if phase in (1, 2)]
        assert phases[0] == 0 and {1, 2, 3} <= set(phases), sorted(set(phases))
        # Whatever the compiled law: within 0..1 in BOOST and COAST (the gate), closed outside it.
        assert gated and all(0 <= s <= 1 for s in gated)
        assert all(s == 0 for phase, *_, s in decoded if phase not in (1, 2))
        assert client.request('surface show 0')['phase_mask'] == 2 | 4  # BOOST + COAST.
        first_descent = phases.index(3)
        assert decoded[first_descent - 1][1] == 0 and decoded[first_descent][1] & 1  # Drogue at apogee.
        main = next(i for i, reply in enumerate(decoded) if reply[1] & 2)
        assert decoded[main][2] < 300 < decoded[main - 1][2] + 5 and decoded[-1][1] == 3  # Main below 300 m, both latched.
        assert max(z for _, _, z, _, _ in decoded) > 1200
    finally:
        process.stdin.close()
        process.wait(timeout=10)
    print('Simulink bridge on firmware passed: plan overwrite, handshake readiness, phases, surface gate, '
          'drogue at apogee and main below the set altitude.')


if __name__ == '__main__':
    check_simulink_bridge_on_firmware()
