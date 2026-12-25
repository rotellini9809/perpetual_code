"""Regenerate the app screenshots of docs/APP_GUIDE.md.

    .venv/Scripts/python.exe tools/docs_screenshots.py [--port COMx] [--output DIR] [--only NAME ...]

Without --port it uses the PC firmware fixture of the desktop tests (build it first with
`python tools/run_tests.py --suite desktop`). The fixture has no sensors, radio, simulation or
recording: for the pictures only it reports the sensors as available and the board as
Perpetual-BRO on COM11, and it skips the screenshots that need a board (BOARD_ONLY). With --port
the app drives a real disarmed board and takes them all; it runs one virtual simulation with
recording and downloads that flight. `sensor-details.png` always replays the readings in
docs_screenshot_sensors.json (a resting board), so its plots stay the same.
"""
import argparse
import json
import re
import sys
import tempfile
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'test/integration'))
import desktop_support  # noqa: E402 (sets offscreen Qt and the import paths)
from desktop_support import Native, make_wait, session, start_app  # noqa: E402
from PySide6.QtWidgets import QFrame  # noqa: E402

NAMES = ['connection-disconnected', 'dashboard', 'configuration-rules', 'configuration-channels',
         'configuration-imu', 'servo-editor', 'settings-state-machine', 'settings-bluetooth',
         'sensor-details', 'flight-orientation', 'console', 'simulation-running', 'simulation-done', 'flights-download']
BOARD_ONLY = {'simulation-running', 'simulation-done', 'flights-download'}
WINDOW = (1380, 900)
HOPPINO = ROOT / 'datasets/hoppino_VOLO_UFFICIALE.csv'
SENSORS = Path(__file__).with_name('docs_screenshot_sensors.json')


class ScreenshotBoard(Native):
    """The test fixture dressed as a connected board, for pictures only."""
    bluetooth_default = 'Perpetual-BRO'

    def __init__(self):
        super().__init__(); self.failed_pyros = 3  # Continuity not checked yet, as before a flight.
        self.ready_to_arm = True  # Hardware checks pass: only the pyro continuity blocks ARM.

    def snapshot(self): return dict(super().snapshot(), port='COM11')

    def request(self, command, timeout=5):
        if command == 'sensors':
            self.sensor_time += 250
            return dict(imu_ready=True, baro_ready=True, baro_sample_valid=True, uptime_ms=self.sensor_time)
        response = super().request(command, timeout)
        if command == 'status': response.update(imu_ready=True, baro_ready=True)
        return response


def card_of(widget):
    """The card frame that holds a widget."""
    while widget is not None and not (isinstance(widget, QFrame) and widget.objectName() == 'card'):
        widget = widget.parentWidget()
    return widget


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--port', help='Real board port (all screenshots); default: PC fixture')
    parser.add_argument('--output', type=Path, default=ROOT / 'docs/images/app')
    parser.add_argument('--only', nargs='+', choices=NAMES, help='Regenerate only these screenshots')
    args = parser.parse_args()
    wanted = set(args.only or NAMES)
    if not args.port:
        skipped = sorted(wanted & BOARD_ONLY); wanted -= BOARD_ONLY
        if skipped: print('needs --port (a board):', ', '.join(skipped))
    args.output.mkdir(parents=True, exist_ok=True)
    app = start_app('en'); wait = make_wait(app)

    def pump(seconds):
        until = time.monotonic() + seconds
        while time.monotonic() < until: app.processEvents(); time.sleep(.03)

    def until(test, seconds):
        limit = time.monotonic() + seconds
        while not test():
            if time.monotonic() > limit: raise TimeoutError('the app did not finish in time')
            app.processEvents(); time.sleep(.03)
        pump(.3)

    def save(widget, name, size=None):
        if name not in wanted: return
        if size: widget.resize(*size)
        pump(.2)
        if not widget.grab().save(str(args.output / f'{name}.png')): raise OSError(f'{name}.png not saved')
        print('saved', name)

    if args.port:
        from perpetual_app.controller import Controller
        from perpetual_app.window import MainWindow
        controller = Controller(); window = MainWindow(controller); window.show(); window.resize(*WINDOW)
        window.navigate(0); save(window, 'connection-disconnected')
        controller.connect_port(args.port)
        until(lambda: controller.state.local is not None and not controller.state.foreground, 60)
        try: take(window, controller, wanted, save, until, pump)
        finally:
            controller.disconnect(); until(controller.can_close, 30)
            window._allow_close = True; window.close()
        return 0
    desktop_support.Native = ScreenshotBoard  # session() builds its board from this name.
    with session(app, wait, connect=False) as s:
        s.window.resize(*WINDOW); s.window.navigate(0); save(s.window, 'connection-disconnected')
    with session(app, wait) as s:
        s.window.resize(*WINDOW); take(s.window, s.controller, wanted, save, until, pump)
    return 0


def take(window, controller, wanted, save, until, pump):
    state = controller.state
    until(lambda: state.preflight and not state.foreground, 30)
    window.navigate(0); save(window, 'dashboard')
    if 'sensor-details' in wanted:
        window.show_sensor_details(); details = window._sensor_details
        controller.stream_sensors(False); details.history.clear(); data = json.loads(SENSORS.read_text(encoding='utf-8'))
        for i, sample in enumerate(data['samples']):
            details.receive(dict(sample, uptime_ms=1000 + i * data['interval_ms'], imu_ready=True, imu_sample_valid=True,
                                 baro_ready=True, baro_sample_valid=True, temperature_c=data['temperature_c']))
        save(details, 'sensor-details', (1040, 650)); details.hide()

    config = window.configuration_page; window.navigate(1)
    config.tabs.setCurrentIndex(0); save(window, 'configuration-rules')
    config.tabs.setCurrentIndex(1); save(window, 'configuration-channels')
    config.tabs.setCurrentWidget(config.imu_tab); save(window, 'configuration-imu')
    config.tabs.setCurrentIndex(0)
    if 'servo-editor' in wanted:
        from perpetual_app.dialogs import ChannelDialog
        dialog = ChannelDialog(window, 'servo', 1, state.local.servos[0], state.capabilities, controller)
        dialog.show(); save(dialog, 'servo-editor'); dialog.reject()

    settings = window.settings_page; window.navigate(4)
    save(card_of(settings.bistage_enabled), 'settings-state-machine')
    save(card_of(settings.bluetooth_suffix), 'settings-bluetooth')

    if wanted & {'simulation-running', 'simulation-done', 'flights-download'}:
        window.navigate(2); window.sim_record.setChecked(True); window.start_simulation()
        until(lambda: state.sim.get('active'), 30)
        until(lambda: state.sim.get('t_ms', 0) >= 11000 or not state.sim.get('active'), 60)
        save(window, 'simulation-running')
        until(lambda: not state.sim.get('active') and not state.foreground and not state.status.get('recording_busy'), 120)
        window.sim_record.setChecked(False); save(window, 'simulation-done')

    flights = window.recorded_flights_page
    if 'flights-download' in wanted:
        window.navigate(3); controller.list_flights(); until(lambda: state.flights and not state.foreground, 60)
        flights.flights_table.selectRow(0)
        with tempfile.TemporaryDirectory() as folder:
            sequence = state.flights[0]['sequence']
            controller.download(sequence, Path(folder) / f'flight_{sequence}.csv')
            until(lambda: state.download.get('state') not in ('downloading', 'cancelling') and not state.foreground, 300)
            shown = f'C:\\Users\\you\\Documents\\flight_{sequence}.csv'  # Not the temporary folder.
            flights.download_result.setText(re.sub(r'\S*flight_\d+\.csv', lambda _: shown, flights.download_result.text()))
            save(window, 'flights-download')
    if 'flight-orientation' in wanted:
        if not state.flight:
            controller.open_flight(HOPPINO); until(lambda: state.flight and not state.foreground, 60)
        window.navigate(3); save(card_of(flights.flight_orientation), 'flight-orientation', (1104, 346))

    window.navigate(5)
    for command in ('status', 'bluetooth status', 'imu status', 'flights list 0'):
        window.command_input.setText(command); window.send_console(); until(lambda: not state.foreground, 30)
    window.command_input.clear(); save(window, 'console')


if __name__ == '__main__':
    raise SystemExit(main())
