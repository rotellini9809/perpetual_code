"""Shared Perpetual USB/SPP protocol, connection worker and small CLI monitor."""
from concurrent.futures import Future
import json
import math
import queue
import threading
import time


PROTOCOL_VERSION = 2 # Must match `info` on the board; 2 renamed airbrakes to control surfaces.


class CommandError(RuntimeError):
    """The device replied with a normal command rejection; the link is healthy."""
    def __init__(self, command, response):
        self.command, self.response, self.code = command, response, response['code']
        super().__init__(f'{command}: {self.code}')


class ConnectionLost(RuntimeError):
    pass


class ProtocolError(ConnectionLost):
    pass


class ReplyTimeout(TimeoutError):
    """No reply after every allowed attempt. `resendable` is False for a command that changes the board:
    it was sent once and may or may not have been applied."""
    def __init__(self, message, command, resendable):
        super().__init__(message)
        self.command, self.resendable = command, resendable


def positive_seconds(value):
    if not isinstance(value, (int, float)) or isinstance(value, bool) or not math.isfinite(value) or value <= 0:
        raise ValueError('Timeout/interval must be finite and positive')
    return float(value)


def validate_command(command):
    if not isinstance(command, str) or not command.strip(' \t') or command.lstrip(' \t').startswith('@'):
        raise ValueError('Supply one command without a request ID')
    if any((ord(c) < 32 and c != '\t') or ord(c) > 126 for c in command):
        raise ValueError('Command must be ASCII without line endings or control characters')
    if len('@4294967295 '+command) > 128:
        raise ValueError('Request exceeds board line limit (including reserved uint32 ID)')


# Commands that only read: resending one can never change the board. Anything else is never resent,
# because a radio reconnect resets the board's ID cache and the resend would execute again.
_READ_ONLY = {'ping', 'info', 'status', 'sensors', 'diag', 'capabilities', 'help', 'preflight',
              'control status', 'bluetooth status', 'imu status', 'sim status', 'sim events', 'surface status',
              'config show', 'config draft', 'config validate', 'config orientation', 'config machine',
              'config surfaces', 'pyro continuity', 'flights status', 'flights failure', 'flights timing',
              'rule list'}
_READ_ONLY_PREFIXES = ('rule show ', 'condition show ', 'output show ', 'servo show ', 'pyro show ',
                       'surface show', 'flights list ', 'flights info ', 'flights config ', 'flights block ',
                       'flights summary ', 'flights calibration ')


def read_only(command):
    """True for a command that cannot change the board, so it may be resent after a lost reply."""
    command = ' '.join(command.split())
    return command in _READ_ONLY or command.startswith(_READ_ONLY_PREFIXES)


def reject_json_constant(_):
    raise ValueError('Non-finite JSON')


class Client:
    """Synchronous protocol on a borrowed link with bounded reads/writes.

    Serializes callers. A missing reply to a read-only command (read_only()) is
    recovered by resending the identical numbered request; a command that changes
    the board is never resent, because a radio reconnect clears the board's ID
    cache and the copy would execute again (see docs/technical/USB.md). Before each resend
    a bare LF ends any partial line the board kept (an empty line gets no reply)
    and input is discarded briefly. Until a reply arrives clean, stray lines from
    the recovery (late or duplicate replies, fragments) are dropped. A final
    timeout, IO or framing failure makes this instance unusable.
    CommandError retains structured firmware error data.
    DeviceConnection owns real ports; host fixtures may supply another byte link.
    """
    RETRIES = 2 # Resends of the same numbered request after a missing reply.
    RETRY_TIMEOUT = 3 # Upper bound on the wait after each resend, in seconds.
    FLUSH_SECONDS = .5 # Input discarded after the LF that ends a partial line.

    def __init__(self, link, *, clock=time.monotonic, stop=None, retries=RETRIES, observer=None):
        self.link, self.request_id = link, 0
        self.last_reply = None
        self._clock, self._stop = clock, stop
        self._lock, self._broken = threading.Lock(), False
        self._retries = retries
        self._observer = observer # Called with one line of text for each resend and recovery.
        self._received = self._dropped = 0 # Bytes read and stray lines dropped by the last wait.
        self._recovering = False # Stray lines may still arrive from an earlier resend.
        self._last_resent = 0 # Highest ID resent: later lines with an ID up to it are duplicates.

    @classmethod
    def worst_case_seconds(cls, timeout, retries=RETRIES):
        """Longest time one request can take before it fails, retries included."""
        resend = min(timeout, cls.RETRY_TIMEOUT)
        return timeout+retries*(min(cls.FLUSH_SECONDS, resend)+resend)

    def request(self, command, timeout=5, *, retries=None):
        """retries=None uses the client's setting; 0 fails on the first missing reply.
        Commands that change the board are never resent, whatever retries says."""
        validate_command(command)
        timeout = positive_seconds(timeout)
        retries = self._retries if retries is None else retries
        if type(retries) is not int or retries < 0:
            raise ValueError('Retries must be a nonnegative integer')
        resendable = read_only(command)
        if not resendable:
            retries = 0
        with self._lock:
            if self._broken:
                raise ConnectionLost('Session is unusable; reconnect and query state before any retry')
            if self.request_id == 0xFFFFFFFF:
                raise ConnectionLost('Request IDs exhausted; reconnect before sending another command')
            wire = f'@{self.request_id+1} {command}\n'.encode('ascii')
            if len(wire)-1 > 128:
                raise ValueError('Request exceeds board line limit')
            self.request_id += 1
            try:
                self._write(wire)
                response = self._await(command, timeout)
                resend, waited, dropped = min(timeout, self.RETRY_TIMEOUT), timeout, 0
                started = self._clock() if response is None and retries else 0
                for attempt in range(1, retries+1):
                    if response is not None:
                        break
                    self._recovering, self._last_resent = True, self.request_id
                    self._write(b'\n')
                    flushed = self._discard(min(self.FLUSH_SECONDS, resend))
                    # What arrived tells the two failures apart: nothing at all (request or reply
                    # lost whole, or the link stalled) or part of a line (bytes lost inside it).
                    seen = 'nothing received' if not self._received else f'{self._received} bytes received, no complete reply'
                    self._notify(f'Reply to @{self.request_id} {command} missing after {waited:g} s ({seen}'
                                 + (f', {flushed} more bytes discarded' if flushed else '') + f'); resending {attempt}/{retries}')
                    self._write(wire)
                    response, waited = self._await(command, resend), resend
                    dropped += self._dropped
                    if response is not None:
                        self._notify(f'@{self.request_id} {command} recovered by resend {attempt} after '
                                     f'{self._clock()-started+timeout:.1f} s' + (f', {dropped} stray lines dropped' if dropped else ''))
                if response is None:
                    attempts = 1+retries
                    raise ReplyTimeout(f'No reply for {command} after {attempts} attempt{"s"*(attempts > 1)}; outcome unknown'
                                       + ('' if resendable else ' (not resent: it changes the board; check its state before repeating it)')
                                       + '. Reconnect; on Bluetooth, move closer or use USB', command, resendable)
                self.last_reply = self._clock()
                if not response['ok']:
                    raise CommandError(command, response)
                return response
            except CommandError:
                raise
            except BaseException:
                self._broken = True
                raise

    def _stopped(self, message):
        if self._stop and self._stop.is_set():
            raise ConnectionLost(message)

    def _write(self, data):
        self._stopped('Connection closed; request outcome may be unknown')
        if self.link.write(data) != len(data):
            raise ConnectionLost('Incomplete command write; outcome unknown, not retrying')

    def _notify(self, text):
        if self._observer:
            try:
                self._observer(text)
            except Exception:
                pass # Diagnostics never break the protocol.

    def _discard(self, seconds):
        """Drop input for a while; returns the number of bytes dropped."""
        deadline, dropped = self._clock()+seconds, 0
        while self._clock() < deadline:
            self._stopped('Connection closed; request outcome may be unknown')
            dropped += len(self.link.read(max(1, getattr(self.link, 'in_waiting', 0))))
        return dropped

    def _await(self, command, timeout):
        """The reply to the current ID, or None when none arrived in time."""
        deadline = self._clock()+timeout
        raw = bytearray()
        self._received = self._dropped = 0
        while self._clock() < deadline:
            self._stopped('Connection closed; request outcome may be unknown')
            available = getattr(self.link, 'in_waiting', 0)
            data = self.link.read(max(1, min(1025-len(raw), available)))
            raw.extend(data); self._received += len(data)
            self._stopped('Connection closed; request outcome may be unknown')
            if self._clock() >= deadline:
                break
            while b'\n' in raw:
                line, _, rest = bytes(raw).partition(b'\n')
                raw = bytearray(rest)
                response = self._parse(line, command)
                if response is None:
                    self._dropped += 1
                    continue # A stray line from an earlier resend.
                trailing = bool(raw) or bool(getattr(self.link, 'in_waiting', 0))
                if trailing and not self._recovering:
                    raise ProtocolError('Unexpected data after reply; reconnect')
                # Leave recovery only once a reply arrived with nothing after it.
                self._recovering = trailing
                return response
            if len(raw) > 1024:
                if not self._recovering:
                    raise ProtocolError('Oversized reply')
                raw.clear() # A fragment merged with a later line: drop it.
        return None

    def _parse(self, line, command):
        """Validate one reply line; None for a stray line dropped during recovery."""
        try:
            response = json.loads(line.decode('utf-8'), parse_constant=reject_json_constant)
        except (ValueError, UnicodeError) as error:
            if self._recovering:
                return None
            raise ProtocolError('Malformed JSON reply') from error
        if not isinstance(response, dict) or type(response.get('id')) is not int or response['id'] != self.request_id:
            late_duplicate = isinstance(response, dict) and type(response.get('id')) is int and response['id'] <= self._last_resent
            if self._recovering or late_duplicate:
                return None
            raise ProtocolError('Unexpected reply ID; reconnect, do not replay requests automatically')
        expected = command.split()[0]
        if type(response.get('ok')) is not bool or response.get('type') != ('reply' if response['ok'] else 'error'):
            raise ProtocolError('Invalid reply envelope')
        if response.get('command', expected if not response['ok'] else None) != expected:
            raise ProtocolError('Unexpected reply command')
        if not response['ok'] and (not isinstance(response.get('code'), str) or not response['code']):
            raise ProtocolError('Invalid error reply')
        if not response['ok'] and response['code'] in ('ID_CONFLICT', 'STALE_REQUEST'):
            # After a resend, ID_CONFLICT means the board executed a damaged copy of this request.
            raise ProtocolError('Device request-ID session disagrees; reconnect and query state')
        return response


def open_serial(port):
    """Same PC port settings for USB and outgoing SPP; module UART is configured separately (MAIN: 230400)."""
    import serial
    link = serial.Serial(port=None, baudrate=115200, timeout=.05, write_timeout=2)
    try:
        link.port = port
        link.dtr = False
        link.open()
        link.dtr = True
        return link
    except BaseException:
        link.close()
        raise


class DeviceConnection:
    """One worker owns the port, bounded FIFO and idle heartbeat.

    connect()/submit() return Futures for a future GUI. request() and the context
    manager are blocking conveniences for scripts. Client resends a request only
    under its own ID; reconnect is explicit and never resubmits commands. Future callbacks can run on the worker; marshal to UI.
    """
    def __init__(self, port, *, opener=open_serial, heartbeat_interval=2, reply_timeout=3, settle=.15):
        self.port, self._opener = port, opener
        self._interval, self._timeout = positive_seconds(heartbeat_interval), positive_seconds(reply_timeout)
        if not isinstance(settle, (int, float)) or not math.isfinite(settle) or settle < 0:
            raise ValueError('Port settling delay must be finite and nonnegative')
        self._settle = settle
        self.observer = None # Optional callable(text) for resend diagnostics; runs on the worker.
        self._lock = threading.Lock()
        self._thread = None
        self._state, self._error, self._pending = 'disconnected', None, None
        self._lost_reply = None # {command, resendable} when the session ended on a ReplyTimeout.
        self._last_reply, self._info, self._transport = None, None, None
        self._stop = threading.Event()
        self._jobs = queue.Queue(maxsize=32)
        self._ready, self._closed = Future(), Future()
        self._closed.set_result(None)

    def snapshot(self):
        with self._lock:
            age = None if self._last_reply is None else max(0, time.monotonic()-self._last_reply)
            state = self._state
            # A heartbeat may still be resending: allow its full retry budget.
            if state == 'connected' and age is not None and age > self._interval+Client.worst_case_seconds(self._timeout):
                state = 'unresponsive'
            return dict(state=state, port=self.port, transport=self._transport, pending=self._pending,
                        reply_age_s=age, error=self._error, lost_reply=self._lost_reply, info=dict(self._info) if self._info else None)

    def connect(self):
        with self._lock:
            if self._thread is not None or not self._closed.done():
                raise RuntimeError('Disconnect this session before connecting again')
            self._stop.clear()
            self._jobs = queue.Queue(maxsize=32)
            self._ready, self._closed = Future(), Future()
            self._state, self._error, self._pending, self._lost_reply = 'connecting', None, None, None
            self._last_reply, self._info, self._transport = None, None, None
            self._thread = threading.Thread(target=self._run, name='Perpetual connection', daemon=True)
            self._thread.start()
            ready = self._ready
        return ready

    def submit(self, command, timeout=5):
        validate_command(command)
        timeout = positive_seconds(timeout)
        future = Future()
        with self._lock:
            if self._state not in ('connected', 'waiting') or self._stop.is_set():
                raise ConnectionLost('Connection is not ready')
            try:
                self._jobs.put_nowait((future, command, timeout))
            except queue.Full as error:
                raise RuntimeError('Command queue is full') from error
        return future

    def request(self, command, timeout=5):
        if threading.current_thread() is self._thread:
            raise RuntimeError('Use submit(), not blocking request(), in a Future callback')
        return self.submit(command, timeout).result()

    def disconnect(self, wait=True):
        with self._lock:
            thread = self._thread
            closed = self._closed
            if thread is None:
                self._state = 'disconnected'
                return closed
            self._state = 'disconnecting'
            self._stop.set()
            try:
                self._jobs.put_nowait(None)
            except queue.Full:
                pass
        if wait and thread is not threading.current_thread():
            thread.join(3)
            if thread.is_alive():
                raise TimeoutError('Port worker is still closing; wait for disconnect completion')
        return closed

    def _confirmed(self, client):
        with self._lock:
            self._last_reply, self._pending = client.last_reply, None
            if not self._stop.is_set():
                self._state = 'connected'

    def _run(self):
        link, current, established = None, None, False
        try:
            if not self._ready.set_running_or_notify_cancel():
                self._stop.set()
                return
            link = self._opener(self.port)
            if self._stop.wait(self._settle):
                raise ConnectionLost('Connection cancelled')
            client = Client(link, stop=self._stop, observer=self.observer)
            # No resend while probing: a silent port is usually another device; try the next one.
            info = client.request('info', timeout=8, retries=0)
            version = info.get('protocol_version')
            if info.get('device') != 'Perpetual' or type(version) is not int:
                raise ProtocolError('Unexpected device or unsupported protocol version')
            if version != PROTOCOL_VERSION:
                raise ProtocolError(f'Firmware protocol {version}, app expects {PROTOCOL_VERSION}: '
                                    'flash the firmware from the same release as the app')
            control = client.request('control status', timeout=self._timeout)
            if control.get('transport') not in ('usb', 'bluetooth'):
                raise ProtocolError('Missing transport identity')
            with self._lock:
                self._info, self._transport = info, control['transport']
            self._confirmed(client)
            established = True
            self._ready.set_result(dict(info))
            while not self._stop.is_set():
                due = max(0, client.last_reply+self._interval-time.monotonic())
                try:
                    job = self._jobs.get(timeout=due)
                except queue.Empty:
                    response = client.request('ping', timeout=self._timeout)
                    if response.get('message') != 'PONG':
                        raise ProtocolError('Invalid heartbeat reply')
                    self._confirmed(client)
                    continue
                if job is None:
                    break
                current, command, timeout = job
                if not current.set_running_or_notify_cancel():
                    current = None
                    continue
                with self._lock:
                    self._state, self._pending = 'waiting', command
                try:
                    response = client.request(command, timeout)
                except CommandError as error:
                    self._confirmed(client)
                    current.set_exception(error)
                else:
                    self._confirmed(client)
                    current.set_result(response)
                current = None
        except Exception as error:
            with self._lock:
                self._state = 'unresponsive' if established else 'error'
                self._error, self._pending = str(error), None
                if isinstance(error, ReplyTimeout):
                    self._lost_reply = dict(command=error.command, resendable=error.resendable)
            if current is not None and not current.done():
                current.set_exception(error)
            if not self._ready.done():
                self._ready.set_exception(error)
        finally:
            if link is not None:
                try:
                    link.close()
                except Exception:
                    pass
            # Change state before draining so concurrent submitters cannot add work.
            with self._lock:
                if self._stop.is_set():
                    self._state = 'disconnected'
                elif self._state not in ('error', 'unresponsive'):
                    self._state = 'unresponsive'
                self._pending = None
            while True:
                try:
                    job = self._jobs.get_nowait()
                except queue.Empty:
                    break
                if job is not None and job[0].set_running_or_notify_cancel():
                    job[0].set_exception(ConnectionLost('Connection closed before this command was sent'))
            with self._lock:
                self._thread = None
            self._closed.set_result(None)

    def __enter__(self):
        try:
            self.connect().result()
        except BaseException:
            self.disconnect()
            raise
        return self

    def __exit__(self, *_):
        self.disconnect()


def main():
    import argparse
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', required=True, help='USB or outgoing Bluetooth SPP port')
    parser.add_argument('--command', default='status', help='One command after handshake (default: status)')
    parser.add_argument('--watch', nargs='?', const=math.inf, type=float, default=0, metavar='SECONDS', help='Observe heartbeat state until Ctrl+C, or for SECONDS')
    args = parser.parse_args()
    if math.isnan(args.watch) or args.watch < 0:
        parser.error('--watch must be nonnegative')
    validate_command(args.command)
    with DeviceConnection(args.port) as device:
        print(json.dumps(device.snapshot()), flush=True)
        print(json.dumps(device.request(args.command)), flush=True)
        until = time.monotonic()+args.watch
        while time.monotonic() < until:
            time.sleep(.5)
            snapshot = device.snapshot()
            print(json.dumps(snapshot), flush=True)
            if snapshot['state'] in ('error', 'unresponsive'):
                raise ConnectionLost(snapshot['error'] or 'No recent device reply')


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        pass
    except Exception as error:
        raise SystemExit(str(error)) from error
