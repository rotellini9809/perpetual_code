"""Shared PC-only adapters for the real Python replay/download clients."""
from contextlib import contextmanager
import importlib.util
from pathlib import Path
import subprocess

ROOT = Path(__file__).resolve().parents[2]


def load_tool(relative):
    path = ROOT / relative
    spec = importlib.util.spec_from_file_location(path.stem, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def raises(kind, operation):
    try: operation()
    except kind as error: return error
    raise AssertionError(f'Expected {kind.__name__}')


@contextmanager
def command_device(*arguments):
    """Start the PC firmware (command_device.exe); yields the process and a link to it."""
    process = subprocess.Popen([str(ROOT / '.pio/tests/bin/command_device.exe'), *arguments],
                               stdin=subprocess.PIPE, stdout=subprocess.PIPE)
    try:
        yield process, ProcessLink(process)
    finally:
        process.stdin.close()
        process.wait(timeout=10)
        process.stdout.close()


class ProcessLink:
    def __init__(self, process):
        self.process = process

    def write(self, data):
        self.process.stdin.write(data)
        self.process.stdin.flush()
        return len(data)

    def read(self, count):
        return self.process.stdout.read(count)
