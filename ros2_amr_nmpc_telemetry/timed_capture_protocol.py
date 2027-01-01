"""Bounded capture policy and owned-process cleanup, independent of ROS."""
import os
import signal
import time

from .timed_benchmark import NS

DURATIONS = (10, 30)
MARGIN_NS = 200_000_000


def capture_protocol(duration_seconds):
    """Preserve 10 s baseline; allow only predeclared 30 s repetitions."""
    if type(duration_seconds) is not int or duration_seconds not in DURATIONS:
        raise ValueError("duration must be 10 or 30 integer simulated seconds")
    return duration_seconds * NS, (90 if duration_seconds == 10 else 180), duration_seconds * 10


class CaptureCancellation:
    """Signal callbacks only latch; never interrupt process-group cleanup."""
    def __init__(self):
        self.requested = None

    def request(self, signum, _frame=None):
        if self.requested is None:
            self.requested = signum

    def check(self):
        if self.requested is not None:
            raise RuntimeError(f"capture cancelled by signal {self.requested}")


def group_alive(pid):
    try:
        os.killpg(pid, 0)
        return True
    except ProcessLookupError:
        return False


def cleanup(process):
    """Terminate only the process group created by this capture."""
    if process is None:
        return True
    for sig, wait in ((signal.SIGINT, 8), (signal.SIGTERM, 5), (signal.SIGKILL, 3)):
        if not group_alive(process.pid):
            process.poll()
            return True
        try:
            os.killpg(process.pid, sig)
        except ProcessLookupError:
            pass
        deadline = time.monotonic() + wait
        while time.monotonic() < deadline:
            process.poll()
            if not group_alive(process.pid):
                return True
            time.sleep(0.1)
    process.poll()
    return not group_alive(process.pid)
