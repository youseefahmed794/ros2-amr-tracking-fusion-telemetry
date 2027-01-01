"""Optional bounded, observation-only startup trace; no ROS dependency."""
import json
import time
from pathlib import Path


class SparseStartupTrace:
    def __init__(self, path=None, limit=128):
        self.path = Path(path) if path else None
        self.limit = limit
        self.events = []
        self.last = {}
        self.dropped = 0

    def observe(self, channel, reason, **fields):
        if self.path is None or self.last.get(channel) == reason:
            return
        self.last[channel] = reason
        if len(self.events) >= self.limit:
            self.dropped += 1
            return
        self.events.append(dict(channel=channel, reason=reason,
                                monotonic_ns=time.monotonic_ns(), **fields))

    def save(self):
        if self.path is not None:
            with self.path.open("x") as output:
                json.dump(dict(events=self.events, dropped_transitions=self.dropped), output,
                          indent=2, allow_nan=False)
                output.write("\n")
