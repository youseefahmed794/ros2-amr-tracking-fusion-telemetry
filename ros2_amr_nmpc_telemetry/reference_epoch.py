"""One-shot reference scheduling, independent of the control law and ROS."""


class ReferenceEpoch:
    """Call only after existing state/dt guards; never reset on a stop."""
    def __init__(self):
        self.origin_ns = None

    def elapsed_ns(self, now_ns):
        if now_ns < 0:
            return None
        if self.origin_ns is None:
            self.origin_ns = now_ns
        if now_ns < self.origin_ns:
            return None
        return now_ns - self.origin_ns
