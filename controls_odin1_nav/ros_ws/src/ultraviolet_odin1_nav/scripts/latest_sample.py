"""Thread-safe latest-sample handoff for expensive sensor processing."""

from threading import Lock


class LatestSample:
    """Retain at most one sample, replacing an unconsumed older sample."""

    def __init__(self):
        self._lock = Lock()
        self._sample = None
        self.received_count = 0
        self.replaced_count = 0

    def put(self, sample):
        """Store sample and discard any older sample that was not consumed."""
        with self._lock:
            if self._sample is not None:
                self.replaced_count += 1
            self._sample = sample
            self.received_count += 1

    def take(self):
        """Return and clear the newest pending sample, or None."""
        with self._lock:
            sample = self._sample
            self._sample = None
            return sample
