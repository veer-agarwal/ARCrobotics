"""ArcSim fault model, per channel. Pure Python, no ROS (tests/unit/test_faults.py).

A channel sits between simulated hardware and production consumers (the relay
in fault_relay.py). For each message it decides, in simulation time:

  dropout          probability the message is lost
  latency_s        delivered this much later, with its original stamp
  noise_m          Gaussian noise on positions (point cloud x/y/z, odometry x/y)
  noise_rad        Gaussian noise on the odometry heading
  freeze_after_s   after this many seconds of messages, the content freezes: the
                   last value is repeated with fresh stamps (a stuck sensor)

Everything is off unless set; a channel with no settings passes messages
through untouched. The random stream is seeded per channel, so a run with the
same seed and messages makes the same decisions.
"""
import math
import random

CHANNEL_KEYS = ('dropout', 'latency_s', 'noise_m', 'noise_rad', 'freeze_after_s')


class Channel:
    def __init__(self, name, settings=None, seed=0):
        settings = dict(settings or {})
        unknown = set(settings) - set(CHANNEL_KEYS)
        if unknown:
            raise ValueError(f'{name}: unknown fault settings {sorted(unknown)}')
        for key, value in settings.items():
            if not isinstance(value, (int, float)) or math.isnan(value) or value < 0:
                raise ValueError(f'{name}.{key} must be a number >= 0')
        if settings.get('dropout', 0) > 1:
            raise ValueError(f'{name}.dropout is a probability, at most 1')
        self.name = name
        self.dropout = float(settings.get('dropout', 0.0))
        self.latency = float(settings.get('latency_s', 0.0))
        self.noise_m = float(settings.get('noise_m', 0.0))
        self.noise_rad = float(settings.get('noise_rad', 0.0))
        self.freeze_after = float(settings.get('freeze_after_s', 0.0))
        self.rng = random.Random(f'{seed}:{name}')
        self.first = None
        self.counts = {'in': 0, 'dropped': 0, 'frozen': 0}

    @property
    def active(self):
        return any((self.dropout, self.latency, self.noise_m, self.noise_rad, self.freeze_after))

    def admit(self, now):
        """None if the message is dropped, else the simulation time to deliver it."""
        self.counts['in'] += 1
        if self.first is None:
            self.first = now
        if self.dropout and self.rng.random() < self.dropout:
            self.counts['dropped'] += 1
            return None
        return now + self.latency

    def frozen(self, now):
        """True once the content must stop changing."""
        if not self.freeze_after or self.first is None:
            return False
        if now - self.first >= self.freeze_after:
            self.counts['frozen'] += 1
            return True
        return False

    def position_noise(self):
        return self.rng.gauss(0.0, self.noise_m) if self.noise_m else 0.0

    def heading_noise(self):
        return self.rng.gauss(0.0, self.noise_rad) if self.noise_rad else 0.0

    def summary(self):
        return {'channel': self.name, 'dropout': self.dropout, 'latency_s': self.latency,
                'noise_m': self.noise_m, 'noise_rad': self.noise_rad,
                'freeze_after_s': self.freeze_after, **self.counts}
