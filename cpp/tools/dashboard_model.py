"""Bounded, schema-driven telemetry state. No GUI or serial dependency."""
from collections import defaultdict, deque
import math
import time


def euler_deg(w, x, y, z):
    """Roll/pitch/yaw in degrees from a unit quaternion (aerospace ZYX order)."""
    roll = math.degrees(math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)))
    pitch = math.degrees(math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x)))))
    yaw = math.degrees(math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))
    return {'roll_deg': roll, 'pitch_deg': pitch, 'yaw_deg': yaw}


class Model:
    def __init__(self):
        self.schemas = {}
        self.latest = {}
        self.history = defaultdict(lambda: deque(maxlen=1500))
        self.health = {}
        self.params = {}
        self.identity = "Waiting for hello"
        self.dashboard = False

    def feed(self, line, now=None):
        now = time.monotonic() if now is None else now
        p = line.strip().split(',')
        if p[0] == '#hello':
            self.identity = ' / '.join(p[1:])
            self.dashboard = len(p) > 1 and p[1] == 'dashboard'
        elif p[0] == '#schema' and len(p) > 3:
            self.schemas[p[1]] = p[2:]
        elif p[0] == '#param' and len(p) >= 7:
            self.params[p[1]] = p[2:6] + [','.join(p[6:])]
        elif p[0] == '#param_set' and len(p) == 4 and p[2] in self.params:
            self.params[p[2]][0] = p[3]
        elif p[0] in self.schemas:
            fields = self.schemas[p[0]]
            if len(fields) != len(p)-1:
                return False
            values = {}
            for key, raw in zip(fields, p[1:]):
                try:
                    v = float(raw)
                    if not math.isfinite(v):
                        return False
                    values[key] = v
                except ValueError:
                    values[key] = raw
            if p[0] == 'imu' and all(isinstance(values.get(k), float) for k in ('qw', 'qx', 'qy', 'qz')):
                values = {**euler_deg(values['qw'], values['qx'], values['qy'], values['qz']), **values}
            self.latest[p[0]] = (now, values)
            if p[0] == 'health':
                self.health[values.get('device')] = (now, values)
            else:
                self.history[p[0]].append((now, values))
            return True
        return False

    def validate(self, name, value):
        if name not in self.params:
            raise ValueError('Select a parameter first')
        number = float(value)
        _, low, high, _, _ = self.params[name]
        if not math.isfinite(number) or not float(low) <= number <= float(high):
            raise ValueError(f'Value must be between {low} and {high}')
        return f'set {name} {number:g}'
