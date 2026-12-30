import numpy as np


class StickInput:
    def __init__(self, sticks, deadband):
        self.sticks = sticks
        self.deadband = deadband

    def command(self):
        self.poll()
        if not self.alive:
            return np.zeros(3, dtype=np.float32)
        out = []
        for axis, sign, limit in self.sticks.values():
            v = sign * self.axes[axis]
            v = 0.0 if abs(v) < self.deadband else (v - np.copysign(self.deadband, v)) / (1 - self.deadband)
            out.append(v * limit)
        return np.array(out, dtype=np.float32)
