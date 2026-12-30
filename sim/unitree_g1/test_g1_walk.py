"""Headless check: the G1 walks forward 10 s on a fixed command without falling.

Run: ../../.venv/bin/python test_g1_walk.py  (same G1_URDF and UNITREE_RL_GYM as the walker)
"""
import contextlib

import numpy as np

import g1_mujoco_joystick_usb as g

SECONDS, CMD = 10.0, np.array([0.5, 0.0, 0.0], np.float32)


class FakePad:
    alive = True

    def __init__(self, _path):
        pass

    def command(self):
        return CMD


class FakeViewer:
    def __init__(self, data):
        self.data, self.syncs = data, 0
        self.min_z = 9.0

    def is_running(self):
        self.min_z = min(self.min_z, self.data.qpos[2])
        return self.data.time < SECONDS

    def sync(self):
        pass


def test_walk():
    box = {}

    @contextlib.contextmanager
    def launch_passive(_model, data):
        box["v"] = FakeViewer(data)
        yield box["v"]

    g.Joystick = FakePad
    g.mujoco.viewer.launch_passive = launch_passive
    g.time.sleep = lambda _s: None
    g.main()
    v = box["v"]
    x, z = v.data.qpos[0], v.min_z
    print(f"\nforward {x:.2f} m in {SECONDS:.0f} s, lowest pelvis {z:.3f} m")
    assert z > 0.5, "fell"
    assert x > 2.0, "did not walk forward"


if __name__ == "__main__":
    test_walk()
