import os
import struct

from controller.command import StickInput


class Joystick(StickInput):
    """Linux joystick API (struct js_event), non-blocking. Any read error zeroes the command."""
    lost = "JOYSTICK LOST"

    def __init__(self, sticks, path="/dev/input/js0"):
        super().__init__(sticks, deadband=0.05)
        self.fd = os.open(path, os.O_RDONLY | os.O_NONBLOCK)
        self.axes = [0.0] * 8
        self.alive = True

    def poll(self):
        try:
            while True:
                _, value, kind, number = struct.unpack("IhBB", os.read(self.fd, 8))
                if kind & 0x02 and number < len(self.axes):
                    self.axes[number] = value / 32767.0
        except BlockingIOError:
            pass
        except OSError:   # unplugged
            self.alive = False
