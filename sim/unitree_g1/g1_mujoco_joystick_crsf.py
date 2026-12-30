"""Walk the Unitree G1 in MuJoCo with the RadioMaster Pocket through its ELRS receiver on the Jetson Orin NX.

The NX runs nx/crsf_to_udp.py, which sends the receiver's bytes (CRSF) here over UDP; the simulation runs on
this machine. Same walker as g1_mujoco_joystick_usb.py, only the stick input differs.

Env:  G1_URDF, UNITREE_RL_GYM   see g1_mujoco_joystick_usb.py
"""
import socket
import time

import g1_mujoco_joystick_usb as g

UDP_PORT = 5420      # same as nx/crsf_to_udp.py
LOST_AFTER = 0.5     # s without a channel frame -> zero command
g.DEADBAND = 0.10    # this Pocket's released sticks rest up to 8 % off center; calibrate the radio to lower it

RC_CHANNELS, LINK_STATS = 0x16, 0x14
ADDRESSES = (0xC8, 0xEA, 0xEE, 0xEC)


def crc8(data):
    crc = 0
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = ((crc << 1) ^ 0xD5 if crc & 0x80 else crc << 1) & 0xFF
    return crc


def take_frames(buf):
    """Remove complete frames from bytearray buf and return [(type, payload)]. Skips bad bytes."""
    frames = []
    while len(buf) >= 2:
        size = buf[1]   # type + payload + crc
        if buf[0] not in ADDRESSES or not 2 <= size <= 62:
            del buf[0]
        elif len(buf) < size + 2:
            break
        elif crc8(buf[2:size + 1]) != buf[size + 1]:
            del buf[0]
        else:
            frames.append((buf[2], bytes(buf[3:size + 1])))
            del buf[:size + 2]
    return frames


class Receiver(g.Joystick):
    """CH1-4 in the same order as the USB joystick axes. Radio off, link lost or cable out zeroes the command."""
    lost = "NO STICK DATA: is crsf_to_udp.py running on the NX, and the radio on?"

    def __init__(self, _path):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("", UDP_PORT))
        self.sock.setblocking(False)
        self.axes = [0.0] * 4
        self.buf = bytearray()
        self.last_rc = -1e9
        self.link_ok = True

    @property
    def alive(self):
        return self.link_ok and time.monotonic() - self.last_rc < LOST_AFTER

    def poll(self):
        try:
            while True:
                self.buf += self.sock.recv(2048)
        except BlockingIOError:
            pass
        for kind, payload in take_frames(self.buf):
            if kind == RC_CHANNELS and len(payload) == 22:
                bits = int.from_bytes(payload, "little")   # 16 x 11 bits, center 992, +-100 % = +-819
                self.axes = [max(-1.0, min(1.0, ((bits >> 11 * i & 0x7FF) - 992) / 819)) for i in range(4)]
                self.last_rc = time.monotonic()
            elif kind == LINK_STATS and len(payload) >= 3:
                self.link_ok = payload[2] > 0   # uplink quality, %


if __name__ == "__main__":
    g.Joystick = Receiver
    g.main()
