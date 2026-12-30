"""RadioMaster Pocket sticks through its ELRS receiver on the Jetson Orin NX.

The NX runs deploy/orin/crsf_to_udp.py, which sends the receiver's bytes (CRSF) here over UDP.
The sticks work only while the SD switch is on (lit).
"""
import socket
import time

from controller.command import StickInput

UDP_PORT = 5420      # same as deploy/orin/crsf_to_udp.py
LOST_AFTER = 0.1     # s without a channel frame -> zero command
DEADBAND = 0.10    # this Pocket's released sticks rest up to 8 % off center; calibrate the radio to lower it
SD = 7               # CH8, 2 positions: 999 us off, 2000 us on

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


class Receiver(StickInput):
    """CH1-4 in the same order as the USB joystick axes. Radio off, link lost, cable out or SD off: zero command."""

    def __init__(self, sticks, port=UDP_PORT):
        super().__init__(sticks, DEADBAND)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("", port))
        self.sock.setblocking(False)
        self.axes = [0.0] * 4
        self.buf = bytearray()
        self.last_rc = -1e9
        self.link_ok = True
        self.enabled = False   # SD switch

    @property
    def lost(self):
        """Why the sticks do nothing, "" if they work."""
        if not self.link_ok or time.monotonic() - self.last_rc > LOST_AFTER:
            return "NO STICK DATA: is crsf_to_udp.py running on the NX, and the radio on?"
        return "" if self.enabled else "SD OFF: press SD to drive"

    @property
    def alive(self):
        return not self.lost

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
                self.enabled = (bits >> 11 * SD & 0x7FF) > 992
                self.last_rc = time.monotonic()
            elif kind == LINK_STATS and len(payload) >= 3:
                self.link_ok = payload[2] > 0   # uplink quality, %
