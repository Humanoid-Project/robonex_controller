"""Receiver input check with fake UDP packets, no hardware: sticks -> command, and zero when the link is lost.

Run: python test/test_crsf.py
"""
import os
import socket
import sys
import time

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))

import controller.receiver_crsf as c

PORT = 15420   # leaves the real port free
STICKS = {"vx": (1, 1, 0.8), "vy": (0, -1, 0.5), "wz": (3, -1, 0.8)}


def frame(kind, payload):
    body = bytes([kind]) + payload
    return bytes([0xC8, len(body) + 1]) + body + bytes([c.crc8(body)])


def rc(*sticks, sd=1):
    raw = [round(992 + 819 * s) for s in (*sticks, 0, 0, 0, sd)] + [992] * 8
    return frame(c.RC_CHANNELS, sum(v << 11 * i for i, v in enumerate(raw)).to_bytes(22, "little"))


def link(quality):
    return frame(c.LINK_STATS, bytes([20, 20, quality, 0, 0, 0, 0, 0, 0, 0]))


def test_receiver():
    assert c.crc8(b"123456789") == 0xBC   # CRC-8/DVB-S2 check value
    pad = c.Receiver(STICKS, PORT)
    out = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

    def send(data):
        out.sendto(data, ("127.0.0.1", PORT))
        time.sleep(0.02)
        return pad.command()

    assert not pad.command().any() and not pad.alive                      # nothing received yet
    assert np.allclose(send(rc(0, 1, 0, 0)), [0.8, 0, 0])                 # right stick up: forward
    assert np.allclose(send(rc(1, 0, 0, 0)), [0, -0.5, 0])                # right stick right: -y
    assert np.allclose(send(rc(0, 0, 0, 1)), [0, 0, -0.8])                # left stick right: turn right
    assert not send(rc(0.082, 0, 1, -0.059)).any()                        # measured rest offsets, throttle up
    assert np.allclose(send(rc(0, 1, 0, 0)), [0.8, 0, 0])
    assert not send(rc(0, 1, 0, 0, sd=-1)).any() and pad.lost.startswith("SD OFF")   # SD off: stick ignored
    assert np.allclose(send(rc(0, 1, 0, 0)), [0.8, 0, 0]) and pad.alive   # SD on again
    send(rc(0, 0, 0, 0))
    bad = rc(0, -1, 0, 0)
    assert not send(b"\x00\xc8" + bad[:-1] + bytes([bad[-1] ^ 1])).any()  # noise and a bad CRC: ignored
    good = rc(0, 1, 0, 0)
    send(good[:9])
    assert np.allclose(send(good[9:]), [0.8, 0, 0])                       # frame split over two packets
    assert not send(link(0) + good).any() and not pad.alive               # link quality 0 %
    assert np.allclose(send(link(100) + good), [0.8, 0, 0])               # link back
    time.sleep(c.LOST_AFTER + 0.1)
    assert not pad.command().any() and pad.lost.startswith("NO STICK")    # frames stopped
    print("PASS")


if __name__ == "__main__":
    test_receiver()
