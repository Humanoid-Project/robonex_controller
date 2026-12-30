"""Forward the ELRS receiver's bytes (CRSF) from the Jetson UART to the laptop over UDP. Standard library only.

    python3 crsf_to_udp.py 10.42.0.1      # laptop address, Ctrl+C to stop

Reads only: nothing is sent to the receiver. No other program may read the port at the same time.
Wiring (Orin NX devkit 40-pin header): receiver - -> 6, 5V -> 4, T -> 10 (RX), R -> 8 (TX).

Env:  CRSF_PORT  default /dev/ttyTHS1
"""
import fcntl
import os
import select
import socket
import struct
import sys
import time

PORT = os.environ.get("CRSF_PORT", "/dev/ttyTHS1")
BAUD = 420000
UDP_PORT = 5420


def open_uart(path):
    """Raw 8N1. termios2 (asm-generic: x86, arm64) because 420000 is not a standard baud rate."""
    fd = os.open(path, os.O_RDONLY | os.O_NOCTTY | os.O_NONBLOCK)
    cflag = 0o60 | 0o200 | 0o4000 | 0o10000   # CS8 | CREAD | CLOCAL | BOTHER
    fcntl.ioctl(fd, 0x402C542B, struct.pack("4IB19s2I", 0, 0, cflag, 0, 0, bytes(19), BAUD, BAUD))   # TCSETS2
    return fd


def main():
    if len(sys.argv) != 2:
        raise SystemExit("usage: crsf_to_udp.py LAPTOP_IP")
    target = (sys.argv[1], UDP_PORT)
    fd = open_uart(PORT)
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    count, error, shown = 0, "", time.monotonic()
    while True:
        if select.select([fd], [], [], 0.2)[0]:
            data = os.read(fd, 1024)
            try:
                sock.sendto(data, target)
                count += len(data)
            except OSError as e:   # cable out: keep trying
                error = f"  SEND FAILED: {e}"
        if (now := time.monotonic()) - shown >= 1.0:
            print(f"\r\033[K{PORT} -> {target[0]}:{UDP_PORT}  {count / (now - shown):5.0f} bytes/s"
                  f"{error or ('' if count else '  NO DATA: radio on and bound?')}", end="", flush=True)
            count, error, shown = 0, "", now


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print()
