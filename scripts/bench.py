#!/usr/bin/env python3
"""Measure the latency and the read throughput of the programmer.

  scripts/bench.py /dev/ttyACM0
  scripts/bench.py 192.168.1.50:5000

Needs no target: it reads whatever MISO has, and leaves the target power off.
"""

import argparse
import os
import select
import socket
import statistics
import time
import tty

ACK, NAK = 0x06, 0x15
SYNCNOP, Q_RDNMAXLEN, O_SPIOP, S_SPIFREQ = 0x10, 0x11, 0x13, 0x14
TIMEOUT = 5


class Serial:
    def __init__(self, path):
        self.fd = os.open(path, os.O_RDWR | os.O_NOCTTY)
        tty.setraw(self.fd)

    def send(self, data):
        while data:
            data = data[os.write(self.fd, data) :]

    def recv(self, size, timeout=TIMEOUT):
        if not select.select([self.fd], [], [], timeout)[0]:
            raise TimeoutError("no response")
        return os.read(self.fd, size)


class Tcp:
    def __init__(self, address):
        host, port = address.rsplit(":", 1)
        self.sock = socket.create_connection((host, int(port)), TIMEOUT)
        self.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)

    def send(self, data):
        self.sock.sendall(data)

    def recv(self, size, timeout=TIMEOUT):
        self.sock.settimeout(timeout)
        return self.sock.recv(size)


def command(io, data, response_len):
    """Send a command and return its response, without the ACK."""
    io.send(data)
    response = b""
    while len(response) < response_len:
        part = io.recv(response_len - len(response))
        if not part:
            raise ConnectionError("connection closed")
        response += part
        if response[0] != ACK:
            raise RuntimeError(f"command {data[0]:#x} was rejected")
    return response[1:]


def synchronize(io):
    """Get in step, also when the last user stopped inside a command."""
    for _ in range(5):
        io.send(bytes([SYNCNOP]))
        response = b""
        try:
            while not response.endswith(bytes([NAK, ACK])):
                part = io.recv(4096, timeout=1)
                if not part:
                    raise ConnectionError("connection closed")
                response += part
            return
        except TimeoutError:
            pass
    raise TimeoutError("no response")


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("device", help="serial port or host:port")
    parser.add_argument("--spispeed", type=float, default=20, help="MHz (default: 20)")
    parser.add_argument("--seconds", type=float, default=3, help="per read size")
    args = parser.parse_args()

    io = Serial(args.device) if args.device.startswith("/") else Tcp(args.device)
    synchronize(io)
    hz = command(io, bytes([S_SPIFREQ]) + int(args.spispeed * 1e6).to_bytes(4, "little"), 5)
    print(f"SPI clock: {int.from_bytes(hz, 'little') / 1e6:.2f} MHz")
    max_read = int.from_bytes(command(io, bytes([Q_RDNMAXLEN]), 4), "little")

    times = []
    for _ in range(500):
        start = time.perf_counter()
        # RDSR: flashrom sends lots of these while writing.
        command(io, bytes([O_SPIOP, 1, 0, 0, 1, 0, 0, 0x05]), 2)
        times.append((time.perf_counter() - start) * 1e3)
    times.sort()
    print(
        f"round trip: median {statistics.median(times):.2f} ms, "
        f"p95 {times[int(len(times) * 0.95)]:.2f} ms, max {times[-1]:.2f} ms"
    )

    for size in sorted({256, 1024, 4096, max_read}):
        if size > max_read:
            continue
        read = bytes([O_SPIOP, 4, 0, 0]) + size.to_bytes(3, "little") + b"\x03\0\0\0"
        total = 0
        start = time.perf_counter()
        while (elapsed := time.perf_counter() - start) < args.seconds:
            total += len(command(io, read, size + 1))
        print(f"read {size:5} bytes: {total / elapsed / 1000:7.1f} KB/s")


if __name__ == "__main__":
    main()
