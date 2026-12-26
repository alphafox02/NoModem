# SPDX-License-Identifier: AGPL-3.0-or-later
"""Bounded loopback UDP to USB bridge for the opt-in UMTS lab test."""
import re
import socket
import time

LIMIT = 52
TURNS = 8
SIZES = (12, 16, 17, 24, 32, 36, 50, 52)


def sensor_message(turn):
    # Contains zeroes, non-ASCII bytes and both AM length boundaries.
    return bytes((turn * 37 + j * 91) & 255 for j in range(SIZES[turn]))


class Bridge:
    def __init__(self, listener, sensor=None):
        self.listener = listener
        self.sensor = sensor
        self.pending = None
        self.turn = 0
        self.stopped = False
        self.complete = False

    def request(self, turn):
        if self.pending or self.stopped or turn != self.turn or turn >= TURNS:
            raise ValueError('out-of-order relay request')
        if self.sensor:
            self.sensor.sendto(sensor_message(turn), self.listener.getsockname())
        deadline = time.monotonic() + 1.25
        while True:
            left = deadline - time.monotonic()
            if left <= 0:
                self.stopped = True
                return b''
            self.listener.settimeout(left)
            try:
                data, sender = self.listener.recvfrom(LIMIT + 1)
            except socket.timeout:
                self.stopped = True
                return b''
            if sender[0] == '127.0.0.1' and 0 < len(data) <= LIMIT:
                self.pending = (sender, data)
                return data

    def accept(self, turn, data):
        if not self.pending or turn != self.turn or not 1 <= len(data) <= 128:
            raise ValueError('unexpected relay reply')
        sender, original = self.pending
        if self.sensor and data != b'OK:' + original[::-1]:
            raise ValueError('incorrect lab response')
        self.listener.sendto(data, sender)
        if self.sensor:
            self.sensor.settimeout(0.5)
            received, source = self.sensor.recvfrom(129)
            if source != self.listener.getsockname() or received != data:
                raise ValueError('sensor delivery failed')
        print(f'RELAY_DATAGRAM index={turn} sent={len(original)} received={len(data)}', flush=True)
        self.pending = None
        self.turn += 1

    def exchange(self, port, command, timeout):
        # The command is the existing, timing-checked registration request.
        port.write((command+'\r').encode())
        end = time.monotonic()+timeout
        buffer = bytearray()
        lines = []
        while time.monotonic() < end:
            buffer.extend(port.read(max(1,port.in_waiting)))
            while b'\n' in buffer:
                line, _, rest = buffer.partition(b'\n')
                buffer = bytearray(rest)
                line = bytes(line).rstrip(b'\r')
                if line.startswith(b'RELAY_WAIT '):
                    turn = int(line.split()[1])
                    data = self.request(turn)
                    port.write(f'R{turn}{data.hex()}\r'.encode())
                elif line.startswith(b'RELAY_REPLY '):
                    m = re.fullmatch(rb'RELAY_REPLY ([0-7]) ([0-9a-f]{2,256})', line)
                    if not m:
                        raise ValueError('bad USB response')
                    self.accept(int(m[1]), bytes.fromhex(m[2].decode()))
                    continue  # Never log sensor data.
                elif line.startswith(b'RELAY_DONE '):
                    self.complete = line == f'RELAY_DONE matched={self.turn} result=0'.encode()
                lines.append(line)
            if buffer.endswith(b'lte> '):
                return b'\n'.join(lines)+b'\n'
        raise TimeoutError('relay session timed out')


def run(port, root, beacon, main, *, simulated):
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as listener, \
            socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sensor:
        listener.bind(('127.0.0.1', 0 if simulated else 39035))
        bridge = Bridge(listener, sensor if simulated else None)
        reply = main(port, root, beacon, True, False, 0, True, False, True,
                     message_timeout=60, exchange=bridge.exchange)
        if (not bridge.complete or bridge.pending or not bridge.turn or
                (simulated and bridge.turn != TURNS) or
                [l for l in reply.splitlines() if l.startswith(b'RRC_RELEASE ')] !=
                [b'RRC_RELEASE command=0', b'RRC_RELEASE verified=1', b'RRC_RELEASE result=0']):
            raise ValueError('relay exchange or release incomplete')
        print(f'RELAY_PASS verified={bridge.turn} released=1', flush=True)


def verify_wired(reply):
    """Validate board forwarding and release. The sensor checks the actual replies."""
    count = 0
    status = []
    for line in reply.splitlines():
        if line.startswith(b'WIRED_REPLY '):
            m = re.fullmatch(rb'WIRED_REPLY ([0-7]) sent=(\d+) received=(\d+)', line)
            if (status or not m or int(m[1]) != count or not 1 <= int(m[2]) <= LIMIT
                    or not 1 <= int(m[3]) <= 128):
                raise ValueError('invalid wired reply sequence')
            count += 1
        elif line.startswith((b'RELAY_', b'RRC_RELEASE ')):
            if line.startswith((b'RELAY_RX attempt=', b'RELAY_RETRY index=', b'RELAY_PILOT attempt=')):
                continue
            status.append(line)
    if not count or status != [f'RELAY_DONE matched={count} result=0'.encode(),
                               b'RRC_RELEASE command=0', b'RRC_RELEASE verified=1',
                               b'RRC_RELEASE result=0']:
        raise ValueError('no wired data or incomplete release')
    return count
