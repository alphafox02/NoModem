#!/usr/bin/env python3
"""Isolated S31 DNS fixture. Only answer IN A for s31.test, no forwarding."""
import ipaddress
import socket
import time

QUESTION = b'\x03s31\x04test\x00\x00\x01\x00\x01'
POOL = ipaddress.ip_network('192.168.99.0/24')


def answer(data):
    if (len(data) != 12 + len(QUESTION) or data[2:12] != bytes.fromhex('01000001000000000000')
            or data[12:].lower() != QUESTION):
        return None
    return (data[:2] + bytes.fromhex('85000001000100000000') + data[12:]
            + bytes.fromhex('c00c00010001000000000004') + socket.inet_aton('192.0.2.2'))


def serve():
    deadline = time.monotonic() + 900
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as server:
        server.bind(('192.0.2.2', 53))
        print('S31 lab DNS ready', flush=True)
        for _ in range(16):
            left = deadline - time.monotonic()
            if left <= 0:
                break
            server.settimeout(left)
            try:
                data, peer = server.recvfrom(512)
            except socket.timeout:
                break
            reply = answer(data)
            if reply and ipaddress.ip_address(peer[0]) in POOL:
                server.sendto(reply, peer)
                print('s31.test A, query and reply lengths', len(data), len(reply), flush=True)


if __name__ == '__main__':
    serve()
