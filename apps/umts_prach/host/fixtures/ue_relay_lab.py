#!/usr/bin/env python3
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Bounded sensor reply service for the isolated s31-echo test namespace."""
import ipaddress
import socket
import time


def serve():
    network = ipaddress.ip_network('192.168.99.0/24')
    deadline = time.monotonic() + 1200
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as server:
        server.bind(('192.0.2.2', 39031))
        print('S31 UDP relay fixture ready', flush=True)
        for i in range(64):
            left = deadline - time.monotonic()
            if left <= 0:
                break
            server.settimeout(left)
            try:
                data, source = server.recvfrom(53)
            except socket.timeout:
                break
            if (source[1] != 39032 or ipaddress.ip_address(source[0]) not in network
                    or not 1 <= len(data) <= 52):
                continue
            reply = b'OK:' + data[::-1]
            server.sendto(reply, source)
            print('Datagram', i+1, 'received', len(data), 'replied', len(reply), flush=True)


if __name__ == '__main__':
    serve()
