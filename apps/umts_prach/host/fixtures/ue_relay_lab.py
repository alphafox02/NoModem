#!/usr/bin/env python3
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Bounded sensor reply service for the isolated UMTS lab."""
import argparse
import ipaddress
import socket
import time


def serve(host_tunnel=False):
    network = ipaddress.ip_network('192.168.99.0/24')
    deadline = time.monotonic() + 1200
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as server:
        if host_tunnel:
            server.setsockopt(socket.SOL_SOCKET, socket.SO_BINDTODEVICE, b'sgsntun')
        server.bind(('192.0.2.1' if host_tunnel else '192.0.2.2', 39031))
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
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--host-tunnel', action='store_true',
                        help='Bind only to sgsntun and 192.0.2.1 on the isolated lab host')
    serve(parser.parse_args().host_tunnel)
