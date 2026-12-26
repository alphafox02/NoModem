#!/usr/bin/env python3
"""Bounded UDP echo for the isolated NoModem 3G application test."""
import ipaddress
import socket
import time

network = ipaddress.ip_network('192.168.99.0/24')


def serve():
    deadline = time.monotonic() + 900
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as server:
        server.bind(('192.0.2.2', 39031))
        print('UDP segment test ready', flush=True)
        for _ in range(32):
            left = deadline - time.monotonic()
            if left <= 0:
                break
            server.settimeout(left)
            try:
                data, addr = server.recvfrom(129)
            except socket.timeout:
                break
            if (ipaddress.ip_address(addr[0]) in network and addr[1] == 39032
                    and len(data) in (12, 32, 64, 128)):
                server.sendto(data, addr)
                print('UDP echo', addr, len(data), flush=True)


if __name__ == '__main__':
    serve()
