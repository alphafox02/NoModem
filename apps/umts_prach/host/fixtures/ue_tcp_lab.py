#!/usr/bin/env python3
"""Bounded TCP echo fixture for the isolated S31 test namespace."""
import ipaddress
import socket
import time

def exchange(conn):
    conn.settimeout(8)
    data = conn.recv(4, socket.MSG_WAITALL)
    if len(data) != 4 or conn.recv(1) != b'':
        raise ValueError("expected four bytes and client half-close")
    print("TCP received four bytes and EOF", flush=True)
    conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_CORK, 1)
    conn.sendall(data)
    conn.shutdown(socket.SHUT_WR)
    print("TCP echoed four bytes and sent FIN", flush=True)
    end = time.monotonic()+8
    while time.monotonic() < end:
        if conn.getsockopt(socket.IPPROTO_TCP, socket.TCP_INFO, 1)[0] == 7:  # TCP_CLOSE
            if conn.getsockopt(socket.SOL_SOCKET, socket.SO_ERROR):
                raise ConnectionError("connection reset")
            print("TCP clean close", flush=True)
            return
        time.sleep(.05)
    raise TimeoutError("missing final ACK")

def serve():
    with socket.socket() as s:
        s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        s.bind(('192.0.2.2',39033))
        s.listen(1)
        print("S31 lab TCP ready", flush=True)
        end = time.monotonic()+1200
        for _ in range(6):
            left = end-time.monotonic()
            if left <= 0:
                break
            s.settimeout(left)
            try:
                conn,addr = s.accept()
            except socket.timeout:
                break
            with conn:
                if ipaddress.ip_address(addr[0]) not in ipaddress.ip_network('192.168.99.0/24'):
                    continue
                print("TCP accepted lab client", flush=True)
                try:
                    exchange(conn)
                except (OSError,ValueError) as err:
                    print("TCP incomplete", err, flush=True)

if __name__ == '__main__':
    serve()
