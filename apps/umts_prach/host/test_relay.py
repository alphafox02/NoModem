# SPDX-License-Identifier: AGPL-3.0-or-later
import ctypes as ct
from pathlib import Path
import socket
import subprocess
import tempfile
import unittest

import relay
from test_dns import packet, local, block, Reassembly


class Serial:
    def __init__(self):
        self.rx = bytearray()
        self.turn = 0

    @property
    def in_waiting(self):
        return min(7, len(self.rx))

    def read(self, count):
        chunk = bytes(self.rx[:count])
        del self.rx[:count]
        return chunk

    def write(self, data):
        if data == b'request2560 100000 9\r':
            self.rx.extend(b'RELAY_WAIT 0\r\n')
            return
        self.assert_packet(data)
        reply = b'OK:' + relay.sensor_message(self.turn)[::-1]
        self.rx.extend(f'RELAY_REPLY {self.turn} {reply.hex()}\r\n'.encode())
        self.turn += 1
        if self.turn < relay.TURNS:
            self.rx.extend(f'RELAY_WAIT {self.turn}\n'.encode())
        else:
            self.rx.extend(b'RELAY_DONE matched=8 result=0\nlte> ')

    def assert_packet(self,data):
        expected = f'R{self.turn}{relay.sensor_message(self.turn).hex()}\r'.encode()
        if data != expected:
            raise ValueError('unexpected sensor data')


class RelayTest(unittest.TestCase):
    def udp(self):
        sock=socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.addCleanup(sock.close)
        sock.bind(('127.0.0.1',0))
        sock.settimeout(1)
        return sock

    def test_fragmented_serial(self):
        bridge=relay.Bridge(self.udp(), self.udp())
        log=bridge.exchange(Serial(), 'request2560 100000 9', 3)
        self.assertTrue(bridge.complete)
        self.assertEqual(bridge.turn,8)
        self.assertNotIn(b'RELAY_REPLY',log)

    def test_sender_and_boundaries(self):
        board,first,second=self.udp(),self.udp(),self.udp()
        link=relay.Bridge(board)
        for data in (b'',bytes(53),b'\xff'):
            first.sendto(data,board.getsockname())
        self.assertEqual(link.request(0),b'\xff')
        second.sendto(bytes(52),board.getsockname())
        with self.assertRaises(ValueError): link.request(1)
        with self.assertRaises(ValueError): link.accept(1,b'stale')
        with self.assertRaises(ValueError): link.accept(0,bytes(129))
        link.accept(0,b'first')
        self.assertEqual(first.recv(128),b'first')
        with self.assertRaises(ValueError): link.accept(0,b'again')
        self.assertEqual(link.request(1),bytes(52))
        link.accept(1,b'second')
        self.assertEqual(second.recv(128),b'second')

    def test_ip_return(self):
        with tempfile.TemporaryDirectory() as tmp:
            src=Path(__file__).resolve().parents[1]/'main/lab_echo.c'
            libpath=Path(tmp)/'echo.so'
            subprocess.run(['cc','-Wall','-Wextra','-Werror','-shared','-fPIC',str(src),'-o',str(libpath)],check=True)
            lib=ct.CDLL(str(libpath))
            lib.lab_udp_from_peer.restype=ct.c_bool
            for n in range(1,129):
                ip=packet(bytes(range(n)),True,39032,39031)
                length=ct.c_uint()
                rx=Reassembly()
                for i in range(len(ip)//32+1):
                    complete=lib.lab_ip_collect(ct.byref(rx),ct.byref(length),0,block(ip,i))
                    self.assertEqual(complete,int(i==len(ip)//32))
                self.assertTrue(lib.lab_udp_from_peer(ct.byref(rx),length,local))
                self.assertEqual(length.value,n+28)
                bad=ip[:-1]+bytes([ip[-1]^1])
                self.assertFalse(lib.lab_udp_from_peer(bad,len(bad),local))
            for bad in (packet(b'x',True,39031,39032),packet(b'x',False,39032,39031),
                        packet(b'',True,39032,39031),packet(bytes(129),True,39032,39031)):
                self.assertFalse(lib.lab_udp_from_peer(bad,len(bad),local))
