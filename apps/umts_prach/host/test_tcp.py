# SPDX-License-Identifier: AGPL-3.0-or-later
"""TCP fixture packet checks and AM boundaries without the radio."""
import ctypes as ct
from pathlib import Path
import struct
import subprocess
import tempfile
import unittest
from test_echo import checksum
from test_dns import local,peer


def segment(data=b"", reply=True, port=39033, flags=16):
    src,dst,sport,dport=(peer,local,port,39034) if reply else (local,peer,39034,port)
    ip=bytearray(struct.pack('!BBHHHBBH4s4s',0x45,0,40+len(data),1,0x4000,62,6,0,src,dst))
    ip[10:12]=struct.pack('!H',checksum(ip))
    tcp=bytearray(struct.pack('!HHIIBBHHH',sport,dport,32,42,80,flags,100,0,0)+data)
    pseudo=src+dst+bytes([0,6,0,len(tcp)])+tcp+bytes(len(tcp)%2)
    tcp[16:18]=struct.pack('!H',checksum(pseudo))
    return bytes(ip+tcp)


def pdu(sn,data,li=b''):
    body=struct.pack('!H',0x8000|((sn&4095)<<3)|bool(li))+li+data
    assert len(body)<=34
    return ((4<<276)|(int.from_bytes(body.ljust(34,b'\0'),'big')<<4)).to_bytes(35,'big')


class Stream(ct.Structure):
    _fields_=[('ip',ct.c_uint8*156),('length',ct.c_uint),('next',ct.c_uint)]


class TCP(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        tmp=tempfile.TemporaryDirectory()
        cls.addClassCleanup(tmp.cleanup)
        src=Path(__file__).resolve().parents[1]/'main/lab_echo.c'
        lib=Path(tmp.name)/'stream.so'
        subprocess.run(['cc','-Wall','-Wextra','-Werror','-shared','-fPIC',str(src),'-o',str(lib)],check=True)
        cls.lib=ct.CDLL(str(lib))
        cls.lib.lab_tcp_ipv4.restype=ct.c_bool

    def setUp(self):
        self.state=Stream()
        self.got=[]
        self.callback=ct.CFUNCTYPE(ct.c_int,ct.c_void_p,ct.c_uint)(
            lambda ptr,n: self.got.append(ct.string_at(ptr,n)) or 0)

    def push(self,tb):
        return self.lib.lab_stream_input(ct.byref(self.state),tb,self.callback)

    def test_ack_and_data_share_pdu(self):
        ack=segment()
        echo=segment(b'test',flags=25)
        self.state.next=4095
        first=pdu(4095,ack[:32])
        self.assertEqual(self.push(first),0)
        self.assertEqual(self.push(first),0)
        self.assertEqual(self.push(pdu(0,ack[32:]+echo[:23],bytes([16]))),1)
        self.assertEqual(self.push(pdu(1,echo[23:],bytes([43,254]))),1)
        self.assertEqual(self.got,[ack,echo])
        self.assertEqual(self.state.next,2)

    def test_terminal_zero_li(self):
        data=segment(bytes(24))
        for i in range(2):
            self.assertEqual(self.push(pdu(i,data[i*32:i*32+32])),0)
        self.assertEqual(self.push(pdu(2,b'',bytes([1,254]))),1)
        self.assertEqual(self.got,[data])

    def test_gap_and_corruption(self):
        self.assertEqual(self.push(bytes(35)),0)
        self.assertLess(self.push(pdu(1,bytes(32))),0)
        self.assertEqual(self.state.next,0)
        for li in [b'\xff\xfe',b'\x01\x04',b'\x11\xfe']:
            self.assertLess(self.push(pdu(0,b'',li)),0)
        self.assertEqual(self.got,[])

    def test_headers(self):
        for reply in (True,False):
            for n in [0,1,4,116]:
                ip=segment(bytes(n),reply)
                def valid(packet):
                    return self.lib.lab_tcp_ipv4(packet,len(packet),local,reply)
                self.assertTrue(valid(ip))
                self.assertFalse(valid(segment(bytes(n),not reply)))
                self.assertFalse(valid(segment(bytes(n),reply,39035)))
                self.assertFalse(valid(ip[:-1]+bytes([ip[-1]^1])))
                self.assertFalse(valid(ip[:9]+b'\x11'+ip[10:]))
                self.assertFalse(valid(ip[:32]+b'\x00'+ip[33:]))
