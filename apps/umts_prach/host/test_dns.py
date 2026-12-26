# SPDX-License-Identifier: AGPL-3.0-or-later
import ctypes as ct
from pathlib import Path
import struct
import subprocess
import tempfile
import unittest

from test_echo import checksum, Reassembly

local=bytes([192,168,99,1])
peer=bytes([192,0,2,2])
question=b'\x03s31\x04test\x00\x00\x01\x00\x01'
query=bytes.fromhex('b4e501000001000000000000')+question
answer=bytes.fromhex('b4e585000001000100000000')+question+bytes.fromhex('c00c00010001000000000004')+peer


def packet(message,reply,port=53017,server=53):
    src,dst,sport,dport=(peer,local,server,port) if reply else (local,peer,port,server)
    ip=bytearray(struct.pack('!BBHHHBBH4s4s',0x45,0,len(message)+28,111,0x4000,62,17,0,src,dst))
    ip[10:12]=struct.pack('!H',checksum(ip))
    udp=bytearray(struct.pack('!HHHH',sport,dport,len(message)+8,0)+message)
    pseudo=src+dst+bytes([0,17,0,len(udp)])+udp+bytes(len(udp)%2)
    udp[6:8]=struct.pack('!H',checksum(pseudo))
    return bytes(ip+udp)


def block(data,index):
    chunk=data[index*32:index*32+32]
    header=0x8000|(index<<3)
    li=b''
    if len(chunk)<32:
        header|=1
        li=bytes([62]) if len(chunk)==31 else bytes([len(chunk)*2+1,254])
    pdu=(struct.pack('!H',header)+li+chunk).ljust(34,b'\0')
    return ((4<<276)|(int.from_bytes(pdu,'big')<<4)).to_bytes(35,'big')


class DNS(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        tmp=tempfile.TemporaryDirectory()
        cls.addClassCleanup(tmp.cleanup)
        path=Path(tmp.name)/'dns.so'
        src=Path(__file__).resolve().parents[1]/'main/lab_echo.c'
        subprocess.run(['cc','-Wall','-Wextra','-Werror','-shared','-fPIC',str(src),'-o',str(path)],check=True)
        cls.lib=ct.CDLL(str(path))
        cls.lib.lab_dns_query.restype=cls.lib.lab_dns_reply.restype=ct.c_bool

    def test_dns_filter(self):
        sent=packet(query,False)
        received=packet(answer,True)
        self.assertTrue(self.lib.lab_dns_query(sent,54,local))
        self.assertTrue(self.lib.lab_dns_reply(received,70,local,sent))
        self.assertFalse(self.lib.lab_dns_reply(received,69,local,sent))
        for wrong in [packet(answer,True,53018),packet(answer,True,server=54),
                      packet(answer.replace(b'test',b'fake'),True),
                      packet(b'XX'+answer[2:],True),
                      packet(answer[:2]+b'\x87'+answer[3:],True),received[:-1]+b'X']:
            self.assertFalse(self.lib.lab_dns_reply(wrong,len(wrong),local,sent))
        for wrong in [packet(query.replace(b'test',b'fake'),False),packet(query,False,server=54)]:
            self.assertFalse(self.lib.lab_dns_query(wrong,54,local))

    def test_dynamic_length(self):
        for size in range(28,157):
            data=bytearray(range(size))
            data[:4]=bytes([69,0,0,size])
            for reverse in (False,True):
                length=ct.c_uint()
                state=Reassembly()
                indices=list(range(size//32+1))
                if reverse: indices.reverse()
                for pos,index in enumerate(indices):
                    tb=block(data,index)
                    result=self.lib.lab_ip_collect(ct.byref(state),ct.byref(length),0,tb)
                    self.assertEqual(result,int(pos==len(indices)-1))
                self.assertEqual(length.value,size)
                self.assertEqual(bytes(state.ip[:size]),data)

    def test_inconsistent_length(self):
        bad=bytearray(packet(answer,True))
        bad[3]=69
        length=ct.c_uint()
        state=Reassembly()
        for index,expected in [(1,0),(2,0),(0,-1)]:
            self.assertEqual(self.lib.lab_ip_collect(ct.byref(state),ct.byref(length),0,block(bad,index)),expected)
