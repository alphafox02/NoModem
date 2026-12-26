# SPDX-License-Identifier: AGPL-3.0-or-later
import ctypes as ct
from pathlib import Path
import struct
import subprocess
import tempfile
import unittest


class Echo(ct.Structure):
    _fields_=[('local',ct.c_ubyte*4),('token',ct.c_uint32),('rb5_status',ct.c_bool),('sn',ct.c_uint16)]


def checksum(data):
    value=sum(struct.unpack('!%dH'%(len(data)//2),data))
    return (~(value%65535)) & 65535


class EchoTest(unittest.TestCase):
    def test_rb5(self):
        with tempfile.TemporaryDirectory() as tmp:
            path=Path(tmp)/'echo.so'
            src=Path(__file__).resolve().parents[1]/'main/lab_echo.c'
            subprocess.run(['cc','-Wall','-Wextra','-Werror','-shared','-fPIC',str(src),'-o',str(path)],check=True)
            lib=ct.CDLL(str(path))
            lib.lab_echo_reply.restype=ct.c_bool
            ctx=Echo((192,168,99,1),0x015a42ee)
            buf=(ct.c_ubyte*48)()
            lib.lab_echo_request(ct.byref(ctx),buf)
            air=int.from_bytes(buf,'big')
            self.assertEqual((air>>380,air&15),(4,0))
            am=((air>>4)&((1<<376)-1)).to_bytes(47,'big')
            self.assertEqual(am[:4],bytes.fromhex('800539fe'))
            ip,icmp=am[4:24],am[24:32]
            self.assertEqual(checksum(ip),65535)
            self.assertEqual(checksum(icmp),65535)
            self.assertEqual(ip[12:],bytes([192,168,99,1,192,0,2,2]))
            self.assertEqual(icmp[4:],struct.pack('!I',ctx.token))
            reply=bytearray(ip[:12]+ip[16:]+ip[12:16]+icmp)
            reply[8]=63
            reply[10:12]=bytes(2)
            reply[10:12]=struct.pack('!H',checksum(reply[:20]))
            reply[20:24]=bytes(4)
            reply[22:24]=struct.pack('!H',checksum(reply[20:]))
            pdu=bytes.fromhex('800139fe')+reply+bytes(2)
            dl=((4<<276)|(int.from_bytes(pdu,'big')<<4)).to_bytes(35,'big')
            self.assertTrue(lib.lab_echo_reply(ct.byref(ctx),dl))
            # The poll and LI padding/status flags may differ. Corrupt
            # every other RB, AM, and packet bit independently.
            for bit in range(260):
                if bit in (17,34):
                    continue
                corrupt=bytearray(dl)
                corrupt[bit//8]^=128>>(bit%8)
                self.assertFalse(lib.lab_echo_reply(ct.byref(ctx),bytes(corrupt)))
            ctx.token+=1
            self.assertFalse(lib.lab_echo_reply(ct.byref(ctx),dl))

            # Reject stale SN even if the IP contents match perfectly.
            ctx.token-=1
            for sn in range(1,10):
                ctx.sn=sn
                self.assertFalse(lib.lab_echo_reply(ct.byref(ctx),dl))
                lib.lab_echo_request(ct.byref(ctx),buf)
                am=((int.from_bytes(buf,'big')>>4)&((1<<376)-1)).to_bytes(47,'big')
                self.assertEqual(am[:4],struct.pack('!HBB',0x8005|(sn<<3),57,252))
                self.assertEqual(am[32:],struct.pack('!BH',2,sn<<4)+bytes(12))
                pdu=struct.pack('!H',0x8001|(sn<<3))+pdu[2:]
                dl=((4<<276)|(int.from_bytes(pdu,'big')<<4)).to_bytes(35,'big')
                self.assertTrue(lib.lab_echo_reply(ct.byref(ctx),dl))
            for signalling,next_sn,header in [(True,2,'202002'),(False,10,'40200a')]:
                lib.lab_echo_status(signalling,next_sn,buf)
                self.assertEqual(bytes(buf),bytes.fromhex(header)+bytes(45))

    def test_wired_udp_peer(self):
        # Both packets have valid checksums. Only the configured lab peer
        # is permitted, even when the other endpoint uses the same port.
        src = Path(__file__).resolve().parents[1]/'main/lab_echo.c'
        with tempfile.TemporaryDirectory() as tmp:
            for tunnel in (0, 1):
                libpath = Path(tmp)/f'peer{tunnel}.so'
                subprocess.run(['cc', '-Wall', '-Wextra', '-Werror', '-shared', '-fPIC',
                                '-DUMTS_WIRED_RELAY=1', f'-DCONFIG_UMTS_WIRED_TUNNEL_PEER={tunnel}',
                                str(src), '-o', str(libpath)], check=True)
                lib = ct.CDLL(str(libpath))
                lib.lab_udp_ipv4.restype = ct.c_bool
                local = bytes([192, 168, 99, 1])
                for host in (1, 2):
                    peer = bytes([192, 0, 2, host])
                    ip = bytearray(struct.pack('!BBHHHBBH4s4s', 0x45, 0, 30, 123, 0x4000,
                                               62, 17, 0, peer, local))
                    ip[10:12] = struct.pack('!H', checksum(ip))
                    udp = bytearray(struct.pack('!HHHH', 39031, 39032, 10, 0) + b'OK')
                    udp[6:8] = struct.pack('!H', checksum(peer+local+bytes([0, 17, 0, 10])+udp))
                    self.assertEqual(lib.lab_udp_ipv4(bytes(ip+udp), 30, local, b'OK', True),
                                     host == 2-tunnel)

    def test_udp(self):
        with tempfile.TemporaryDirectory() as tmp:
            path=Path(tmp)/'udp.so'
            src=Path(__file__).resolve().parents[1]/'main/lab_echo.c'
            subprocess.run(['cc','-Wall','-Wextra','-Werror','-shared','-fPIC',str(src),'-o',str(path)],check=True)
            lib=ct.CDLL(str(path))
            lib.lab_udp_ipv4.restype=lib.lab_udp_segment.restype=ct.c_bool
            local=bytes([192,168,99,1])
            peer=bytes([192,0,2,2])
            data=bytes([0x37,0xf1])
            for reply in [False,True]:
                src,dst,sport,dport=(peer,local,39031,39032) if reply else (local,peer,39032,39031)
                ip=bytearray(struct.pack('!BBHHHBBH4s4s',0x45,0,30,123,0x4000,62,17,0,src,dst))
                ip[10:12]=struct.pack('!H',checksum(ip))
                udp=bytearray(struct.pack('!HHHH',sport,dport,10,0)+data)
                udp[6:8]=struct.pack('!H',checksum(src+dst+bytes([0,17,0,10])+udp))
                packet=bytes(ip+udp)
                self.assertTrue(lib.lab_udp_ipv4(packet,30,local,data,reply))
                self.assertFalse(lib.lab_udp_ipv4(packet,30,local,data,not reply))
                self.assertFalse(lib.lab_udp_ipv4(packet,30,local,b'XX',reply))
                for bit in range(240):
                    bad=bytearray(packet)
                    bad[bit//8]^=128>>(bit%8)
                    self.assertFalse(lib.lab_udp_ipv4(bytes(bad),30,local,data,reply))
                if not reply:
                    buf=(ct.c_ubyte*48)()
                    self.assertTrue(lib.lab_udp_segment(packet,30,0,0,buf))
                    self.assertEqual(int.from_bytes(buf,'big'),(4<<380)|
                                     (int.from_bytes(bytes.fromhex('80053dfe')+packet,'big')<<108))
                else:
                    tb=((4<<276)|(int.from_bytes(bytes.fromhex('80013dfe')+packet,'big')<<4)).to_bytes(35,'big')
                    state=Reassembly()
                    self.assertEqual(lib.lab_udp_collect(ct.byref(state),30,0,tb),1)
                    self.assertEqual(bytes(state.ip)[:30],packet)
                    self.assertEqual(lib.lab_udp_collect(ct.byref(state),30,0,b'\x20'+tb[1:]),0)

    def test_udp_lengths(self):
        with tempfile.TemporaryDirectory() as tmp:
            path=Path(tmp)/'lengths.so'
            src=Path(__file__).resolve().parents[1]/'main/lab_echo.c'
            subprocess.run(['cc','-Wall','-Wextra','-Werror','-shared','-fPIC',str(src),'-o',str(path)],check=True)
            lib=ct.CDLL(str(path))
            lib.lab_udp_ipv4.restype=ct.c_bool
            local=bytes([192,168,99,1])
            peer=bytes([192,0,2,2])
            for n in range(2,129):
                data=bytes(range(n))
                ip=bytearray(struct.pack('!BBHHHBBH4s4s',0x45,0,n+28,123,0x4000,62,17,0,peer,local))
                ip[10:12]=struct.pack('!H',checksum(ip))
                udp=bytearray(struct.pack('!HHHH',39031,39032,n+8,0)+data)
                pseudo=peer+local+bytes([0,17,0,n+8])+udp+bytes(n%2)
                udp[6:8]=struct.pack('!H',checksum(pseudo))
                packet=bytes(ip+udp)
                self.assertTrue(lib.lab_udp_ipv4(packet,len(packet),local,data,True))
                self.assertFalse(lib.lab_udp_ipv4(packet,len(packet)-1,local,data,True))
                udp[-1]^=1
                self.assertFalse(lib.lab_udp_ipv4(bytes(ip+udp),len(packet),local,bytes(udp[8:]),True))

    def test_segmentation(self):
        with tempfile.TemporaryDirectory() as tmp:
            path=Path(tmp)/'segment.so'
            src=Path(__file__).resolve().parents[1]/'main/lab_echo.c'
            subprocess.run(['cc','-Wall','-Wextra','-Werror','-shared','-fPIC',str(src),'-o',str(path)],check=True)
            lib=ct.CDLL(str(path))
            lib.lab_udp_segment.restype=ct.c_bool
            buf=(ct.c_ubyte*48)()
            for size in range(28,157):
                data=bytes(range(size))
                first=4095
                # Compare every uplink block including exact fills and wrap.
                for index in range(size//45+1):
                    self.assertTrue(lib.lab_udp_segment(data,size,first,index,buf))
                    chunk=data[index*45:index*45+45]
                    header=0x8000|(((first+index)%4096)<<3)
                    li=b''
                    if len(chunk)<45:
                        header|=5
                        li=bytes([88]) if len(chunk)==44 else bytes([len(chunk)*2+1,254])
                    am=(struct.pack('!H',header)+li+chunk).ljust(47,b'\0')
                    self.assertEqual(int.from_bytes(buf,'big'),(4<<380)|(int.from_bytes(am,'big')<<4))
                self.assertFalse(lib.lab_udp_segment(data,size,first,size//45+1,buf))
                # Generate downlink in reverse order. Duplicates cannot fill gaps.
                state=Reassembly()
                for index in reversed(range(size//32+1)):
                    chunk=data[index*32:index*32+32]
                    header=0x8004|(((first+index)%4096)<<3)
                    li=b''
                    if len(chunk)<32:
                        header|=1
                        li=bytes([62]) if len(chunk)==31 else bytes([len(chunk)*2+1,254])
                    am=(struct.pack('!H',header)+li+chunk).ljust(34,b'\0')
                    tb=((4<<276)|(int.from_bytes(am,'big')<<4)).to_bytes(35,'big')
                    if index==size//32:
                        bad_li=bytearray(tb)
                        bad_li[3]^=128
                        self.assertEqual(lib.lab_udp_collect(ct.byref(state),size,first,bytes(bad_li)),-1)
                        self.assertEqual(state.seen,0)
                    for _ in range(2):
                        self.assertEqual(lib.lab_udp_collect(ct.byref(state),size,first,tb),int(index==0))
                self.assertEqual(bytes(state.ip)[:size],data)
                conflict=bytearray(tb)
                conflict[8]^=1
                self.assertEqual(lib.lab_udp_collect(ct.byref(state),size,first,bytes(conflict)),-1)


class Reassembly(ct.Structure):
    _fields_=[('ip',ct.c_ubyte*156),('seen',ct.c_uint)]
