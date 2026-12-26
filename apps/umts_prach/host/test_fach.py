# SPDX-License-Identifier: AGPL-3.0-or-later
"""Synthetic physical-channel and UM framing tests, without radio hardware."""
import ctypes as ct
from pathlib import Path
import subprocess
import tempfile
import unittest
import numpy as np
import fach


class Page(ct.Structure):
    _fields_=[('words',ct.POINTER(ct.c_uint32)),('first',ct.c_uint32)]


class DchFrame(ct.Structure):
    _fields_=[('first',ct.c_uint),('tfci1',ct.c_uint),('tfci0',ct.c_uint),
              ('pilot',ct.c_uint),('soft',ct.c_int32*900)]


class Status(ct.Structure):
    _fields_=[(field,ct.c_uint) for field in ('crc_count','directed','ack','data','other')]


class Bearer(ct.Structure):
    _fields_=[(field,ct.c_uint) for field in ('crc_count','ack','srb3','segments','bytes',
                                             'complete','invalid')]+[('sdu',ct.c_uint8*512)]


class Setup(ct.Structure):
    _fields_=[('pdu',ct.c_uint8*58),('u_rnti',ct.c_uint32),('c_rnti',ct.c_uint16),
              ('transaction',ct.c_uint),('frame',ct.c_uint),('crc_count',ct.c_uint)]


def fixture():
    # Release-3 prefix with a synthetic identity and variable test identifiers.
    # Dummy tail tests transport and reassembly only. For a full ASN.1 check
    # use verify_setup.c against a real lab response.
    prefix='00110001100000000001001'+''.join(f'{i%10:04b}' for i in range(15))
    prefix+='10'+f'{0x55667788:032b}{0x3456:016b}'+'01'
    msg=int(prefix.ljust(464,'0'),2).to_bytes(58,'big')
    return msg,b'\x40\xff\xf8'+msg[:42],b'\x40\x01\x21\xfe'+msg[42:]+bytes(25)


def waveform(tb,corrupt=False):
    bits=np.unpackbits(np.frombuffer(tb,dtype=np.uint8)).tolist()
    crc=0
    for v in bits:
        crc=((crc<<1)&4095)^(0x80f if v^(crc>>11) else 0)
    crc^=int(corrupt)
    bits+=[(crc>>i)&1 for i in range(12)]+[0]*8
    state=0
    repeat=1
    coded=[]
    for v in bits:
        state=(state>>1)|(v<<8)
        for g in (0o561,0o753):
            bit=(state&g).bit_count()&1
            repeat-=640
            if repeat<=0:
                coded.append(bit)
                repeat+=1520
            coded.append(bit)
    data=np.array(coded).reshape(36,30)[:,fach.PERM].T.reshape(15,72)
    tfci=np.array([(0x2aaad555>>(i%32))&1 for i in range(120)]).reshape(15,8)
    pair=(1-2*np.c_[tfci,data]).reshape(-1,2)
    symbols=pair[:,0]+1j*pair[:,1]
    chips=np.repeat(symbols,64)*np.tile(np.repeat([1,-1,1,-1],16),600)
    return (11+11j+5*chips)*fach.code


class Receiver(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        src=Path(__file__).resolve().parents[3]/'components/common/umts_prach'
        with tempfile.TemporaryDirectory() as tmp:
            so=Path(tmp)/'fach.so'
            subprocess.run(['cc','-std=c11','-Wall','-Wextra','-Werror','-O2',
                            '-fPIC','-shared','-I'+str(src/'include'),str(src/'fach.c'),
                            '-o',str(so)],check=True)
            library=ct.CDLL(str(so))
            cls.pilots=library.fach_dch_pilots
            cls.pilots.argtypes=[ct.POINTER(Page),ct.c_uint,ct.c_uint,ct.c_void_p,ct.c_uint,ct.c_uint,ct.POINTER(ct.c_uint)]
            cls.dch=library.fach_dch_demod
            cls.dch.argtypes=[ct.POINTER(Page),ct.c_uint,ct.c_uint,ct.c_void_p,
                              ct.c_uint,ct.POINTER(DchFrame),ct.c_uint]
            cls.fn=library.fach_receive
            cls.observe=library.fach_packet_status
            cls.observe.argtypes=[ct.POINTER(Page),ct.c_uint,ct.c_uint,ct.c_void_p,
                                  ct.c_uint16,ct.POINTER(Status)]
            cls.after=library.fach_observe_after_reply
            cls.after.argtypes=cls.observe.argtypes[:-1]+[ct.c_void_p]
            cls.security=library.fach_security_pair
            cls.security.argtypes=cls.after.argtypes+[ct.c_void_p]
            cls.accept=library.fach_attach_pair
            cls.accept.argtypes=cls.security.argtypes
            cls.final=library.fach_attach_ack
            cls.final.argtypes=cls.observe.argtypes
            cls.bearer=library.fach_bearer_setup
            cls.bearer.argtypes=cls.after.argtypes
            cls.post=library.fach_observe_after_complete
            cls.post.argtypes=cls.after.argtypes
            cls.pair=library.fach_packet_pair
            cls.pair.argtypes=cls.observe.argtypes[:-1]+[ct.c_void_p,ct.POINTER(Status)]
            cls.fn.argtypes=[ct.POINTER(Page),ct.c_uint,ct.c_uint,ct.c_void_p,ct.POINTER(Setup)]

    def receive(self,a,b,corrupt=False,crnti=None,pair=False,after=False):
        pages=(Page*23)()
        raw=np.zeros(380000,dtype=np.uint32)
        for j,tb in enumerate((a,b)):
            chips=waveform(tb,corrupt and j==1)
            eq=chips.reshape(-1,256)*fach.code.conj().reshape(-1,256)
            _,soft=fach.soft(eq)
            block,valid,_=fach.decode(soft)
            self.assertEqual(valid,not (corrupt and j==1))
            self.assertEqual(tb,block)
            samples=chips[np.minimum(38399,(np.arange(160000)*6+12)//25)]
            idx=24000+j*160000
            raw[idx:idx+160000]=((samples.real.astype(np.int32)&255)<<12)|((samples.imag.astype(np.int32)&255)<<2)
        for i,p in enumerate(pages):
            p.first=i*16300
            p.words=raw[p.first:].ctypes.data_as(ct.POINTER(ct.c_uint32))
        if after=='bearer':
            r=Bearer()
            rc=self.bearer(pages,len(pages),23967,ct.create_string_buffer(120000),
                           crnti,ct.byref(r))
            return rc,bytes(r.sdu[:r.bytes]),r.ack
        if after=='final':
            status=Status()
            return self.final(pages,len(pages),23967,ct.create_string_buffer(120000),
                              crnti,ct.byref(status))
        if after in ('security','accept'):
            counters=(ct.c_uint*4)()
            result=(ct.c_uint8*45)(*([0xa5]*45))
            observe=self.security if after=='security' else self.accept
            rc=observe(pages,len(pages),23967,ct.create_string_buffer(120000),
                             crnti,counters,result)
            return rc,bytes(result)
        if after=='complete':
            counters=(ct.c_uint*3)()
            self.assertEqual(self.post(pages,len(pages),23967,ct.create_string_buffer(120000),
                                       crnti,counters),0)
            return tuple(counters)
        if after:
            counters=(ct.c_uint*4)()
            rc=self.after(pages,len(pages),23967,ct.create_string_buffer(120000),crnti,counters)
            self.assertEqual(rc,0)
            return tuple(counters)
        if pair:
            result=(ct.c_uint8*45)(*([0xa5]*45))
            rc=self.pair(pages,len(pages),23967,ct.create_string_buffer(120000),crnti,result,None)
            return rc,bytes(result)
        if crnti is not None:
            result=Status()
            rc=self.observe(pages,len(pages),23967,ct.create_string_buffer(120000),
                            crnti,ct.byref(result))
            return rc,result
        result=Setup()
        rc=self.fn(pages,len(pages),23967,ct.create_string_buffer(120000),ct.byref(result))
        return rc,result

    def test_packet_status(self):
        prefix=bytes.fromhex('d34562')
        ack=prefix+bytes.fromhex('020020')+bytes(39)
        partial=prefix+bytes.fromhex('020010')+bytes(39)
        data=prefix+bytes.fromhex('8000')+bytes(40)
        rc,s=self.receive(data,ack,crnti=0x3456)
        self.assertEqual((rc,s.crc_count,s.directed,s.ack,s.data,s.other),(1,2,2,1,1,0))
        for a,b,corrupt,ue in [(data,partial,False,0x3456),(data,ack,True,0x3456),
                               (data,ack,False,0x3457),(partial,ack[:2]+b'\x61'+ack[3:],False,0x3456),
                               (data,prefix+bytes.fromhex('030020')+bytes(39),False,0x3456)]:
            self.assertEqual(self.receive(a,b,corrupt,ue)[0],0)

    def test_attach_transport(self):
        ack=bytes.fromhex('d34561020010')+bytes(39)
        msg=bytes.fromhex('d34562800d35fe')+bytes(38)
        for a,b in [(ack,msg),(msg,ack)]:
            self.assertEqual(self.receive(a,b,crnti=0x3456,after='accept'),(1,msg))
            self.assertEqual(self.receive(a,b,True,0x3456,after='accept'),(0,bytes(45)))
        old=msg[:4]+bytes([5])+msg[5:]
        self.assertEqual(self.receive(old,ack,crnti=0x3456,after='accept'),(0,bytes(45)))
        final=bytes.fromhex('d34562020040')+bytes(39)
        self.assertEqual(self.receive(ack,final,crnti=0x3456,after='final'),1)
        self.assertEqual(self.receive(ack,final,True,0x3456,after='final'),0)
        self.assertEqual(self.receive(ack,final,crnti=0x3457,after='final'),0)

    def test_security_transport(self):
        ack=bytes.fromhex('d34562020030')+bytes(39)
        msg=bytes.fromhex('d3456180051ffe 800000000404000180014000000010')+bytes(23)
        for a,b in [(ack,msg),(msg,ack)]:
            # This checks the CRC and framing gates. The mock MAC is invalid.
            self.assertEqual(self.receive(a,b,crnti=0x3456,after='security'),(1,msg))
            self.assertEqual(self.receive(a,b,True,0x3456,after='security'),(0,bytes(45)))
        for a,b in [(ack,ack),(msg,msg),(ack[:5]+b'\x20'+ack[6:],msg)]:
            self.assertEqual(self.receive(a,b,crnti=0x3456,after='security'),(0,bytes(45)))
        ack2=bytes.fromhex('d34561020010')+bytes(39)
        data=bytes.fromhex('d3456280')+bytes(41)
        self.assertEqual(self.receive(data,ack2,crnti=0x3456,after='complete'),(2,1,1))
        self.assertEqual(self.receive(data,ack2,crnti=0x3466,after='complete'),(2,0,0))

    def test_security_repeat(self):
        # One 92 ms capture and a 60 ms capture starting 200 ms later.
        # The two use a common clock. A synthetic candidate only exercises
        # framing, the separate integrity check is still required.
        ack=bytes.fromhex('d34562020030')+bytes(39)
        msg=bytes.fromhex('d3456180051ffe 800000000404000180014000000010')+bytes(23)
        self.check_repeat(self.security,3,ack,msg,accept=False)

    def test_attach_repeat(self):
        ack=bytes.fromhex('d34561020010')+bytes(39)
        msg=bytes.fromhex('d34562800d35fe')+bytes(38)
        for drift in (-12,12):
            with self.subTest(drift=drift):
                self.check_repeat(self.accept,2,ack,msg,accept=True,offset=drift)

    def check_repeat(self,decode,index,ack,msg,*,accept,offset=12):
        pages=(Page*152)()
        raw=np.zeros(260*16000,dtype=np.uint32)
        for j,p in enumerate(pages):
            p.first=(j if j<92 else j+108)*16000
            p.words=raw[p.first:].ctypes.data_as(ct.POINTER(ct.c_uint32))

        def put(frame,tb,drift=0,bad=False):
            chips=waveform(tb,bad)
            x=chips[np.minimum(38399,(np.arange(160000)*6+12)//25)]
            start=121000+frame*160000+drift
            raw[start:start+160000]=((x.real.astype(np.int32)&255)<<12)|((x.imag.astype(np.int32)&255)<<2)

        def read():
            counters=(ct.c_uint*4)()
            out=(ct.c_uint8*45)(*([0xa5]*45))
            rc=decode(pages,len(pages),120996,ct.create_string_buffer(120000),
                      0x3456,counters,out)
            return rc,counters[index],bytes(out)

        put(1,ack)
        put(2,msg,bad=True)
        self.assertEqual(read(),(0,0,bytes(45)))
        put(23,msg,drift=offset)
        self.assertEqual(read(),(1,1,msg))
        put(2,msg)
        self.assertEqual(read(),(1,2,msg))
        poll=bytearray(msg)
        poll[4]^=4
        put(23,bytes(poll),drift=offset)
        # SRB3 keeps the first transport block, SRB2 keeps the last.
        self.assertEqual(read(),(1,2,msg if accept else bytes(poll)))
        other=bytearray(msg)
        other[12]^=16
        put(23,bytes(other),drift=offset)
        # SRB3 counts received data, SRB2 counts accepted candidates.
        self.assertEqual(read(),(0,2 if accept else 1,bytes(45)))
        put(1,ack,bad=True)
        put(23,msg,drift=offset)
        self.assertEqual(read(),(0,2,bytes(45)))

    def test_post_reply(self):
        # Release 3 OpenBTS ASN encoder, synthetic zero fields, no valid MAC-I.
        ack=bytes.fromhex('d34562020030')+bytes(39)
        msg=bytes.fromhex('d3456180051ffe 800000000404000180014000000010')+bytes(23)
        for i in range(4):
            data=bytearray(msg)
            data[12]|=i>>1
            data[13]|=(i&1)<<7
            self.assertEqual(self.receive(ack,bytes(data),crnti=0x3456,after=True),(2,1,1,1))
        self.assertEqual(self.receive(ack,msg,True,0x3456,after=True),(1,1,0,0))
        self.assertEqual(self.receive(ack,msg,crnti=0x3457,after=True),(2,0,0,0))
        for index in (3,4,5,6,7,11,12,17,21):
            data=bytearray(msg)
            data[index]^=0x80 if index in (7,12) else 0x40 if index==17 else 1
            self.assertEqual(self.receive(ack,bytes(data),crnti=0x3456,after=True)[3],0)

    def test_dch_data(self):
        # Independent channelization and OpenBTS SF64 slot format 12.
        walsh=np.array([1])
        for bit in (0,0,0,1,0,1):
            walsh=np.r_[walsh,(-1 if bit else 1)*walsh]
        payload=np.random.default_rng(28).integers(0,2,900)
        perm=[0,20,10,5,15,25,3,13,23,8,18,28,1,11,21,6,16,26,4,14,24,19,9,29,12,2,7,22,27,17]
        air=payload.reshape(30,30)[:,perm].T.reshape(15,60)
        tfci=np.array([(0x2aaad555>>(i%32))&1 for i in range(120)]).reshape(15,8)
        bits=np.c_[air[:,:12],np.ones((15,4)),tfci,air[:,12:],np.zeros((15,8))]
        syms=(1-2*bits[:,::2])+1j*(1-2*bits[:,1::2])
        chips=fach.code*(11+11j+5*np.repeat(syms.ravel(),64)*np.tile(walsh,600))
        samples=chips[np.minimum(38399,(np.arange(160000)*6+12)//25)]
        samples*=np.exp(2j*np.pi*170*np.arange(len(samples))/16000000)
        raw=np.zeros(200000,dtype=np.uint32)
        raw[24000:184000]=((samples.real.astype(np.int32)&255)<<12)|((samples.imag.astype(np.int32)&255)<<2)
        pages=(Page*12)()
        for i,page in enumerate(pages):
            page.first=i*15872
            page.words=raw[page.first:].ctypes.data_as(ct.POINTER(ct.c_uint32))
        # Include the original near-lock case, both measured offsets after
        # turnaround, and one error close to the far edge of the search.
        for delta in (13,-140,-135,413):
            with self.subTest(delta=delta):
                frame=DchFrame()
                self.assertEqual(self.dch(pages,12,24000+delta,ct.create_string_buffer(120000),5,frame,1),1)
                self.assertGreater(frame.pilot,700)
                self.assertEqual(frame.tfci1,120)
                np.testing.assert_array_equal(np.array(frame.soft)<0,payload)
        # Erase the first slot. The old single-window tracker had no pilot here.
        raw[24000:34667]=0
        frame=DchFrame()
        self.assertEqual(self.dch(pages,12,23860,ct.create_string_buffer(120000),5,frame,1),1)
        self.assertLessEqual(abs(frame.first-24000),1)
        self.assertGreaterEqual(frame.tfci1,112)

    def test_dch_pilots(self):
        # Cch,64,5 is Cch,4,0 followed by branches 1,0,1, generated recursively.
        walsh=np.array([1])
        for bit in (0,0,0,1,0,1):
            walsh=np.r_[walsh,(-1 if bit else 1)*walsh]
        c1=[3,0,1,0,2,3,3,2,1,3,1,2,2,0,0]
        c3=[2,2,1,0,1,2,0,0,2,3,1,3,0,3,3]
        syms=np.zeros((15,40),dtype=complex)
        for i in range(15):
            bits=np.unpackbits(np.uint8([0xcc|(c1[i]<<4)|c3[i]])).astype(int)
            syms[i,-4:]=(1-2*bits[::2])+1j*(1-2*bits[1::2])
        raw=np.zeros(370000,dtype=np.uint32)
        for offset in (0,256):
            chips=fach.code*(11+11j+5*np.roll(np.repeat(syms.ravel(),64)*np.tile(walsh,600),offset))
            samples=chips[np.minimum(38399,(np.arange(160000)*6+12)//25)]
            raw[24000:344000]=np.tile(((samples.real.astype(np.int32)&255)<<12)|
                                      ((samples.imag.astype(np.int32)&255)<<2),2)
            pages=(Page*22)()
            for i,p in enumerate(pages):
                p.first=i*16300
                p.words=raw[p.first:].ctypes.data_as(ct.POINTER(ct.c_uint32))
            scores=(ct.c_uint*5)()
            self.assertEqual(self.pilots(pages,22,24000,ct.create_string_buffer(120000),5,offset,scores),0)
            self.assertGreater(scores[1],180)
            self.assertGreater(scores[2],0.96*scores[1])
            self.assertLess(scores[3],0.75*scores[1])

    def test_bearer_sdu(self):
        first=bytes.fromhex('d345618008')+bytes(range(40))
        last=bytes.fromhex('d34561801515fe')+bytes(range(40,50))+bytes(28)
        ack=bytes.fromhex('d34562020050')+bytes(39)
        single=last[:4]+b'\x0d'+last[5:]
        def decode(a,b,crnti=0x3456,corrupt=False):
            return self.receive(a,b,corrupt=corrupt,crnti=crnti,after='bearer')
        self.assertEqual(decode(first,last),(1,bytes(range(50)),0))
        self.assertEqual(decode(ack,single),(1,bytes(range(40,50)),1))
        for a,b in [(last,first),(first,first),(first,last[:5]+b'\x51'+last[6:]),
                    (first,last[:6]+b'\x03'+last[7:])]:
            self.assertEqual(decode(a,b)[0],0)
        self.assertEqual(decode(first,last,crnti=0x3457)[0],0)
        self.assertEqual(decode(first,last,corrupt=True)[0],0)

    def test_first_srb3(self):
        prefix=bytes.fromhex('d34562')
        ack=prefix+bytes.fromhex('020020')+bytes(39)
        data=prefix+bytes.fromhex('800533fe')+bytes(range(25))+bytes(13)
        for a,b in [(data,ack),(ack,data)]:
            self.assertEqual(self.receive(a,b,crnti=0x3456,pair=True),(1,data))
            self.assertEqual(self.receive(a,b,True,0x3456,True),(0,bytes(45)))
        for a,b in [(ack,ack),(data,data),(ack,data[:4]+b'\x0d'+data[5:]),
                    (ack,data[:2]+b'\x61'+data[3:]),(ack,data[:1]+b'\x46'+data[2:])]:
            self.assertEqual(self.receive(a,b,crnti=0x3456,pair=True),(0,bytes(45)))

    def test_pair_and_sequence_wrap(self):
        msg,a,b=fixture()
        self.assertEqual(fach.setup_pair(a,b),msg)
        rc,r=self.receive(a,b)
        self.assertEqual((rc,bytes(r.pdu),r.transaction,r.u_rnti,r.c_rnti,r.crc_count),
                         (1,msg,2,0x55667788,0x3456,2))

    def test_reject(self):
        _,a,b=fixture()
        self.assertEqual(self.receive(a,b,True)[0],0)
        for x,y in [(b,a),(a,b[:1]+b'\x03'+b[2:]),(a[:6]+b'\xff'+a[7:],b),
                    (a,b[:2]+b'\x23'+b[3:])]:
            self.assertIsNone(fach.setup_pair(x,y))
            self.assertEqual(self.receive(x,y)[0],0)


if __name__=='__main__':
    unittest.main()
