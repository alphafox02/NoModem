# SPDX-License-Identifier: AGPL-3.0-or-later
import os, serial, time, sys, re, pathlib

def link():
    p=serial.Serial(port=None,baudrate=115200,timeout=0.12,exclusive=True)
    p.dtr=False
    p.rts=False
    p.port=os.environ['PORT']
    p.open()
    time.sleep(.08)
    p.reset_input_buffer()
    return p

def query(p,text,timeout=4):
    p.write((text+'\r').encode())
    buf=bytearray()
    stop=time.monotonic()+timeout
    while time.monotonic()<stop:
        buf+=p.read(max(1,p.in_waiting))
        if buf.endswith(b'lte> ') and text.encode()+b'\n' in buf.replace(b'\r',b''): break
    return bytes(buf).replace(b'\r',b'')

def capture(p,path,command='iq'):
    raw=query(p,command,6)
    m=re.search(rb'IQ (\d+) (\d+) (\d+)\n([0-9a-f\n]+)END ([0-9a-f]{8})',raw)
    if not m: raise ValueError((len(raw),raw[:95],raw[-95:]))
    tick,n,mhz=map(int,m.group(1,2,3))
    iq=bytes.fromhex(m[4].decode())
    h=0
    for x in iq: h=(h*131+x)&0xffffffff
    if len(iq)!=2*n or h!=int(m[5],16): raise ValueError('IQ checksum failed')
    file=pathlib.Path(path)/f'{tick}-{mhz}.iq'
    file.write_bytes(iq)
    return file

if __name__=='__main__':
    with link() as p:
        print(query(p,'stat',2)[-400:],flush=True)
        for i in range(int(sys.argv[2])):
            t=time.monotonic()
            name=capture(p,sys.argv[1])
            print(name.name,round(time.monotonic()-t,3),flush=True)
