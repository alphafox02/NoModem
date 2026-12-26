# SPDX-License-Identifier: AGPL-3.0-or-later
"""Decode the lab's SF64, 10 ms, 360-bit FACH from post-request pages."""
from pathlib import Path
import argparse
import numpy as np
from sync import code, data, acquire

PERM = [0,20,10,5,15,25,3,13,23,8,18,28,1,11,21,
        6,16,26,4,14,24,19,9,29,12,2,7,22,27,17]
def unmatch(symbols):
    matrix=np.empty((36,30))
    matrix[:,PERM]=symbols.reshape(30,36).T
    # 380 K=9 steps, rate 1/2. Combine repeated coded symbols.
    repeats=np.diff(np.r_[0, (np.arange(1,761)*320+759)//760])
    return np.bincount(np.repeat(np.arange(760),1+repeats),weights=matrix.ravel())

# Branch scores for each of the two incoming transitions at each state.
W=np.arange(512).reshape(256,2)
PRE=W&255
SIGNS=np.array([[1-2*((w&g).bit_count()&1) for w in range(512)]
                 for g in (0o561,0o753)]).reshape(2,256,2)
def decode(symbols):
    llr=unmatch(symbols)
    scores=np.full(256,-np.inf)
    scores[0]=0
    choices=np.empty((380,256),np.uint8)
    for i,(a,b) in enumerate(llr.reshape(-1,2)):
        pair=scores[PRE]+a*SIGNS[0]+b*SIGNS[1]
        choices[i]=pair[:,1]>pair[:,0]
        scores=np.maximum(pair[:,0],pair[:,1])
    state=0
    bits=np.zeros(380,dtype=np.uint8)
    for k in range(379,-1,-1):
        bits[k]=state>>7
        state=int(PRE[state,choices[k,state]])
    crc=0
    for bit in bits[:360]:
        crc=((crc<<1)&4095)^(0x80f if int(bit)^(crc>>11) else 0)
    valid=crc==sum(int(b)<<i for i,b in enumerate(bits[360:372]))
    return np.packbits(bits[:360]).tobytes(),valid,scores[0]/max(1,np.abs(llr).sum())

def frames(folder):
    pages=sorted((data(p) for p in Path(folder).glob('*.iq')),key=lambda t:t[0])
    if len(pages)<11:
        raise ValueError('need at least one frame of FACH samples')
    origin,mhz,_=pages[0]
    offsets=np.array([round((t-origin)*16/mhz) for t,_,_ in pages])
    x=np.zeros(offsets[-1]+len(pages[-1][2]),np.complex64)
    for pos,(_,rate,samples) in zip(offsets,pages):
        if rate!=mhz: raise ValueError('clock changed')
        x[pos:pos+len(samples)]=samples
    quality,lag,half=acquire(x[:46080])
    if quality<20: raise ValueError('CPICH not found')
    start=(lag+half*.5)*25/6
    if start>159900: start-=160000
    # CFO is nearly zero after the downlink fit. Track sampling clock
    # drift on each frame with separate 256-chip CPICH estimates.
    unit=np.arange(38400)*25/6
    pos=np.arange(len(x),dtype=float)
    for frame in range((len(x)-int(start)+200)//160000):
        base=start+frame*160000
        def despread(delta):
            v=np.interp(base+delta+unit,pos,x,left=0,right=0)
            y=(v*code.conj()).reshape(-1,256)
            pilot=y.mean(1)
            return np.mean(abs(pilot)**2),y,pilot
        best=-1
        for d in np.arange(-2,2.01,.5):
            v,y,pilot=despread(d)
            if v>best:
                best,offset,good,cp=v,d,y,pilot
        start+=offset
        eq=good*(cp.conj()*(1+1j)/np.maximum(abs(cp),1e-6))[:,None]
        yield frame,base+offset,eq

def soft(eq,index=2):
    ovsf=np.ones(1)
    for i in reversed(range(6)):
        ovsf=np.r_[ovsf,ovsf*(-1 if index>>i&1 else 1)]
    syms=(eq.reshape(15,40,64)*ovsf).mean(2)
    bits=np.stack((syms.real,syms.imag),axis=-1).reshape(15,80)
    return bits[:,:8],bits[:,8:].ravel()

def setup_pair(first,second):
    """Unpack the lab's two UM RLC segments. Reject missing or reordered data."""
    if len(first)!=45 or len(second)!=45:
        return None
    if first[0]!=0x40 or not first[1]&1 or first[2]!=0xf8:
        return None
    if second[:4]!=bytes([0x40,(first[1]+2)&255,0x21,0xfe]):
        return None
    message=first[3:]+second[4:20]
    bits=np.unpackbits(np.frombuffer(message,dtype=np.uint8))
    if message[:2]!=b'\x31\x80' or bits[16:23].tolist()!=[0,0,0,1,0,0,1]:
        return None
    digits=bits[23:83].reshape(15,4) @ [8,4,2,1]
    if not np.array_equal(digits,np.arange(15)%10) or bits[133:135].tolist()!=[0,1]:
        return None
    return message


def replay(folder):
    prev=None
    tfci=np.array([(0x2aaad555>>(k%32))&1 for k in range(120)])
    for k,at,eq in frames(folder):
        tf,payload=soft(eq)
        matches=np.count_nonzero((tf.ravel()<0)==tfci)
        tb,ok,merit=decode(payload)
        print(f'frame={k} ms={at/16000:.3f} level={np.std(payload):.3f} '
              f'metric={merit:.3f} tfci={matches}/120 crc={int(ok)} ccch={int(tb[0]==64)}')
        current=tb if ok and matches>=88 else None
        if prev and current:
            msg=setup_pair(prev,current)
            if msg:
                return msg
        prev=current
    raise ValueError('no matching consecutive Setup segments')


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder',type=Path)
    parser.add_argument('--output',type=Path,help='new private file for recovered Setup bytes')
    args=parser.parse_args()
    msg=replay(args.folder)
    digest=0
    for v in msg:
        digest=(digest*131+v)&0xffffffff
    print(f'SETUP matched CELL_FACH bytes={len(msg)} hash={digest:08x}')
    if args.output:
        import os
        with os.fdopen(os.open(args.output,os.O_CREAT|os.O_EXCL|os.O_WRONLY,0o600),'wb') as out:
            out.write(msg)
