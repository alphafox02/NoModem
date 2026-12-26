# SPDX-License-Identifier: AGPL-3.0-or-later
import numpy as np
from scipy import signal, fft
import pathlib, sys

def dlcode(psc):
    x,y=1,0x3ffff
    for _ in range(16*psc): x=(x>>1)|(((x^(x>>7))&1)<<17)
    a=np.empty(38400,dtype=np.complex64)
    for k in range(38400):
        a[k]=1-2*((x^y)&1)+1j*(1-2*(((x&0x8050).bit_count()^(y&0xff60).bit_count())&1))
        x=(x>>1)|(((x^(x>>7))&1)<<17)
        y=(y>>1)|(((y^(y>>5)^(y>>7)^(y>>10))&1)<<17)
    return a

code=dlcode(469)
spec=fft.fft(code).conj()
def data(file):
    t,m=map(int,file.stem.split('-'))
    x=np.fromfile(file,np.int8).astype(np.float32).view(np.complex64)
    return t,m,x-x.mean()
def acquire(x):
    a=signal.resample_poly(x,12,25)
    # Noncoherent integration over short windows allows for oscillator error.
    peak=[]
    for q in range(2):
        seq=a[q::2]
        chunks=seq[:(len(seq)//512)*512].reshape((-1,512))
        result=np.zeros(38400)
        for k in range(0,len(chunks),3):
            r=fft.ifft(fft.fft(chunks[k:k+3],n=38400,axis=1)*spec,axis=1)
            for j,row in enumerate(r):
                result+=np.roll(abs(row)**2,(k+j)*512)
        index=result.argmax()
        peak.append((result[index]/np.mean(result),index,q))
    return max(peak)

def measure(file):
    t,m,x=data(file)
    snr,off,q=acquire(x)
    a=signal.resample_poly(x,12,25)[q::2]
    z=a*code[(np.arange(len(a))-off)%38400].conj()
    ps=abs(fft.fft(z,n=32768))
    k=ps.argmax()
    cfo=fft.fftfreq(len(ps),1/3840000)[k]
    print(t, 'rms %.2f clip %.3f gain %.1f chip %d+%d/2 cfo %.2f peak %.1f' % (np.std(x),np.mean(abs(x)>126),snr,off,q,cfo,ps[k]/np.mean(ps)))
if __name__=='__main__':
    for f in sorted(pathlib.Path(sys.argv[1]).glob('*.iq')): measure(f)

class NoPilot(ValueError):
    """An otherwise valid capture lacks a usable CPICH peak."""


def slots(file, base=None):
    t,m,x=data(file)
    snr,off,q=acquire(x)
    if snr < 20: raise NoPilot('no CPICH')
    a=signal.resample_poly(x,12,25)[q::2]
    z=a*code[(np.arange(len(a))-off)%38400].conj()
    # Residual frequency from phase between adjacent CPICH symbols.
    cp=z[:len(z)//256*256].reshape((-1,256)).sum(1)
    cfo=np.angle(np.vdot(cp[:-1],cp[1:]))*15000/(2*np.pi)
    at=t+(off+q*.5)*m/3.84
    delta=(at-(at if base is None else base))/(m*10000)
    fn=round(delta)
    rows=[]
    for j in range((off%2560),len(z)-2559,2560):
        frame=fn+(j-off)//38400
        sl=((j-off)%38400)//2560
        u=z[j+256:j+2560].reshape((9,256))
        pilot=u.sum(1)
        bch=u[:,:128].sum(1)-u[:,128:].sum(1)
        symbols=bch*np.conj(pilot)/(abs(pilot)+1e-5)*(1+1j)/np.sqrt(2)
        iq=np.array([symbols.real,symbols.imag]).T
        b=np.clip(np.rint(iq*40/np.mean(abs(iq))),-127,127).astype('i1')
        rows.append(f'PSPAN {frame} {sl} {b.tobytes().hex()}')
    return at,fn,(delta-fn)*38400,cfo,snr,rows
