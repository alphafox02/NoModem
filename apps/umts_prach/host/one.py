# SPDX-License-Identifier: AGPL-3.0-or-later
"""Conducted OpenBTS test. Default is receive only. No automatic TX retries."""
import argparse, pathlib, time, subprocess, re, random
import numpy as np
from read import link,query,capture
from sync import NoPilot, slots

def target_notice(start, target, lead_ms, short, shift=0):
    frame, slot = divmod(start, 15)
    fn, tn = divmod((start + 5) % 61440, 15)
    words = 8192 if short else 17117
    return (f'TARGET sfn={frame} slot={slot} detector={tn}:{fn} signature=13 '
            f'toa_chips={42+shift} words={words} target_cycle={target} '
            f'shift_chips={shift} lead_ms={lead_ms:.2f}')

def status(p):
    buf=query(p,'stat')
    m=re.search(rb'STAT freq=2680 tick=(\d+) rate=(\d+) fired=0 hash=165ef720',buf)
    if not m: raise ValueError('wrong state or waveform')
    return tuple(map(int,m.groups()))

def main(p,root,beacon,tx,short,shift=0,aich=False,turn=False,message=False,message_timeout=35,exchange=None):
    if message and not (tx and aich and not turn):
        raise ValueError("request requires an explicit preamble and AICH")
    if turn and not (aich and tx): raise ValueError("timing requires an explicit full AICH test")
    if shift not in (0,20) or (short and shift) or (aich and (shift or short)):
        raise ValueError("Only the full +20 test can shift timing")
    tick,mhz=status(p)
    if message:
        reply=query(p,'prepare-request',6)
        if b'PREPARE rc=0 ready=1 preamble_amp=10 message_amp=12' not in reply.splitlines():
            raise ValueError(f"request preparation failed {reply[-140:]!r}")
        print("Prepared synthetic registration waveform",flush=True)
    print('RX 2680 MHz, dry hash matched, clock MHz',mhz,flush=True)
    points=[]
    base=None
    log=root/'slots.log'
    rng=random.Random(9483)
    corr=-700
    if b'PPB rc=0' not in query(p,f'ppb {corr}'): raise ValueError('ppb failed')
    fit_start=0
    missed=0
    for _ in range(240):
        path=capture(p,root)
        try:
            at,fn,err,hz,snr,rows=slots(path,base)
        except NoPilot:
            # Discard an isolated weak capture before computing any target.
            # Require a fresh contiguous fit and retain the total read limit.
            missed+=1
            if missed>=3: raise
            print('RX skipped weak pilot',flush=True)
            continue
        if missed:
            fit_start=len(points)
        missed=0
        i=len(points)
        if base is None: base=at
        points.append((fn,err,hz))
        with log.open('a') as fp:
            fp.write(f'lock {at:.3f} {fn} {err:.4f} {hz:.1f} {snr:.1f}\n')
            fp.writelines(r+'\n' for r in rows)
        if (i==4 or (i>0 and i%24==0)) and abs(hz)>100:
            corr-=round(hz/2.68)
            if abs(corr)>5000 or b'PPB rc=0' not in query(p,f'ppb {corr}'):
                raise ValueError('correction failed')
        if i>30 and i%8==7 and len(points)-fit_start>=12:
            result=subprocess.run([beacon,log],capture_output=True,text=True,check=False)
            print(i+1,'CFO',round(hz),'ppb',corr,result.stdout.splitlines()[:3],flush=True)
            if not result.returncode and 'PLMN=001-01' in result.stdout and 'SIB5 assembled 466 bits' in result.stdout and abs(hz)<250:
                print(result.stdout,flush=True)
                break
        # USB captures often take about 32 frames, the SIB repetition
        # period. Spread later reads over more positions if a segment is missing.
        time.sleep(rng.random()*(.041 if i<48 else .130))
    else:
        raise ValueError('no CRC verified timing, skipped')
    match=re.search(r'SFN\(fn=0\)=(\d+) .*rot=0 conj=0',result.stdout)
    if not match or snr<60: raise ValueError('low confidence or unexpected orientation')
    origin=int(match[1])
    x,y,cfo=np.array(points[-12:]).T
    slope,b=np.polyfit(x,y,1)
    residual=np.max(abs(y-(x*slope+b)))
    if residual>1.5 or abs(slope)>.25: raise ValueError('clock fit failed')
    now,rate=status(p)
    if rate!=mhz: raise ValueError('changed clock')
    # At the first chip in this frame the actual radio SFN is origin+fn.
    # Use the local recent rate estimate over the short prediction interval.
    ticks=(38400+slope)*mhz/3.84
    frame=(origin+fn)%4096
    slot=round((now+mhz*170000-at)*15/ticks)
    slot+=(2-5-frame*15-slot)%24
    # Aim inside the lab detector's [0,100) search, accounting for the
    # 25-sample filter delay (6 chips). One shot per explicit invocation.
    target=round(at+slot*ticks/15+(42+shift-6)*mhz/3.84)
    start=(frame*15+slot)%61440
    detector=(start+5)%61440
    print('slot estimate',divmod(start,15),'expected OpenBTS log time %d:%d'%(detector%15,detector//15),
          'fit error chips',round(residual,3),'lead ms',round((target-now)/mhz/1000,2),flush=True)
    if not 100000*mhz < target-now < 240000*mhz: raise ValueError('outside trigger window')
    if aich and not tx:
        print(f'LISTEN host_unix={time.time():.6f} ref={target} pos={start} lead_ms={(target-now)/mhz/1000:.2f}',flush=True)
        print(query(p,f'listen {target} {start}',9).decode(errors='replace'),flush=True)
    if tx:
        with (root/'one-shot').open('x') as log:
            log.write(str(target)+'\n')
        cmd='short2560' if short else 'once2560'
        if aich: cmd='turn2560' if turn else 'reply2560'
        if message: cmd='request2560'
        if shift:
            print('PREDICTION previous_toa=65.4219 expected_toa=85.4219 tolerance=3',flush=True)
        print(target_notice(start,target,(target-now)/mhz/1000,short,shift),flush=True)
        print(f'KEYING_NOW host_unix={time.time():.6f} command={cmd} state=request_only',flush=True)
        request=f'{cmd} {target} {start}' if aich else f'{cmd} {target}'
        reply=(exchange or query)(p,request,message_timeout) if message else query(p,request)
        print(reply.decode(errors='replace'),time.time(),flush=True)
        print(query(p,'stat').decode(errors='replace'),flush=True)
        return reply

if __name__=='__main__':
    ap=argparse.ArgumentParser()
    ap.add_argument('directory',type=pathlib.Path)
    ap.add_argument('beacon')
    ap.add_argument('--one-conducted-test',action='store_true')
    ap.add_argument('--short',action='store_true',help='8192-word diagnostic only')
    args=ap.parse_args()
    args.directory.mkdir(exist_ok=False)
    with link() as p:
        main(p,args.directory,args.beacon,args.one_conducted_test,args.short)
