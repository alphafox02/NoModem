# SPDX-License-Identifier: AGPL-3.0-or-later
import pathlib,sys,time,random,subprocess
import numpy as np
from read import link,query,capture
from sync import slots

def run(p,root,beacon,n):
    root.mkdir(exist_ok=False)
    report=root/'slots.log'
    base=None
    timing=[]
    rng=random.Random(302)
    with report.open('w') as f:
        for i in range(n):
            path=capture(p,root)
            at,fn,err,hz,snr,rows=slots(path,base)
            if base is None:
                base=at
            timing.append((fn,err,hz))
            f.write(f'lock {at:.3f} {fn} {err:.4f} {hz:.1f} {snr:.1f}\n')
            for r in rows: f.write(r+'\n')
            f.flush()
            if i%16==15 or i==n-1:
                check=subprocess.run([beacon,report],capture_output=True,text=True)
                print(i+1,fn,round(err,2),round(hz),round(snr),check.stdout.splitlines()[:3],flush=True)
            time.sleep(rng.random()*.038)
    return timing

if __name__=='__main__':
    with link() as p:
        print(query(p,'stat')[-130:],flush=True)
        print(query(p,'ppb -700'),flush=True)
        run(p,pathlib.Path(sys.argv[1]),sys.argv[2],int(sys.argv[3]))
