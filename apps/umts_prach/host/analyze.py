import sys,pathlib
from sync import slots
base=None
for f in sorted(pathlib.Path(sys.argv[1]).glob('*.iq'), key=lambda f:int(f.stem.split('-')[0])):
    at,fn,error,cfo,snr,rows=slots(f,base)
    if base is None: base=at
    print('lock',fn,round(error,2),round(cfo),round(snr))
    for row in rows: print(row)
