# SPDX-License-Identifier: AGPL-3.0-or-later
"""Exercise the host receiver with independently encoded mixed-slot logs."""
import binascii
from pathlib import Path
import random
import subprocess
import tempfile

D = Path(__file__).resolve().parent
# Public OpenBTS broadcast payloads, plus dummy SIB5 content for segmentation.
sib = {0: ('0000402500004420642033219151003074a03b', 152),
       1: ('c402108b20000100ce01ab40', 94), 2: ('000640', 20),
       3: ('0000002842c0600004b4fffffc', 102), 7: ('4a0000',20), 11: ('0100',10)}
perm = [0,20,10,5,15,25,3,13,23,8,18,28,1,11,21,6,16,26,4,14,24,19,9,29,12,2,7,22,27,17]


def codeword(sfn, wrong_crc):
    pos = sfn % 32
    if pos % 16 in (10, 12, 14):
        j = (pos % 16 - 10)//2
        data = f'{j+1:04b}00101' + ['0010','0000','0001'][j]
        data += ['10'*111,'01'*111,'00010101'+'1011'*5+'01'][j]
    else:
        kind = {0:0,2:1,4:2,6:3,8:0,16:0,18:1,20:7,22:11,24:0}[pos]
        h, n = sib[kind]
        value = ''.join(f'{x:08b}' for x in bytes.fromhex(h))[:n]
        data = f'01110000{kind:05b}{n-1:08b}' + value
    tb = f'{sfn//2:011b}' + data.ljust(235,'0')
    assert len(tb) == 246
    # Left padding by two zeros leaves the initial zero CRC unchanged.
    crc = binascii.crc_hqx(int(tb,2).to_bytes(31,'big'),0)
    if wrong_crc and pos % 8 == 0:
        crc ^= 0x3333
    state = 0
    encoded = [[], []]
    for bit in tb + f'{crc:016b}'[::-1] + '0'*8:
        state = ((state << 1) | int(bit)) & 511
        for a, mask in zip(encoded,[0x11d,0x1af]):
            a.append(1 - 2*((state & mask).bit_count()%2))
    return [[v[r*30+c] for c in perm for r in range(9)] for v in encoded]


def simulate(origin, o, wrong_crc=False):
    rng = random.Random(1361 + o)
    rows = []
    # Slots of one logical beacon are distributed across many 32-frame cycles.
    for pos in range(0,32,2):
        for r in range(8):
            actual = 4064 + pos + 32*r
            a = codeword(actual%4096, wrong_crc)
            for j in range(30):
                if j//4 != r or j in (4, 20):
                    continue
                fn = actual - origin + j//15
                vals = []
                start = (j%15)*18
                for k in range(start,start+18,2):
                    x,y = a[j//15][k:k+2]
                    for _ in range(o & 3):
                        x,y = y,-x
                    if o&4:
                        y = -y
                    vals.extend(round(v*20 + rng.gauss(0,4)) for v in (x,y))
                rows.append(f'MIBSLOT {fn} {j%15} ' + ' '.join(map(str,vals)))
    return '\n'.join(rows)+'\n'


def pack(content):
    rows = ['PSPAN_ORIGIN scode=469 frame_slot=3']
    for line in content.splitlines():
        _, fn, sl, *vals = line.split()
        data = bytes(int(v)&255 for v in vals).hex()
        rows.append(f'PSPAN {fn} {sl} {data}')
    return '\r\n'.join(rows)+'\r\n'


def run(content, expected):
    with tempfile.TemporaryDirectory() as tmp:
        log = Path(tmp)/'slots.log'
        log.write_text(content)
        result = subprocess.run([D/'build'/'beacon',log], text=True, capture_output=True)
        assert result.returncode == expected, (result.stdout,result.stderr)
        return result.stdout


if __name__ == '__main__':
    for orientation in range(8):
        origin = 4095 - orientation
        log = simulate(origin, orientation)
        output = run(pack(log),0)
        assert output == run(log,0)
        for match in [f'SFN(fn=0)={origin} ',f'rot={orientation%4} conj={orientation//4}',
                      'PLMN=001-01','LAC=132','URA=100','cell=10',
                      'SIB5 assembled 466 bits','completed=6/6']:
            assert match in output, output
    print(output)
    run(pack(log)*2,2)
    run('PSPAN 0 0 '+ 'ff'*17+'\n',2)
    run('PSPAN 0 0 '+ 'ff'*19+'\n',2)
    run('PSPAN 0 0 '+ 'fg'*18+'\n',2)
    assert 'PLMN=' not in run(simulate(4095,0,True),1)
    run('MIBSLOT 0 1 2 3\n',2)
    run('MIBSLOT 0 15 '+'0 '*18+'\n',2)
    run('MIBSLOT 0 0 '+'0 '*18+'\n',1)
    run('MIBSLOT 0 0 '+'nan '*18+'\n',2)
    print('Eight orientations, signed frames, rollover, noisy erasures and negative tests passed')
