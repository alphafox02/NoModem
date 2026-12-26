# SPDX-License-Identifier: AGPL-3.0-or-later
"""Compare saved trace.py IQ spans against their own host timing decision."""
import argparse
import os
from pathlib import Path
import re
import subprocess
import tempfile


def replay(binary, run):
    log = (run / 'host.log').read_text()
    target, = re.findall(r'^TARGET sfn=(\d+) slot=(\d+) .*target_cycle=(\d+) .*lead_ms=([0-9.]+)', log, re.M)
    frame, slot, tick = map(int, target[:3])
    # The historical time queried by the host is reconstructed to the
    # printed precision of lead_ms. The receiver never gets the expected SFN.
    now = tick - round(float(target[3]) * 320000)
    origin = int(re.findall(r'Candidate SFN\(fn=0\)=(\d+)', log)[-1])
    spans = sorted((run / 'capture').glob('*-320.iq'), key=lambda p: int(p.name.split('-')[0]))
    if not 32 <= len(spans) <= 240:
        raise ValueError('Expected 32 to 240 captures at 320 MHz')
    result = subprocess.check_output([binary, str(now), *spans], text=True)
    found, position, actual = map(int, result.split())
    if (found, position) != (origin, frame * 15 + slot) or abs(actual - tick) > 83:
        raise ValueError(f'{run.name} disagrees with the host by more than one chip or used another slot')
    print(f'{run.name}: {len(spans)} spans, SFN origin {found}, slot {position}, {actual-tick:+d} cycles')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('runs', nargs='+', type=Path, help='Directory containing host.log and capture/')
    common = Path(__file__).resolve().parents[2]
    with tempfile.TemporaryDirectory() as tmp:
        binary = Path(tmp) / 'compare'
        subprocess.run([os.environ.get('CC', 'cc'), '-std=gnu11', '-O3', '-Wall', '-Wextra', '-Werror',
                        '-Iumts_acquire/include', '-Iumts_phy/include', '-Iumts_si/include',
                        'umts_acquire/acquire.c', 'umts_phy/umts_bch.c', 'umts_phy/umts_codes.c',
                        'umts_si/umts_si.c', 'umts_acquire/test/replay.c', '-lm', '-o', binary],
                       cwd=common, check=True)
        for run in parser.parse_args().runs:
            replay(binary, run.resolve())


if __name__ == '__main__':
    main()
