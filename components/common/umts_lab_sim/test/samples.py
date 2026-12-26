# SPDX-License-Identifier: AGPL-3.0-or-later
"""Run synthetic FACH waveforms through the receiver and the C SRB3 test."""
from pathlib import Path
import subprocess
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[4] / 'apps/umts_prach/host'))
from test_fach import Receiver

Receiver.setUpClass()
receiver = Receiver()
ack = bytes.fromhex('d34562020020') + bytes(39)
decoded = bytearray()
for n in [0, 1, 2, 3, 260, 261, 262, 263]:
    challenge = bytes((11*i + 31*n) % 256 for i in range(16))
    nas = bytes.fromhex('0812000021') + challenge + bytes([0x80])
    prefix = (5 << 17) | ((n & 3) << 13) | (1 << 12) | (len(nas)-1)
    sdu = ((prefix << 177) | (int.from_bytes(nas,'big') << 1)).to_bytes(25,'big')
    dl = bytes.fromhex('d3456280') + bytes([1 | (n & 4), 51, 254]) + sdu + bytes(13)
    a, b = (dl, ack) if n & 1 else (ack, dl)
    rc, tb = receiver.receive(a, b, crnti=0x3456, pair=True)
    if rc != 1 or dl != tb:
        sys.exit('Synthetic SRB3 pair failed')
    decoded.extend(tb)
subprocess.run([sys.argv[1], '--samples'], input=decoded, check=True)
