# SPDX-License-Identifier: AGPL-3.0-or-later
import unittest
from relay import verify_wired


class WiredResult(unittest.TestCase):
    def test_release(self):
        report = (b'RELAY_PILOT attempt=1 score=460 offset=0 power=23 spikes=0\n'
                  b'WIRED_REPLY 0 sent=1 received=4\nRELAY_RX attempt=1 spikes=0\n'
                  b'WIRED_REPLY 1 sent=52 received=55\nRELAY_DONE matched=2 result=0\n'
                  b'RRC_RELEASE command=0\nRRC_RELEASE verified=1\nRRC_RELEASE result=0\n')
        self.assertEqual(verify_wired(report), 2)
        for bad in (report.replace(b'1 sent', b'0 sent'), report.replace(b'sent=52', b'sent=53'),
                    report.replace(b'verified=1', b'verified=0'), report.replace(b'matched=2', b'matched=1'),
                    report.replace(b'WIRED_REPLY', b'RELAY_REPLY'), report + report, b'RELAY_PILOT failed\n' + report, b''):
            with self.assertRaises(ValueError):
                verify_wired(bad)
