# SPDX-License-Identifier: AGPL-3.0-or-later
"""Host command routing with simulated timing, no serial ports."""
import io
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch
from contextlib import redirect_stdout
import one

class Commands(unittest.TestCase):
    ready = b'PREPARE rc=0 ready=1 preamble_amp=10 message_amp=12'

    def run_case(self, tx, short=False, shift=0, aich=False, turn=False,message=False,weak=()):
        calls=[]
        def query(_,cmd,*args):
            calls.append(cmd.split()[0])
            if cmd=='prepare-request': return self.ready
            return b'PPB rc=0'
        def slots(path,base):
            frame=int(path)
            if frame in weak: raise one.NoPilot("no CPICH")
            return (100000+3200000*frame, frame, 0, 0, 90, [])
        good=SimpleNamespace(returncode=0, stdout='SFN(fn=0)=101 rot=0 conj=0 PLMN=001-01 SIB5 assembled 466 bits')
        with tempfile.TemporaryDirectory() as tmp, redirect_stdout(io.StringIO()), \
             patch.object(one.time,'sleep'), patch.object(one,'query',query), \
             patch.object(one,'capture',side_effect=range(40)), patch.object(one,'slots',slots), \
             patch.object(one.subprocess,'run',return_value=good), \
             patch.object(one,'status',return_value=(100000+3200000*39,320)):
            one.main(None,Path(tmp),'beacon',tx,short,shift,aich,turn,message)
            self.assertEqual((Path(tmp)/'one-shot').exists(),tx)
        return [cmd for cmd in calls if cmd not in ('ppb','stat')]

    def test_routes(self):
        self.assertEqual(self.run_case(False),[])
        self.assertEqual(self.run_case(False,aich=True),['listen'])
        self.assertEqual(self.run_case(True),['once2560'])
        self.assertEqual(self.run_case(True,True),['short2560'])
        self.assertEqual(self.run_case(True,shift=20),['once2560'])
        self.assertEqual(self.run_case(True,aich=True),['reply2560'])
        self.assertEqual(self.run_case(True,aich=True,turn=True),['turn2560'])

        self.assertEqual(self.run_case(True,aich=True,message=True),['prepare-request','request2560'])

    def test_weak_capture(self):
        self.assertEqual(self.run_case(True,weak=(0,1,10)),['once2560'])
        self.assertEqual(self.run_case(False,weak=(0,)),[])
        with self.assertRaises(one.NoPilot):
            self.run_case(True,weak=(4,5,6))
        # No fresh block of twelve after this miss within 40 mock reads.
        with self.assertRaises(StopIteration):
            self.run_case(True,weak=(29,))

    def test_request_requires_expected_levels_and_memory(self):
        for reply in (b'PREPARE rc=-5 ready=0', b'PREPARE rc=0 ready=1',
                      b'PREPARE rc=0 ready=1 preamble_amp=10 message_amp=120'):
            self.ready = reply
            with self.assertRaisesRegex(ValueError, 'request preparation failed'):
                self.run_case(True, aich=True, message=True)

    def test_attach_requires_exact_board_confirmation(self):
        prefix=b"FACH armed=1 complete=1 packet=1 public=1 security=1"
        self.check_arm("attach",prefix,b" attach=1")
        self.check_arm("release",prefix+b" attach=1 pdp=1 dch=1 train=1 data=1",b" http=1 rounds=16 release=1")
        self.check_arm("http",prefix+b" attach=1 pdp=1 dch=1 train=1 data=1",b" http=1 rounds=16")
        self.check_arm("stream",prefix+b" attach=1 pdp=1 dch=1 train=1 data=1",b" tcp=1 rounds=6")
        self.check_arm("tcp",prefix+b" attach=1 pdp=1 dch=1 train=1 data=1",b" tcp=1")
        self.check_arm("dns",prefix+b" attach=1 pdp=1 dch=1 train=1 data=1",b" dns=1")
        self.check_arm("segments",prefix+b" attach=1 pdp=1 dch=1 train=1 data=1 udp=1",b" segments=4")
        self.check_arm("udp",prefix+b" attach=1 pdp=1 dch=1 train=1 data=1",b" udp=1")
        self.check_arm("series",prefix+b" attach=1 pdp=1 dch=1 train=1 data=1 echo=1",b" series=10")
        self.check_arm("echo",prefix+b" attach=1 pdp=1 dch=1 train=1 data=1",b" echo=1")
        self.check_arm("data",prefix+b" attach=1 pdp=1 dch=1 train=1",b" data=1")
        self.check_arm("train",prefix+b" attach=1 pdp=1 dch=1",b" train=1")
        self.check_arm("dch",prefix+b" attach=1 pdp=1",b" dch=1")
        self.check_arm("pdp",prefix+b" attach=1",b" pdp=1")

    def check_arm(self,mode,prefix,confirmation):
        from importlib.util import module_from_spec, spec_from_file_location
        import os
        spec=spec_from_file_location("prach_trace", Path(__file__).with_name("trace.py"))
        trace=module_from_spec(spec)
        spec.loader.exec_module(trace)
        accepted=prefix+confirmation
        cases=[(line,True) for line in [b"",prefix,prefix+b" attach=0",accepted+b"0",accepted]]
        if mode in ("echo","series","udp","segments","dns","tcp","stream","http","release"): cases.append((accepted,False))
        for reply,success in cases:
            with self.subTest(reply=reply,success=success), tempfile.TemporaryDirectory() as tmp, \
                 redirect_stdout(io.StringIO()), patch.dict(os.environ, UART="unused"), \
                 patch.object(trace.serial,"Serial"), patch.object(trace.time,"sleep"), \
                 patch.object(trace,"link") as link, patch.object(trace,"main") as run, \
                 patch.object(trace,"query",side_effect=[b"",b"",reply]) as query, \
                 patch.object(trace.threading,"Thread") as thread:
                out=Path(tmp)/"test"
                thread.return_value.start.side_effect=lambda: (out/"uart.log").write_bytes(b"PR0")
                args=["trace",str(out),"beacon",f"--one-{mode}-conducted-test"]
                if reply==accepted:
                    if success:
                        run.return_value=b"ICMP_ECHO matched=1 result=0\r\n"
                        if mode=="release":
                            run.return_value=self.http_reply+(b"RRC_RELEASE command=0\nRRC_RELEASE verified=1\nRRC_RELEASE result=0\n")
                        if mode=="http":
                            run.return_value=self.http_reply
                        if mode=="stream":
                            run.return_value=self.stream_reply
                        if mode=="tcp":
                            run.return_value=(b"TCP_SYN result=0\nTCP_CONNECTED next_dl=2\n"
                                              b"TCP_ECHO matched=4 eof=1\nTCP_FINAL_ACK tx=0\nTCP_RESULT rc=0\n")
                        if mode=="dns":
                            run.return_value=(b"DNS_QUERY name=s31.test bytes=54 result=0\nDNS_REPLY bytes=70 result=0\n"
                                              b"DNS_RESOLVED name=s31.test ipv4=192.0.2.2 blocks=3\nDNS_STATUS tx=0\n")
                        if mode=="segments":
                            run.return_value=b"UDP_RECV matched=1 result=0\n"*4+b"UDP_SERIES matched=4 planned=4 result=0\nUDP_STATUS tx=0\n"
                        if mode=="udp":
                            run.return_value=b"UDP_RECV matched=1 result=0\nUDP_STATUS tx=0\n"
                        if mode=="series":
                            run.return_value=run.return_value*10+b"ICMP_SERIES matched=10 planned=10 final_status_tx=0\n"
                        trace.trace(args)
                    else:
                        run.return_value=b"ICMP_REQUEST rb=5 bytes=28\nICMP_ECHO matched=0 result=-61\n"
                        if mode=="release": run.return_value=self.http_reply
                        reason={"release":"RRC","http":"HTTP","stream":"TCP","tcp":"TCP","dns":"DNS","udp":"UDP","segments":"UDP"}.get(mode,"ICMP echo reply")
                        with self.assertRaisesRegex(ValueError,"no verified "+reason):
                            trace.trace(args)
                    run.assert_called_once_with(link.return_value.__enter__.return_value,
                                                out,"beacon",True,False,0,True,False,True,
                                                **({"message_timeout":60} if mode in ("http","release") else {}))
                else:
                    with self.assertRaisesRegex(ValueError,f"{mode} lab test unavailable"):
                        trace.trace(args)
                    run.assert_not_called()
                self.assertEqual(query.call_args.args[1],f"arm-{mode}")

    stream_reply=(b"TCP_SYN result=0\nTCP_CONNECTED next_dl=2\n"
                  b"TCP_ROUND index=1 bytes=4 total=4\nTCP_ROUND index=2 bytes=12 total=16\n"
                  b"TCP_ROUND index=3 bytes=32 total=48\nTCP_ROUND index=4 bytes=48 total=96\n"
                  b"TCP_ROUND index=5 bytes=64 total=160\nTCP_ROUND index=6 bytes=96 total=256\n"
                  b"TCP_ECHO matched=256 eof=1\nTCP_FINAL_ACK tx=0\nTCP_RESULT rc=0\n")

    http_reply=(b"TCP_SYN result=0\nTCP_CONNECTED next_dl=2\n"+
                b"".join(b"HTTP_GET index=%d status=200 body=20 verified=1\n"%i for i in range(1,17))+
                b"HTTP_DONE requests=16 eof=1\nTCP_FINAL_ACK tx=0\nTCP_RESULT rc=0\n")

    def test_http_requires_one_ordered_connection(self):
        from importlib.util import module_from_spec, spec_from_file_location
        spec=spec_from_file_location("prach_trace", Path(__file__).with_name("trace.py"))
        trace=module_from_spec(spec)
        spec.loader.exec_module(trace)
        lines=self.http_reply.splitlines(keepends=True)
        trace.verify_http(self.http_reply)
        for i in range(len(lines)):
            for altered in (lines[:i]+lines[i+1:], lines[:i]+[lines[i]]+lines[i:]):
                with self.assertRaisesRegex(ValueError,"no verified HTTP"):
                    trace.verify_http(b"".join(altered))
        lines[4],lines[5]=lines[5],lines[4]
        with self.assertRaisesRegex(ValueError,"no verified HTTP"):
            trace.verify_http(b"".join(lines))

    def test_stream_requires_one_ordered_connection(self):
        from importlib.util import module_from_spec, spec_from_file_location
        spec=spec_from_file_location("prach_trace", Path(__file__).with_name("trace.py"))
        trace=module_from_spec(spec)
        spec.loader.exec_module(trace)
        lines=self.stream_reply.splitlines(keepends=True)
        trace.verify_stream(self.stream_reply)
        for i in range(len(lines)):
            for altered in (lines[:i]+lines[i+1:], lines[:i]+[lines[i]]+lines[i:]):
                with self.assertRaisesRegex(ValueError,"no verified TCP stream"):
                    trace.verify_stream(b"".join(altered))
        lines[4],lines[5]=lines[5],lines[4]
        with self.assertRaisesRegex(ValueError,"no verified TCP stream"):
            trace.verify_stream(b"".join(lines))

    def test_reject_incompatible_modes(self):
        for flags in [(False,False,0,True,True),(True,False,0,True,True,True),(False,False,0,True,False,True),(True,False,0,False,True),
                      (True,True,0,True,True),(True,False,20,True,True)]:
            with self.assertRaises(ValueError):
                self.run_case(*flags)

if __name__=='__main__':
    unittest.main()
