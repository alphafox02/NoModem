# SPDX-License-Identifier: AGPL-3.0-or-later
"""Record UART0 independently of USB-JTAG and verify the two ports share a board."""
import os,serial,time,sys,pathlib,threading
from read import link,query,capture
from one import main

def track(port,log,stop):
    with (pathlib.Path(log.name).parent/'uart-time.log').open('x') as times:
        while not stop.is_set():
            data=port.read(max(1,port.in_waiting))
            if data:
                print(f'{time.time():.6f}',repr(data),file=times,flush=True)
                log.write(data)
                log.flush()

def verify_stream(reply):
    """Require one ordered exchange, ignoring interspersed PHY diagnostics."""
    expected=[b'TCP_SYN result=0',b'TCP_CONNECTED next_dl=2']
    total=0
    for i,n in enumerate((4,12,32,48,64,96),1):
        total+=n
        expected.append(f'TCP_ROUND index={i} bytes={n} total={total}'.encode())
    expected.extend([b'TCP_ECHO matched=256 eof=1',b'TCP_FINAL_ACK tx=0',b'TCP_RESULT rc=0'])
    markers=tuple(x.split()[0] for x in expected)
    if [line for line in reply.splitlines() if line.startswith(markers)]!=expected:
        raise ValueError('no verified TCP stream and close')

def verify_http(reply):
    expected=[b'TCP_SYN result=0',b'TCP_CONNECTED next_dl=2']
    expected.extend(f'HTTP_GET index={i} status=200 body=20 verified=1'.encode() for i in range(1,17))
    expected.extend([b'HTTP_DONE requests=16 eof=1',b'TCP_FINAL_ACK tx=0',b'TCP_RESULT rc=0'])
    markers=(b'TCP_SYN ',b'TCP_CONNECTED ',b'HTTP_',b'TCP_FINAL_ACK ',b'TCP_RESULT ')
    if [line for line in reply.splitlines() if line.startswith(markers)]!=expected:
        raise ValueError('no verified HTTP series and close')

def trace(args):
    out=pathlib.Path(args[1])
    out.mkdir(exist_ok=False)
    stop=threading.Event()
    aux=serial.Serial(port=None,baudrate=115200,timeout=.03,exclusive=True)
    aux.dtr=aux.rts=False
    aux.port=os.environ['UART']
    aux.open()
    try:
        with (out/'uart.log').open('wb') as log:
            monitor=threading.Thread(target=track,args=(aux,log,stop),daemon=True)
            monitor.start()
            # The wired firmware also negotiates Ethernet during boot.
            time.sleep(6.5 if args[3:] == ["--one-wired-conducted-test"] else 1.6)
            try:
                with link() as p:
                    print(query(p,'stat')[-160:],flush=True)
                    print(query(p,'trace')[-100:],flush=True)
                    time.sleep(.15)
                    if b'PR0' not in (out/'uart.log').read_bytes():
                        raise ValueError('Missing progress marker on second UART')
                    print('Verified UART0 marker',flush=True)
                    modes={'--one-short-conducted-test':(True,0),
                           '--one-full-conducted-test':(False,0),
                           '--one-full-shift20-conducted-test':(False,20)}
                    if len(args)==4 and args[3]=='--listen-aich':
                        main(p,out,args[2],False,False,0,True)
                    elif len(args)==4 and args[3]=='--one-full-aich-conducted-test':
                        main(p,out,args[2],True,False,0,True)
                    elif len(args)==4 and args[3]=='--one-turnaround-conducted-test':
                        main(p,out,args[2],True,False,0,True,True)
                    elif len(args)==4 and args[3]=='--one-registration-conducted-test':
                        main(p,out,args[2],True,False,0,True,False,True)
                    elif len(args)==4 and args[3] in ('--one-relay-conducted-test','--one-sensor-conducted-test'):
                        import relay
                        if b'FACH armed=1 relay=1 max=52 turns=8 release=1' not in query(p,'arm-relay').splitlines():
                            raise ValueError('relay lab test unavailable')
                        relay.run(p,out,args[2],main,simulated=args[3]=='--one-relay-conducted-test')
                    elif len(args)==4 and args[3]=='--one-wired-conducted-test':
                        import relay
                        if b'FACH armed=1 wired=1 max=52 turns=8 release=1' not in query(p,'arm-relay').splitlines():
                            raise ValueError('wired build and active Ethernet link required')
                        print('WIRED_READY start sensor.py now',flush=True)
                        reply=main(p,out,args[2],True,False,0,True,False,True,message_timeout=60)
                        turns=relay.verify_wired(reply)
                        print(f'WIRED_FORWARDED count={turns} released=1',flush=True)
                    elif len(args)==4 and args[3]=='--one-release-conducted-test':
                        if b'FACH armed=1 complete=1 packet=1 public=1 security=1 attach=1 pdp=1 dch=1 train=1 data=1 http=1 rounds=16 release=1' not in query(p,'arm-release').splitlines():
                            raise ValueError('release lab test unavailable')
                        reply=main(p,out,args[2],True,False,0,True,False,True,message_timeout=60)
                        verify_http(reply)
                        release=[x for x in reply.splitlines() if x.startswith(b'RRC_RELEASE ')]
                        if release!=[b'RRC_RELEASE command=0',b'RRC_RELEASE verified=1',b'RRC_RELEASE result=0']:
                            raise ValueError('no verified RRC release response')
                    elif len(args)==4 and args[3]=='--one-http-conducted-test':
                        if b'FACH armed=1 complete=1 packet=1 public=1 security=1 attach=1 pdp=1 dch=1 train=1 data=1 http=1 rounds=16' not in query(p,'arm-http').splitlines():
                            raise ValueError('http lab test unavailable')
                        reply=main(p,out,args[2],True,False,0,True,False,True,message_timeout=60)
                        verify_http(reply)
                    elif len(args)==4 and args[3]=='--one-stream-conducted-test':
                        if b'FACH armed=1 complete=1 packet=1 public=1 security=1 attach=1 pdp=1 dch=1 train=1 data=1 tcp=1 rounds=6' not in query(p,'arm-stream').splitlines():
                            raise ValueError('stream lab test unavailable')
                        reply=main(p,out,args[2],True,False,0,True,False,True)
                        verify_stream(reply)
                    elif len(args)==4 and args[3]=='--one-tcp-conducted-test':
                        if b'FACH armed=1 complete=1 packet=1 public=1 security=1 attach=1 pdp=1 dch=1 train=1 data=1 tcp=1' not in query(p,'arm-tcp').splitlines():
                            raise ValueError('tcp lab test unavailable')
                        reply=main(p,out,args[2],True,False,0,True,False,True)
                        lines=reply.splitlines()
                        if (b'TCP_SYN result=0' not in lines or
                            not any(x.startswith(b'TCP_CONNECTED next_dl=') for x in lines) or
                            b'TCP_ECHO matched=4 eof=1' not in lines or
                            b'TCP_FINAL_ACK tx=0' not in lines or b'TCP_RESULT rc=0' not in lines):
                            raise ValueError('no verified TCP echo and close')
                    elif len(args)==4 and args[3]=='--one-dns-conducted-test':
                        if b'FACH armed=1 complete=1 packet=1 public=1 security=1 attach=1 pdp=1 dch=1 train=1 data=1 dns=1' not in query(p,'arm-dns').splitlines():
                            raise ValueError('dns lab test unavailable')
                        reply=main(p,out,args[2],True,False,0,True,False,True)
                        lines=reply.splitlines()
                        if (b'DNS_QUERY name=s31.test bytes=54 result=0' not in lines or
                            b'DNS_REPLY bytes=70 result=0' not in lines or
                            b'DNS_RESOLVED name=s31.test ipv4=192.0.2.2 blocks=3' not in lines or
                            b'DNS_STATUS tx=0' not in lines):
                            raise ValueError('no verified DNS resolution')
                    elif len(args)==4 and args[3]=='--one-segments-conducted-test':
                        if b'FACH armed=1 complete=1 packet=1 public=1 security=1 attach=1 pdp=1 dch=1 train=1 data=1 udp=1 segments=4' not in query(p,'arm-segments').splitlines():
                            raise ValueError('segments lab test unavailable')
                        reply=main(p,out,args[2],True,False,0,True,False,True)
                        lines=reply.splitlines()
                        if (lines.count(b'UDP_RECV matched=1 result=0')!=4 or
                            b'UDP_SERIES matched=4 planned=4 result=0' not in lines or
                            b'UDP_STATUS tx=0' not in lines):
                            raise ValueError('no verified UDP segment series')
                    elif len(args)==4 and args[3]=='--one-udp-conducted-test':
                        if b'FACH armed=1 complete=1 packet=1 public=1 security=1 attach=1 pdp=1 dch=1 train=1 data=1 udp=1' not in query(p,'arm-udp').splitlines():
                            raise ValueError('udp lab test unavailable')
                        reply=main(p,out,args[2],True,False,0,True,False,True)
                        lines=reply.splitlines()
                        if (b'UDP_RECV matched=1 result=0' not in lines or
                            b'UDP_STATUS tx=0' not in lines):
                            raise ValueError('no verified UDP socket round trip')
                    elif len(args)==4 and args[3]=='--one-series-conducted-test':
                        if b'FACH armed=1 complete=1 packet=1 public=1 security=1 attach=1 pdp=1 dch=1 train=1 data=1 echo=1 series=10' not in query(p,'arm-series').splitlines():
                            raise ValueError('series lab test unavailable')
                        reply=main(p,out,args[2],True,False,0,True,False,True)
                        lines=reply.splitlines()
                        if (lines.count(b'ICMP_ECHO matched=1 result=0')!=10 or
                            b'ICMP_SERIES matched=10 planned=10 final_status_tx=0' not in lines):
                            raise ValueError('no verified ICMP echo reply series')
                    elif len(args)==4 and args[3]=='--one-echo-conducted-test':
                        if b'FACH armed=1 complete=1 packet=1 public=1 security=1 attach=1 pdp=1 dch=1 train=1 data=1 echo=1' not in query(p,'arm-echo').splitlines():
                            raise ValueError('echo lab test unavailable')
                        reply=main(p,out,args[2],True,False,0,True,False,True)
                        if b'ICMP_ECHO matched=1 result=0' not in reply.splitlines():
                            raise ValueError('no verified ICMP echo reply')
                    elif len(args)==4 and args[3]=='--one-data-conducted-test':
                        if b'FACH armed=1 complete=1 packet=1 public=1 security=1 attach=1 pdp=1 dch=1 train=1 data=1' not in query(p,'arm-data').splitlines():
                            raise ValueError('data lab test unavailable')
                        main(p,out,args[2],True,False,0,True,False,True)
                    elif len(args)==4 and args[3]=='--one-train-conducted-test':
                        if b'FACH armed=1 complete=1 packet=1 public=1 security=1 attach=1 pdp=1 dch=1 train=1' not in query(p,'arm-train').splitlines():
                            raise ValueError('train lab test unavailable')
                        main(p,out,args[2],True,False,0,True,False,True)
                    elif len(args)==4 and args[3]=='--one-dch-conducted-test':
                        if b'FACH armed=1 complete=1 packet=1 public=1 security=1 attach=1 pdp=1 dch=1' not in query(p,'arm-dch').splitlines():
                            raise ValueError('dch lab test unavailable')
                        main(p,out,args[2],True,False,0,True,False,True)
                    elif len(args)==4 and args[3]=='--one-pdp-conducted-test':
                        if b'FACH armed=1 complete=1 packet=1 public=1 security=1 attach=1 pdp=1' not in query(p,'arm-pdp').splitlines():
                            raise ValueError('pdp lab test unavailable')
                        main(p,out,args[2],True,False,0,True,False,True)
                    elif len(args)==4 and args[3]=='--one-attach-conducted-test':
                        if b'FACH armed=1 complete=1 packet=1 public=1 security=1 attach=1' not in query(p,'arm-attach').splitlines():
                            raise ValueError('attach lab test unavailable')
                        main(p,out,args[2],True,False,0,True,False,True)
                    elif len(args)==4 and args[3]=='--one-security-conducted-test':
                        if b'FACH armed=1 complete=1 packet=1 public=1 security=1' not in query(p,'arm-security').splitlines():
                            raise ValueError('security lab test unavailable')
                        main(p,out,args[2],True,False,0,True,False,True)
                    elif len(args)==4 and args[3]=='--one-public-sim-conducted-test':
                        if b'FACH armed=1 complete=1 packet=1 public=1' not in query(p,'arm-public-sim').splitlines():
                            raise ValueError('public lab test unavailable')
                        main(p,out,args[2],True,False,0,True,False,True)
                    elif len(args)==4 and args[3]=='--one-packet-conducted-test':
                        if b'FACH armed=1 complete=1 packet=1' not in query(p,'arm-packet').splitlines():
                            raise ValueError('packet mode unavailable')
                        main(p,out,args[2],True,False,0,True,False,True)
                    elif len(args)==4 and args[3] in ('--one-setup-conducted-test',
                                                       '--one-complete-conducted-test'):
                        complete=args[3]=='--one-complete-conducted-test'
                        arm='arm-complete' if complete else 'arm-fach'
                        ready=f'FACH armed=1 complete={int(complete)}'.encode()
                        if ready not in query(p,arm).splitlines():
                            raise ValueError('no FACH memory')
                        reply=main(p,out,args[2],True,False,0,True,False,True)
                        import re
                        result=re.search(rb'FACH rc=(-?\d+) pages=(\d+)',reply)
                        if result:
                            folder=out/'fach'
                            folder.mkdir()
                            for page in range(int(result[2])):
                                capture(p,folder,f'fach {page}')
                            print('FACH pages saved',int(result[2]),flush=True)
                    elif len(args)==4 and args[3] in modes:
                        print(f'PREFLIGHT host_unix={time.time():.6f} tx=idle',flush=True)
                        main(p,out,args[2],True,*modes[args[3]])
            finally:
                time.sleep(2)
                stop.set()
                monitor.join(1)
    finally:
        aux.close()

if __name__=='__main__': trace(sys.argv)
