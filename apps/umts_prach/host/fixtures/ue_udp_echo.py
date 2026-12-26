#!/usr/bin/env python3
"""Single-use two-byte UDP echo on the isolated s31-echo namespace only."""
import socket, time, ipaddress
net=ipaddress.ip_network("192.168.99.0/24")


def serve():
    until=time.monotonic()+900
    with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as s:
        s.bind(("192.0.2.2",39031))
        print("S31 echo ready on 192.0.2.2 port 39031",flush=True)
        while time.monotonic()<until:
            s.settimeout(until-time.monotonic())
            try:
                msg,addr=s.recvfrom(3)
            except socket.timeout:
                break
            if len(msg)==2 and ipaddress.ip_address(addr[0]) in net and addr[1]==39032:
                s.sendto(msg,addr)
                print("S31 UDP echo returned two bytes to",addr,flush=True)
                break


if __name__ == '__main__':
    serve()
