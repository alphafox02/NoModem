#!/usr/bin/env python3
"""HTTP/1.1 fixture for one bounded, isolated S31 connection at a time."""
from http.server import BaseHTTPRequestHandler, HTTPServer
import ipaddress
import re
import socket
import time

class Reader(BaseHTTPRequestHandler):
    protocol_version='HTTP/1.1'
    timeout=8
    disable_nagle_algorithm=True
    count=0

    def log_message(self, *args):
        pass

    def do_GET(self):
        if (self.request_version!='HTTP/1.1' or self.headers.get_all('Host')!=['192.0.2.2:39033']
                or not re.fullmatch('/[0-9a-f]{8}',self.path) or self.count>=16
                or self.headers.get('Transfer-Encoding') or self.headers.get('Content-Length')):
            self.close_connection=True
            return
        self.count+=1
        final=self.count==16
        if final!=self.close_connection:
            self.close_connection=True
            return
        body=b'S31 online '+self.path[1:].encode('ascii')+b'\n'
        # Buffer the HTTP headers and body into one short TCP response.
        self.connection.setsockopt(socket.IPPROTO_TCP,socket.TCP_CORK,1)
        self.send_response_only(200)
        self.send_header('Content-Type','text/plain')
        self.send_header('Content-Length',str(len(body)))
        if final:
            self.send_header('Connection','close')
        self.end_headers()
        self.wfile.write(body)
        if final:
            self.connection.shutdown(socket.SHUT_WR)
        else:
            self.connection.setsockopt(socket.IPPROTO_TCP,socket.TCP_CORK,0)
        print('HTTP round',self.count,'200 OK',len(body),'bytes',flush=True)

class Server(HTTPServer):
    def verify_request(self,request,client_address):
        return ipaddress.ip_address(client_address[0]) in ipaddress.ip_network('192.168.99.0/24')

def serve():
    with Server(('192.0.2.2',39033),Reader) as server:
        print('S31 HTTP ready',flush=True)
        end=time.monotonic()+1200
        for _ in range(6):
            left=end-time.monotonic()
            if left<=0:
                break
            server.timeout=left
            server.handle_request()

if __name__=='__main__':
    serve()
