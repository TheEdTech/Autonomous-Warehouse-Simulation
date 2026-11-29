"""Opt-in Windows Wi-Fi access, plus an optional guest-only internet tunnel."""
import argparse
import base64
import hmac
from http.client import HTTPConnection, HTTPException
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import ipaddress
import secrets
import socket
import json
from threading import Event, Thread

from warehouse_web import PORT, STATIC_FILES
from warehouse_sharing import OPERATOR_GET, OPERATOR_POST, VIEWER_GET, VIEWER_POST, viewer_page
from warehouse_internet import InternetSharing
from warehouse_video import STREAM_PATHS, STREAM_TYPE

PHONE_PORT = 8766
PHONE_USER = 'forklift'
GET_PATHS = set(STATIC_FILES) | OPERATOR_GET | STREAM_PATHS


class PhoneRelay(BaseHTTPRequestHandler):
    def setup(self):
        self.request.settimeout(5)
        super().setup()

    def log_message(self, *_):
        pass

    def respond(self, status, data, kind='text/plain; charset=utf-8', extra=()):
        self.send_response(status)
        self.send_header('Content-Type', kind)
        self.send_header('Content-Length', str(len(data)))
        self.send_header('Cache-Control', 'no-store')
        self.send_header('X-Content-Type-Options', 'nosniff')
        self.send_header('Referrer-Policy', 'no-referrer')
        for key, value in extra:
            self.send_header(key, value)
        self.end_headers()
        try:
            self.wfile.write(data)
        except (BrokenPipeError, ConnectionResetError, TimeoutError):
            pass

    def local_request(self):
        origin = self.headers.get('Origin')
        if self.headers.get('Host') != self.server.phone_host or origin not in (
                None, f'http://{self.server.phone_host}'):
            self.respond(403, b'Open the phone URL printed by the Windows relay.')
            return False
        return True

    def authenticated(self):
        received = self.headers.get('Authorization', '').encode()
        if hmac.compare_digest(received, self.server.authorization):
            return True
        self.respond(401, b'Enter the temporary access code printed by the Windows relay.',
                     extra=(('WWW-Authenticate', 'Basic realm="Warehouse Control", charset="UTF-8"'),))
        return False

    def forward(self, path, body=None, guest=False):
        headers = {'Host': f'localhost:{PORT}', 'X-Warehouse-Relay': self.server.relay_id,
                   'X-Warehouse-Client': self.client_address[0],
                   'User-Agent': self.headers.get('User-Agent', '')}
        if guest and self.headers.get('Cookie'):
            headers['Cookie'] = self.headers['Cookie']
        if body is not None:
            headers['Content-Type'] = 'application/json'
        upstream = HTTPConnection('127.0.0.1', PORT, timeout=3)
        try:
            upstream.request(self.command, path, body=body, headers=headers)
            response = upstream.getresponse()
            kind = response.getheader('Content-Type', 'application/octet-stream')
            if path in STREAM_PATHS and response.status == 200 and kind == STREAM_TYPE:
                # Stream incrementally; never buffer the indefinite upstream body.
                self.send_response(200)
                self.send_header('Content-Type', kind)
                self.send_header('Cache-Control', 'no-store, private')
                self.send_header('X-Content-Type-Options', 'nosniff')
                self.send_header('Connection', 'close')
                self.end_headers()
                self.close_connection = True
                try:
                    while not self.server.ended.is_set():
                        chunk = response.read1(65536)
                        if not chunk:
                            break
                        self.wfile.write(chunk)
                        self.wfile.flush()
                except (OSError, HTTPException, TimeoutError):
                    pass
                return
            response_data = response.read()
            extra = [(key, value) for key, value in response.getheaders()
                     if key.lower() in ('content-security-policy', 'set-cookie')]
        except (OSError, HTTPException):
            self.respond(502, b'Run the warehouse dashboard in Ubuntu first.')
            return
        finally:
            upstream.close()
        self.respond(response.status, response_data, kind, extra)

    def do_GET(self):
        if not self.local_request():
            return
        path = self.path.partition('?')[0]
        if path in VIEWER_GET or viewer_page(path) or path == '/dashboard.css':
            self.forward(path, guest=True)
        elif path in GET_PATHS:
            if self.authenticated():
                self.forward(path)
        else:
            self.respond(404, b'Page not found.')

    def do_POST(self):
        if not self.local_request():
            return
        guest = self.path in VIEWER_POST
        if not guest and self.path not in OPERATOR_POST:
            self.respond(404, b'Page not found.')
            return
        if not guest and not self.authenticated():
            return
        try:
            size = int(self.headers.get('Content-Length', '0'))
            if self.headers.get_content_type() != 'application/json' or not 0 < size <= 1024:
                raise ValueError()
            body = self.rfile.read(size)
            if len(body) != size:
                raise ValueError()
        except (ValueError, TimeoutError):
            self.respond(400, b'Invalid request.')
            return
        self.forward(self.path, body, guest=guest)


def local_address():
    # Discover the Windows route's source address without sending packets.
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as route:
        route.connect(('192.0.2.1', 9))
        return route.getsockname()[0]


class PhoneServer(ThreadingHTTPServer):
    def __init__(self, address, code, port):
        super().__init__((address, port), PhoneRelay)
        self.phone_host = f'{address}:{self.server_port}'
        self.authorization = b'Basic ' + base64.b64encode(f'{PHONE_USER}:{code}'.encode())
        self.relay_id = secrets.token_urlsafe(24)
        self.internet = None
        self.ended = Event()
        self.heartbeat = Thread(target=self.announce, daemon=True)
        self.heartbeat.start()

    def register(self, path):
        upstream = HTTPConnection('127.0.0.1', PORT, timeout=2)
        try:
            public_origin = self.internet.origin() if self.internet else None
            upstream.request('POST', path, json.dumps({'address': self.phone_host, 'id': self.relay_id,
                                                       'public_origin': public_origin}),
                             {'Host': f'localhost:{PORT}', 'Content-Type': 'application/json'})
            upstream.getresponse().read()
        except (OSError, HTTPException):
            pass
        finally:
            upstream.close()

    def announce(self):
        while not self.ended.is_set():
            self.register('/api/relay/register')
            self.ended.wait(3)

    def server_close(self):
        if hasattr(self, 'ended') and not self.ended.is_set():
            self.ended.set()
            self.heartbeat.join(timeout=3)
            self.register('/api/relay/stop')
            if self.internet:
                self.internet.close()
        super().server_close()


def start_phone_server(address, code, port=PHONE_PORT):
    return PhoneServer(address, code, port)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--address', help='Windows Wi-Fi IPv4 address. Defaults to the main network adapter.')
    parser.add_argument('--internet', action='store_true',
                        help='Enable temporary HTTPS sharing for read-only guests on other networks.')
    parser.add_argument('--cloudflared', help='Optional full path to the installed cloudflared executable.')
    args = parser.parse_args()
    private_networks = ('10.0.0.0/8', '172.16.0.0/12', '192.168.0.0/16')
    try:
        address = ipaddress.IPv4Address(args.address or local_address())
    except (ValueError, OSError):
        parser.error('Pass the Windows Wi-Fi IPv4 address using --address.')
    if not any(address in ipaddress.IPv4Network(network) for network in private_networks):
        parser.error('Choose a private Wi-Fi IPv4 address using --address.')
    code = secrets.token_urlsafe(12)
    with start_phone_server(str(address), code) as server:
        if args.internet:
            try:
                server.internet = InternetSharing(PORT, args.cloudflared)
            except (RuntimeError, OSError) as exc:
                print(f'Internet sharing could not start: {exc}', flush=True)
                print('Local Wi-Fi sharing is still available.', flush=True)
        print(f'Open on your phone  http://{server.phone_host}', flush=True)
        print(f'Username  {PHONE_USER}\nTemporary password  {code}', flush=True)
        print('Use a trusted Wi-Fi network. Press Ctrl+C to stop phone access.', flush=True)
        print('Sign in as the operator, then choose Share live view to invite viewers.', flush=True)
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            pass


if __name__ == '__main__':
    main()
