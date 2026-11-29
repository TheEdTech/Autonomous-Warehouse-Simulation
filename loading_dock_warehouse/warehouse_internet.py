"""Optional HTTPS guest tunnel, deliberately isolated from the operator relay."""
import http.client
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import re
import shutil
import subprocess
from threading import BoundedSemaphore, Lock, Thread

from warehouse_sharing import PUBLIC_ORIGIN, VIEWER_GET, VIEWER_POST, viewer_page


class GuestHandler(BaseHTTPRequestHandler):
    def setup(self):
        self.request.settimeout(5)
        super().setup()

    def log_message(self, *_):
        # Do not log invitation URLs (they contain a bearer secret).
        pass

    def respond(self, status, data, kind='text/plain; charset=utf-8', extra=()):
        self.send_response(status)
        self.send_header('Content-Type', kind)
        self.send_header('Content-Length', str(len(data)))
        self.send_header('Cache-Control', 'no-store, private')
        self.send_header('Referrer-Policy', 'no-referrer')
        self.send_header('X-Content-Type-Options', 'nosniff')
        self.send_header('X-Frame-Options', 'DENY')
        self.send_header('Strict-Transport-Security', 'max-age=86400')
        self.send_header('Content-Security-Policy',
                         "default-src 'self'; img-src 'self' blob:; frame-ancestors 'none'; form-action 'self'; base-uri 'none'")
        for key, value in extra:
            self.send_header(key, value)
        self.end_headers()
        try:
            self.wfile.write(data)
        except (OSError, TimeoutError):
            pass

    def check_origin(self):
        origin = self.server.origin()
        host = origin.removeprefix('https://') if origin else ''
        request_origin = self.headers.get('Origin')
        if (not origin or self.headers.get('Host') not in (host, host + ':443')
                or self.headers.get('X-Forwarded-Proto') != 'https'
                or request_origin not in (None, origin)
                or (self.command == 'POST' and request_origin != origin)):
            self.respond(403, b'Open the HTTPS invitation supplied by your operator.')
            return False
        return True

    def forward(self, path, body=None):
        # Construct all upstream headers ourselves. Never forward Authorization,
        # Host, arbitrary routing headers, or operator registration endpoints.
        port = self.server.upstream_port
        headers = {'Host': f'localhost:{port}', 'X-Warehouse-Viewer-Transport': 'internet',
                   'User-Agent': self.headers.get('User-Agent', '')[:300]}
        if self.headers.get('Cookie'):
            headers['Cookie'] = self.headers['Cookie']
        if body is not None:
            headers['Content-Type'] = 'application/json'
        upstream = http.client.HTTPConnection('127.0.0.1', port, timeout=3)
        try:
            upstream.request(self.command, path, body=body, headers=headers)
            response = upstream.getresponse()
            data = response.read()
            kind = response.getheader('Content-Type', 'application/octet-stream')
            extra = [(key, value) for key, value in response.getheaders()
                     if key.lower() == 'set-cookie']
            self.respond(response.status, data, kind, extra)
        except (OSError, http.client.HTTPException):
            self.respond(502, b'The warehouse simulation is not connected.')
        finally:
            upstream.close()

    def do_GET(self):
        if not self.check_origin():
            return
        path = self.path.partition('?')[0]
        # Explicit allowlist: the public service has no operator routes at all.
        if path in VIEWER_GET or viewer_page(path) or path == '/dashboard.css':
            self.forward(path)
        elif path == '/':
            self.respond(200, b'Warehouse Live View. Scan a current guest QR code to enter.')
        else:
            self.respond(404, b'Page not found.')

    def do_POST(self):
        if not self.check_origin():
            return
        if self.path not in VIEWER_POST:
            self.respond(404, b'Page not found.')
            return
        try:
            size = int(self.headers.get('Content-Length', '0'))
            if (self.headers.get_content_type() != 'application/json'
                    or self.headers.get('Transfer-Encoding') or not 0 < size <= 1024):
                raise ValueError()
            body = self.rfile.read(size)
            if len(body) != size:
                raise ValueError()
        except (ValueError, OSError, TimeoutError):
            self.respond(400, b'Invalid guest request.')
            return
        self.forward(self.path, body)


class GuestGateway(ThreadingHTTPServer):
    daemon_threads = True

    def __init__(self, upstream_port, origin):
        # The one and only service exposed through cloudflared; it is not
        # reachable directly from the LAN, and its port is randomly selected.
        super().__init__(('127.0.0.1', 0), GuestHandler)
        self.upstream_port = upstream_port
        self.origin = origin
        self.capacity = BoundedSemaphore(32)

    def process_request(self, request, client_address):
        if not self.capacity.acquire(blocking=False):
            try:
                request.sendall(b'HTTP/1.1 503 Service Unavailable\r\nContent-Length: 0\r\nConnection: close\r\n\r\n')
            except OSError:
                pass
            self.shutdown_request(request)
            return
        try:
            super().process_request(request, client_address)
        except BaseException:
            self.capacity.release()
            raise

    def process_request_thread(self, request, client_address):
        try:
            super().process_request_thread(request, client_address)
        finally:
            self.capacity.release()


class InternetSharing:
    """Manage a temporary Cloudflare Quick Tunnel and its guest-only origin."""
    def __init__(self, upstream_port, executable=None):
        self.executable = executable or shutil.which('cloudflared')
        if not self.executable:
            raise RuntimeError('cloudflared not installed. Install it, reopen PowerShell, then retry --internet.')
        self.lock = Lock()
        self.public_origin = None
        self.connected = False
        self.closed = False
        self.process = None
        self.gateway = GuestGateway(upstream_port, self.origin)
        self.gateway_thread = Thread(target=self.gateway.serve_forever, daemon=True)
        self.gateway_thread.start()
        try:
            flags = getattr(subprocess, 'CREATE_NO_WINDOW', 0)
            self.process = subprocess.Popen(
                [self.executable, 'tunnel', '--url',
                 f'http://127.0.0.1:{self.gateway.server_port}', '--no-autoupdate'],
                stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                text=True, encoding='utf-8', errors='replace', creationflags=flags)
        except OSError:
            self.close()
            raise
        self.log_thread = Thread(target=self.read_tunnel, daemon=True)
        self.log_thread.start()
        print('Internet sharing: starting temporary HTTPS guest tunnel...', flush=True)

    def origin(self):
        with self.lock:
            if (self.closed or not self.connected or not self.process
                    or self.process.poll() is not None):
                return None
            return self.public_origin

    def read_tunnel(self):
        announced = False
        try:
            for line in self.process.stdout:
                match = re.search(r'https://[a-z0-9-]{1,63}\.trycloudflare\.com\b', line)
                with self.lock:
                    if match and PUBLIC_ORIGIN.fullmatch(match.group()):
                        self.public_origin = match.group()
                    if 'Registered tunnel connection' in line:
                        self.connected = True
                    ready = bool(self.public_origin and self.connected and not self.closed)
                if ready and not announced:
                    print('INTERNET VIEWER READY | Create an Internet QR in Share live view.', flush=True)
                    announced = True
                elif ' ERR ' in line or 'error=' in line.lower():
                    print('Tunnel:', line.strip(), flush=True)
        finally:
            with self.lock:
                self.connected = False
                closed = self.closed
            if not closed:
                print('Internet viewer tunnel ended. Local Wi-Fi sharing remains available.', flush=True)

    def close(self):
        with self.lock:
            if self.closed:
                return
            self.closed = True
            self.connected = False
        if self.process is not None:
            if self.process.poll() is None:
                self.process.terminate()
                try:
                    self.process.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    self.process.kill()
                    self.process.wait(timeout=3)
            if hasattr(self, 'log_thread'):
                self.log_thread.join(timeout=2)
            if self.process.stdout:
                self.process.stdout.close()
        self.gateway.shutdown()
        self.gateway.server_close()
