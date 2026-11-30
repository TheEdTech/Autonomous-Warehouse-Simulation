"""Opt-in Windows Wi-Fi access, plus an optional guest-only internet tunnel."""
import argparse
import base64
import hmac
from hashlib import blake2s
from http.client import HTTPConnection, HTTPException
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from io import BytesIO
import ipaddress
import secrets
import socket
import json
from threading import Condition, Event, Lock, Thread
import time

from warehouse_web import PORT, STATIC_FILES
from warehouse_sharing import OPERATOR_GET, OPERATOR_POST, VIEWER_GET, VIEWER_POST, viewer_page
from warehouse_internet import InternetSharing
from warehouse_video import BOUNDARY, STREAM_PATHS, STREAM_TYPE

PHONE_PORT = 8766
PHONE_USER = 'forklift'
GET_PATHS = set(STATIC_FILES) | OPERATOR_GET | STREAM_PATHS
CAMERA_PATHS = {'/api/camera/driving', '/api/camera/fork'}
PHONE_FPS = 20
PHONE_SIZE = (854, 480)
PHONE_FRAME_MAX_AGE = 1.5
PHONE_FEED_IDLE = 8.0
PHONE_NEXT_FRAME_WAIT = .5


class PhoneCameraCache:
    """Keep just the latest compressed frame per feed on Windows."""
    def __init__(self, mode):
        self.mode = mode
        self.frames = {}
        self.locks = {path: Lock() for path in CAMERA_PATHS}

    def prepare(self, path, data):
        with self.locks[path]:
            previous = self.frames.get(path)
            if previous and data == previous[0]:
                return previous[1:]
            output = data
            if self.mode == 'smooth':
                from PIL import Image
                with Image.open(BytesIO(data)) as image:
                    if image.width > PHONE_SIZE[0] or image.height > PHONE_SIZE[1]:
                        image.thumbnail(PHONE_SIZE, Image.Resampling.BILINEAR)
                        buffer = BytesIO()
                        if image.mode != 'RGB':
                            image = image.convert('RGB')
                        image.save(buffer, format='JPEG', quality=78, subsampling=2)
                        output = buffer.getvalue()
            token = blake2s(data, digest_size=12).hexdigest()
            self.frames[path] = (data, output, token)
            return output, token


def read_stream_frame(response):
    """Read one bounded JPEG part from the local dashboard MJPEG stream."""
    boundary = response.readline(512)
    if not boundary:
        return None
    if boundary != f'--{BOUNDARY}\r\n'.encode('ascii'):
        raise ValueError('Invalid camera stream boundary')
    headers = {}
    for _ in range(12):
        line = response.readline(512)
        if line == b'\r\n':
            break
        if not line or not line.endswith(b'\r\n'):
            raise ValueError('Invalid camera stream header')
        name, sep, value = line.partition(b':')
        if not sep:
            raise ValueError('Invalid camera stream header')
        headers[name.lower()] = value.strip()
    else:
        raise ValueError('Too many camera stream headers')
    length = int(headers.get(b'content-length', b'0'))
    if headers.get(b'content-type') != b'image/jpeg' or not 0 < length <= 8 * 1024 * 1024:
        raise ValueError('Invalid camera frame size or format')
    data = response.read(length)
    if len(data) != length or response.read(2) != b'\r\n':
        raise ValueError('Incomplete camera frame')
    return data


class PhoneCameraFeed:
    """One local upstream connection per active camera; serve cached frames instantly."""
    def __init__(self, path, cache, ended):
        self.path = path
        self.stream_path = '/api/stream/' + path.rsplit('/', 1)[1] + '?phone=1'
        self.cache = cache
        self.ended = ended
        self.lock = Lock()
        self.condition = Condition(self.lock)
        self.latest = None
        self.last_request = 0.
        self.worker = None

    def request(self, after=None, wait=0.):
        """Return the next distinct fresh frame, or the current one on timeout."""
        with self.condition:
            self.last_request = time.monotonic()
            if self.worker is None and not self.ended.is_set():
                self.worker = Thread(target=self.run, daemon=True,
                                     name='phone-camera-' + self.path.rsplit('/', 1)[1])
                self.worker.start()
            deadline = time.monotonic() + wait
            while not self.ended.is_set():
                now = time.monotonic()
                fresh = self.latest if self.latest and now - self.latest[0] < PHONE_FRAME_MAX_AGE else None
                if fresh and fresh[2] != after:
                    return fresh[1:]
                remaining = deadline - now
                if remaining <= 0:
                    return fresh[1:] if fresh else None
                self.condition.wait(remaining)
            return None

    def active(self):
        with self.lock:
            return not self.ended.is_set() and time.monotonic() - self.last_request < PHONE_FEED_IDLE

    def run(self):
        retry = .2
        connected = False
        last_warning = 0.
        try:
            while self.active():
                upstream = HTTPConnection('127.0.0.1', PORT, timeout=2.5)
                try:
                    upstream.request('GET', self.stream_path, headers={'Host': f'localhost:{PORT}'})
                    response = upstream.getresponse()
                    if response.status != 200 or response.getheader('Content-Type') != STREAM_TYPE:
                        raise ValueError('Camera stream not ready')
                    while self.active():
                        data = read_stream_frame(response)
                        if data is None:
                            break
                        received = time.monotonic()
                        jpeg, token = self.cache.prepare(self.path, data)
                        with self.condition:
                            self.latest = received, jpeg, token
                            self.condition.notify_all()
                        if not connected:
                            print(f'Phone cam {self.path.rsplit("/", 1)[1]}: receiving video', flush=True)
                            connected = True
                        retry = .2
                except (OSError, HTTPException, ValueError) as exc:
                    # Temporary loss: retry without involving phone requests.
                    if self.active() and time.monotonic() - last_warning >= 5.:
                        print(f'Phone cam {self.path.rsplit("/", 1)[1]}: reconnecting ({type(exc).__name__})',
                              flush=True)
                        last_warning = time.monotonic()
                finally:
                    upstream.close()
                    connected = False
                if self.active():
                    self.ended.wait(retry)
                    retry = min(1., retry * 2)
        finally:
            with self.lock:
                self.worker = None

    def close(self):
        with self.condition:
            self.condition.notify_all()
            worker = self.worker
        if worker is not None:
            worker.join(timeout=3.)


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

    def latest_camera(self, path):
        after = self.headers.get('X-Warehouse-After')
        wait = PHONE_NEXT_FRAME_WAIT if self.headers.get('X-Warehouse-Next') == '1' else 0.
        frame = self.server.camera_feeds[path].request(after, wait)
        if frame is None:
            self.respond(204, b'', 'image/jpeg', [('X-Warehouse-Camera-State', 'waiting')])
            return
        jpeg, token = frame
        extra = [('X-Warehouse-Frame', token)]
        if after == token:
            self.respond(204, b'', 'image/jpeg', extra)
        else:
            self.respond(200, jpeg, 'image/jpeg', extra)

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
        if not guest and self.server.camera_mode != 'stream' and response.status == 200:
            if path == '/api/state' and kind.startswith('application/json'):
                try:
                    state = json.loads(response_data)
                    camera = state.get('camera', {})
                    if camera.get('stream'):
                        camera['phone_mode'] = self.server.camera_mode
                        camera['phone_delivery'] = 'next-frame'
                        camera['phone_fps'] = min(PHONE_FPS, camera['fps'])
                        camera['phone_height'] = (min(PHONE_SIZE[1], camera['height'])
                                                  if self.server.camera_mode == 'smooth'
                                                  else camera['height'])
                        response_data = json.dumps(state).encode()
                except (ValueError, TypeError, KeyError):
                    pass
            elif path in CAMERA_PATHS and kind == 'image/jpeg':
                try:
                    response_data, token = self.server.camera_cache.prepare(path, response_data)
                except (OSError, ValueError):
                    self.respond(502, b'Camera frame could not be decoded.')
                    return
                extra.append(('X-Warehouse-Frame', token))
                if self.headers.get('X-Warehouse-After') == token:
                    self.respond(204, b'', kind, extra)
                    return
        self.respond(response.status, response_data, kind, extra)

    def do_GET(self):
        if not self.local_request():
            return
        path = self.path.partition('?')[0]
        if path in VIEWER_GET or viewer_page(path) or path == '/dashboard.css':
            self.forward(path, guest=True)
        elif path in GET_PATHS:
            if self.authenticated():
                if (path in CAMERA_PATHS and self.server.camera_mode != 'stream'
                        and self.headers.get('X-Warehouse-Latest') == '1'):
                    self.latest_camera(path)
                else:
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
    def __init__(self, address, code, port, camera_mode='smooth'):
        if camera_mode == 'smooth':
            from PIL import Image  # Fail before binding if optional encoder is missing.
        super().__init__((address, port), PhoneRelay)
        self.camera_mode = camera_mode
        self.camera_cache = PhoneCameraCache(camera_mode)
        self.phone_host = f'{address}:{self.server_port}'
        self.authorization = b'Basic ' + base64.b64encode(f'{PHONE_USER}:{code}'.encode())
        self.relay_id = secrets.token_urlsafe(24)
        self.internet = None
        self.ended = Event()
        self.camera_feeds = {path: PhoneCameraFeed(path, self.camera_cache, self.ended)
                             for path in CAMERA_PATHS}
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
            for feed in self.camera_feeds.values():
                feed.close()
            self.heartbeat.join(timeout=3)
            self.register('/api/relay/stop')
            if self.internet:
                self.internet.close()
        super().server_close()


def start_phone_server(address, code, port=PHONE_PORT, *, camera_mode='smooth'):
    return PhoneServer(address, code, port, camera_mode)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--address', help='Windows Wi-Fi IPv4 address. Defaults to the main network adapter.')
    parser.add_argument('--internet', action='store_true',
                        help='Enable temporary HTTPS sharing for read-only guests on other networks.')
    parser.add_argument('--cloudflared', help='Optional full path to the installed cloudflared executable.')
    parser.add_argument('--camera-mode', choices=['smooth', 'hd', 'stream'], default='smooth',
                        help='Phone camera delivery: smooth (480p latest frame), hd (original resolution latest frame), or stream (original MJPEG).')
    args = parser.parse_args()
    private_networks = ('10.0.0.0/8', '172.16.0.0/12', '192.168.0.0/16')
    try:
        address = ipaddress.IPv4Address(args.address or local_address())
    except (ValueError, OSError):
        parser.error('Pass the Windows Wi-Fi IPv4 address using --address.')
    if not any(address in ipaddress.IPv4Network(network) for network in private_networks):
        parser.error('Choose a private Wi-Fi IPv4 address using --address.')
    code = secrets.token_urlsafe(12)
    try:
        phone_server = start_phone_server(str(address), code, camera_mode=args.camera_mode)
    except ImportError:
        parser.error('Smooth camera mode requires Pillow. Run python -m pip install Pillow, or use --camera-mode hd.')
    with phone_server as server:
        if args.internet:
            try:
                server.internet = InternetSharing(PORT, args.cloudflared)
            except (RuntimeError, OSError) as exc:
                print(f'Internet sharing could not start: {exc}', flush=True)
                print('Local Wi-Fi sharing is still available.', flush=True)
        print(f'Open on your phone  http://{server.phone_host}', flush=True)
        print(f'Username  {PHONE_USER}\nTemporary password  {code}', flush=True)
        print(f'Phone camera mode: {args.camera_mode.upper()}', flush=True)
        print('Use a trusted Wi-Fi network. Press Ctrl+C to stop phone access.', flush=True)
        print('Sign in as the operator, then choose Share live view to invite viewers.', flush=True)
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            pass


if __name__ == '__main__':
    main()
