"""Local dashboard for a single live Gazebo forklift."""
from functools import partial
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from http.cookies import SimpleCookie, CookieError
import json
from pathlib import Path
import struct
from threading import Lock, Thread
import time
import zlib
from types import SimpleNamespace
from qrcodegen import QrCode
from warehouse_sharing import Sharing, VIEWER_COOKIE, OPERATOR_POST, VIEWER_POST, viewer_page

from warehouse_sensors import CAMERA_TOPIC, DRIVING_IMAGE_TOPIC
from warehouse_route import pickup_bay_numbers
from warehouse_video import PROFILES, STREAM_PATHS, STREAM_TYPE, BOUNDARY, VideoHub

PORT = 8765
HOST = '127.0.0.1'
ORIGINS = (f'http://{HOST}:{PORT}', f'http://localhost:{PORT}')
PARK_POSE = (-8., 2.5, 0.)
WEB_ROOT = Path(__file__).with_name('warehouse_dashboard')
STATIC_FILES = {
    '/': ('index.html', 'text/html; charset=utf-8'),
    '/dashboard.css': ('dashboard.css', 'text/css; charset=utf-8'),
    '/dashboard.js': ('dashboard.js', 'text/javascript; charset=utf-8'),
    '/share.js': ('share.js', 'text/javascript; charset=utf-8'),
}


def camera_png(message):
    """Encode an RGB8 or BGR8 ROS image, respecting row padding."""
    width, height, step = message.width, message.height, message.step
    pixels = bytes(message.data)
    if (message.encoding not in ('rgb8', 'bgr8') or not width or not height
            or step < width * 3 or len(pixels) != step * height):
        raise ValueError('Unsupported camera image layout')
    rows = []
    for start in range(0, step * height, step):
        row = pixels[start:start + width * 3]
        if message.encoding == 'bgr8':
            rgb = bytearray(len(row))
            rgb[0::3], rgb[1::3], rgb[2::3] = row[2::3], row[1::3], row[0::3]
            row = rgb
        rows.append(b'\0' + row)

    def chunk(kind, data):
        return struct.pack('>I', len(data)) + kind + data + struct.pack('>I', zlib.crc32(kind + data))

    return b''.join((
        b'\x89PNG\r\n\x1a\n',
        chunk(b'IHDR', struct.pack('>IIBBBBB', width, height, 8, 2, 0, 0, 0)),
        chunk(b'IDAT', zlib.compress(b''.join(rows), level=1)),
        chunk(b'IEND', b''),
    ))


def qr_png(link):
    code = QrCode.encode_text(link, QrCode.Ecc.MEDIUM)
    scale = 6
    width = (code.get_size() + 8) * scale
    rows = bytearray()
    for y in range(-4, code.get_size() + 4):
        row = b''.join((b'\x00' if code.get_module(x, y) else b'\xff') * 3 * scale
                       for x in range(-4, code.get_size() + 4))
        rows.extend(row * scale)
    return camera_png(SimpleNamespace(width=width, height=width, step=width * 3,
                                     encoding='rgb8', data=rows))


class Dashboard:
    def __init__(self, layout, *, camera_quality='economy'):
        self.lock = Lock()
        self.camera_quality = camera_quality
        self.video = VideoHub(camera_quality) if PROFILES[camera_quality]['stream'] else None
        self.sharing = Sharing()
        self.stations = {station['id']: station for station in layout['pickup_stations']}
        self.box_numbers = pickup_bay_numbers(self.stations.values())
        self.racks = {}
        self.bays = {}
        self.occupied = set()
        self.used_stations = set()
        self.frames = {}
        self.job = None
        self.status = 'starting'
        self.phase = None
        self.detail = 'Waiting for Gazebo and Nav2'
        heights = layout['rack_levels_m']
        for bay in layout['rack_bays']:
            rack = bay['rack']
            row = 'back' if rack.startswith('wall_rack_') else 'front'
            self.racks.setdefault(rack, {
                'id': rack, 'row': row, 'position': bay['slot_centres_xy_m'][1][1],
            })
            level = heights.index(bay['surface_height_m']) + 1
            for slot, point in enumerate(bay['slot_centres_xy_m'], 1):
                key = rack, level, slot
                self.bays[key] = (bay['reachable'], bay['surface_height_m'], point)
                if slot - 1 in bay['occupied_slots']:
                    self.occupied.add(key)
        for row in ('front', 'back'):
            racks = sorted((rack for rack in self.racks.values() if rack['row'] == row),
                           key=lambda rack: rack['position'])
            for number, rack in enumerate(racks, 1):
                rack['number'] = number

    def update(self, status, detail, phase=None):
        with self.lock:
            self.status, self.detail, self.phase = status, detail, phase

    def set_detail(self, detail):
        with self.lock:
            self.detail = detail

    def state(self):
        with self.lock:
            return {
                'status': self.status, 'detail': self.detail, 'phase': self.phase, 'job': self.job,
                'camera': dict(quality=self.camera_quality, **PROFILES[self.camera_quality],
                               feeds=self.video.stats() if self.video else {}),
                'stations': [{'id': station, 'number': self.box_numbers[station],
                              'available': station not in self.used_stations}
                             for station in self.stations],
                'racks': list(self.racks.values()),
                'slots': [{'rack': rack, 'level': level, 'slot': slot, 'height': height,
                           'available': reachable and (rack, level, slot) not in self.occupied,
                           'occupied': (rack, level, slot) in self.occupied,
                           'reachable': reachable}
                          for (rack, level, slot), (reachable, height, _) in self.bays.items()],
            }

    def submit(self, data):
        if (not isinstance(data, dict) or set(data) != {'station', 'rack', 'level', 'slot'}
                or not isinstance(data['rack'], str)
                or any(type(data[field]) is not int for field in ('station', 'level', 'slot'))):
            raise ValueError('Choose a box, rack, level and slot.')
        station = data['station']
        key = data['rack'], data['level'], data['slot']
        with self.lock:
            if self.status not in ('ready', 'complete'):
                raise RuntimeError('The forklift is busy or unavailable.')
            if station not in self.stations or station in self.used_stations:
                raise ValueError('That box is unavailable.')
            if key not in self.bays or not self.bays[key][0] or key in self.occupied:
                raise ValueError('That shelf slot is occupied or unreachable.')
            self.job = dict(data)
            self.status, self.detail, self.phase = 'queued', 'Mission accepted', 'pickup'

    def take_job(self):
        with self.lock:
            if self.status != 'queued':
                return None
            self.status = 'running'
            return self.job.copy()

    def mark_placed(self, job):
        with self.lock:
            self.used_stations.add(job['station'])
            self.occupied.add((job['rack'], job['level'], job['slot']))

    def receive_image(self, name, message):
        if self.video:
            self.video.receive(name, message)
            return
        now = time.monotonic()
        with self.lock:
            previous = self.frames.get(name)
        if previous is not None and now - previous[0] < .13:
            return
        try:
            png = camera_png(message)
        except ValueError:
            return
        with self.lock:
            self.frames[name] = now, png

    def camera(self, name):
        if self.video:
            frame = self.video.latest(name)
            return frame[2] if frame else None
        with self.lock:
            frame = self.frames.get(name)
        return frame[1] if frame and time.monotonic() - frame[0] < 3 else None

    def close(self):
        if self.video:
            self.video.close()

    def camera_type(self):
        return 'image/jpeg' if self.video else 'image/png'

    def attach_cameras(self, node):
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import Image
        for name, topic in (('driving', DRIVING_IMAGE_TOPIC), ('fork', f'{CAMERA_TOPIC}/image')):
            node.create_subscription(Image, topic, partial(self.receive_image, name), qos_profile_sensor_data)

    def run(self, node):
        node.prepare_motion()
        node.navigation.prepare()
        self.update('ready', 'Choose a box and destination')
        while True:
            node.tick()
            job = self.take_job()
            if job is None:
                continue
            station = self.stations[job['station']]
            row = self.racks[job['rack']]['row']
            _, height, shelf_xy = self.bays[job['rack'], job['level'], job['slot']]
            px, py = station['position_xy_m']
            sx, sy = shelf_xy
            pickup_approach, shelf_approach = [px - 2.7, py], [sx - 2.7, sy]

            number = self.box_numbers[job['station']]
            self.update('running', f'Navigating to Box {number}', 'pickup')
            node.travel_aisle([], pickup_approach, f'Box {number} pickup approach', pickup=True)
            node.align(pickup_approach)
            node.pick_load(station)
            self.update('running', 'Carrying to the selected shelf', 'travel')
            rack_center_y = self.bays[job['rack'], job['level'], 2][2][1]
            node.travel_aisle([], shelf_approach, f'{job["rack"]} shelf approach',
                              shelf_row=row, shelf_center_y=rack_center_y)
            self.update('running', 'Aligning with the selected slot', 'place')
            node.place_load(shelf_xy, height, shelf_approach)
            self.mark_placed(job)
            self.update('running', 'Returning to the parking bay', 'park')
            node.return_to_start([], PARK_POSE)
            self.update('complete', 'Box placed and forklift parked', 'park')


class DashboardHandler(BaseHTTPRequestHandler):
    def __init__(self, dashboard, *args, **kwargs):
        self.dashboard = dashboard
        super().__init__(*args, **kwargs)

    def setup(self):
        self.request.settimeout(5)
        super().setup()

    def log_message(self, *_):
        pass

    def send_data(self, code, kind, data, extra=()):
        self.send_response(code)
        self.send_header('Content-Type', kind)
        self.send_header('Content-Length', str(len(data)))
        self.send_header('Cache-Control', 'no-store')
        self.send_header('X-Content-Type-Options', 'nosniff')
        self.send_header('Referrer-Policy', 'no-referrer')
        self.send_header('Content-Security-Policy', "default-src 'self'; img-src 'self' blob:; frame-ancestors 'none'")
        for key, value in extra:
            self.send_header(key, value)
        self.end_headers()
        try:
            self.wfile.write(data)
        except (BrokenPipeError, ConnectionResetError):
            pass

    def json_response(self, code, payload, extra=()):
        self.send_data(code, 'application/json', json.dumps(payload).encode(), extra)

    def viewer_required(self):
        try:
            cookie = SimpleCookie(self.headers.get('Cookie', ''))
            entry = cookie.get(VIEWER_COOKIE)
            token = entry.value if entry else None
        except CookieError:
            token = None
        if self.dashboard.sharing.authorized(token, self.viewer_scope()):
            return True
        self.json_response(403, {'error': 'Viewer access has ended. Ask the operator for a new invitation.'})
        return False

    def viewer_scope(self):
        # This header is set only by the dedicated loopback internet gateway.
        # The local Wi-Fi relay never forwards client-supplied routing headers.
        return 'internet' if self.headers.get('X-Warehouse-Viewer-Transport') == 'internet' else 'local'

    def local_request(self):
        host = self.headers.get('Host')
        origin = self.headers.get('Origin')
        if f'http://{host}' in ORIGINS and (origin is None or origin == f'http://{host}'):
            return True
        self.json_response(403, {'error': 'Open the dashboard on localhost.'})
        return False

    def stream_camera(self, name):
        video = self.dashboard.video
        if video is None:
            self.send_data(404, 'text/plain', b'Stream disabled in economy profile.')
            return
        if not video.capacity.acquire(blocking=False):
            self.send_data(503, 'text/plain', b'Camera stream capacity reached.')
            return
        try:
            frame = video.wait_next(name, 0)
            if frame is None:
                self.send_data(204, 'text/plain', b'')
                return
            self.send_response(200)
            self.send_header('Content-Type', STREAM_TYPE)
            self.send_header('Cache-Control', 'no-store, private')
            self.send_header('X-Content-Type-Options', 'nosniff')
            self.send_header('Connection', 'close')
            self.end_headers()
            self.close_connection = True
            while frame and not video.closed:
                seq, _, jpeg, _, _ = frame
                header = (f'--{BOUNDARY}\r\nContent-Type: image/jpeg\r\n'
                          f'Content-Length: {len(jpeg)}\r\n\r\n').encode('ascii')
                self.wfile.write(header + jpeg + b'\r\n')
                self.wfile.flush()
                frame = video.wait_next(name, seq)
        except (OSError, TimeoutError):
            pass
        finally:
            video.capacity.release()

    def do_GET(self):
        if not self.local_request():
            return
        path = self.path.partition('?')[0]
        if path in STATIC_FILES:
            file, kind = STATIC_FILES[path]
            self.send_data(200, kind, (WEB_ROOT / file).read_bytes())
        elif path == '/api/state':
            self.dashboard.sharing.note_operator(self.headers.get('X-Warehouse-Relay'),
                                                 self.headers.get('X-Warehouse-Client'),
                                                 self.headers.get('User-Agent', ''))
            self.json_response(200, self.dashboard.state())
        elif viewer_page(path):
            self.send_data(200, 'text/html; charset=utf-8', (WEB_ROOT / 'viewer.html').read_bytes())
        elif path == '/viewer.js':
            self.send_data(200, 'text/javascript; charset=utf-8', (WEB_ROOT / 'viewer.js').read_bytes())
        elif path == '/api/share':
            self.json_response(200, self.dashboard.sharing.state())
        elif path == '/api/share/qr':
            link = self.dashboard.sharing.url()
            if not link:
                self.json_response(404, {'error': 'No active invitation.'})
            else:
                self.send_data(200, 'image/png', qr_png(link))
        elif path == '/api/viewer/state':
            if self.viewer_required():
                with self.dashboard.lock:
                    status, phase = self.dashboard.status, self.dashboard.phase
                messages = {'pickup': 'Collecting a box', 'travel': 'Carrying to the shelf',
                            'place': 'Placing the box', 'park': 'Returning to parking'}
                detail = {'starting': 'Waiting for forklift', 'ready': 'Ready for a mission',
                          'complete': 'Mission complete', 'failed': 'Mission stopped',
                          'error': 'Mission stopped', 'queued': 'Mission accepted'}.get(
                              status, messages.get(phase, 'Forklift status'))
                self.json_response(200, {'status': status, 'phase': phase, 'detail': detail})
        elif path in ('/api/viewer/camera/driving', '/api/viewer/camera/fork'):
            if self.viewer_required():
                frame = self.dashboard.camera(path.rsplit('/', 1)[1])
                self.send_data(200 if frame else 204, self.dashboard.camera_type(), frame or b'')
        elif path in STREAM_PATHS:
            self.stream_camera(path.rsplit('/', 1)[1])
        elif path in ('/api/camera/driving', '/api/camera/fork'):
            frame = self.dashboard.camera(path.rsplit('/', 1)[1])
            self.send_data(200 if frame else 204, self.dashboard.camera_type(), frame or b'')
        else:
            self.json_response(404, {'error': 'Page not found.'})

    def do_POST(self):
        if not self.local_request():
            return
        path = self.path
        if path not in OPERATOR_POST | VIEWER_POST | {'/api/relay/register', '/api/relay/stop'}:
            self.json_response(404, {'error': 'Page not found.'})
            return
        try:
            size = int(self.headers.get('Content-Length', '0'))
            if self.headers.get_content_type() != 'application/json' or not 0 < size <= 1024:
                raise ValueError('Invalid mission request.')
            data = json.loads(self.rfile.read(size))
            if not isinstance(data, dict):
                raise ValueError('Expected a JSON object.')
            sharing = self.dashboard.sharing
            if path == '/api/mission':
                self.dashboard.submit(data)
            elif path == '/api/share/create':
                sharing.create(data.get('minutes'), data.get('scope', 'local'))
            elif path == '/api/share/revoke':
                sharing.revoke()
            elif path == '/api/share/disconnect':
                sharing.disconnect(data.get('id'))
            elif path == '/api/relay/register':
                sharing.register(data.get('address'), data.get('id'), data.get('public_origin'))
            elif path == '/api/relay/stop':
                sharing.stop_relay(data.get('id'))
            elif path == '/api/viewer/join':
                scope = self.viewer_scope()
                token = sharing.join(data.get('token'), data.get('name'), self.headers.get('User-Agent', ''), scope)
                secure = '; Secure' if scope == 'internet' else ''
                self.json_response(200, {'accepted': True}, (('Set-Cookie',
                    f'{VIEWER_COOKIE}={token}; HttpOnly; SameSite=Strict; Path=/{secure}'),))
                return
        except PermissionError as exc:
            self.json_response(403, {'error': str(exc)})
        except (ValueError, UnicodeDecodeError, TimeoutError):
            message = 'Choose an available box and a reachable, empty slot.' if path == '/api/mission' else 'Invalid request. Check your selection and try again.'
            self.json_response(400, {'error': message})
        except RuntimeError as exc:
            self.json_response(409, {'error': str(exc)})
        else:
            self.json_response(202 if path == '/api/mission' else 200, {'accepted': True})


def start_dashboard(dashboard):
    server = ThreadingHTTPServer((HOST, PORT), partial(DashboardHandler, dashboard))
    Thread(target=server.serve_forever, daemon=True).start()
    return server
