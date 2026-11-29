"""Expiring, read-only viewer sessions for local and internet invitations."""
import ipaddress
import re
import secrets
from threading import Lock
import time

VIEWER_COOKIE = 'warehouse_viewer'
RELAY_TTL = 15
ONLINE_TTL = 8
TOKEN_PATTERN = re.compile(r'[A-Za-z0-9_-]{20,80}')
PUBLIC_ORIGIN = re.compile(r'https://[a-z0-9-]{1,63}\.trycloudflare\.com')
MAX_VIEWERS = 16

OPERATOR_GET = {'/api/state', '/api/camera/driving', '/api/camera/fork', '/api/share', '/api/share/qr'}
OPERATOR_POST = {'/api/mission', '/api/share/create', '/api/share/revoke', '/api/share/disconnect'}
VIEWER_GET = {'/viewer', '/viewer.js', '/api/viewer/state', '/api/viewer/camera/driving', '/api/viewer/camera/fork'}
VIEWER_POST = {'/api/viewer/join'}


def viewer_page(path):
    return path == '/viewer' or (
        path.startswith('/view/') and TOKEN_PATTERN.fullmatch(path[6:]) is not None)


def device_type(user_agent):
    for marker, name in (('Android', 'Android'), ('iPhone', 'iPhone'), ('iPad', 'iPad'),
                         ('Windows', 'Windows'), ('Macintosh', 'Mac'), ('Linux', 'Linux')):
        if marker in user_agent:
            return name
    return 'Browser'


class Sharing:
    def __init__(self):
        self.lock = Lock()
        self.relay_id = None
        self.relay_address = None
        self.public_origin = None
        self.relay_seen = 0.
        self.link = None
        self.scope = None
        self.expires_at = 0.
        self.viewers = {}
        self.operators = {}

    def _end(self):
        self.link = None
        self.scope = None
        self.expires_at = 0.
        self.viewers.clear()

    def _relay_online(self):
        return self.relay_id is not None and time.monotonic() - self.relay_seen <= RELAY_TTL

    def _expire(self):
        if self.link and (not self._relay_online() or time.time() >= self.expires_at
                          or (self.scope == 'internet' and not self.public_origin)):
            self._end()

    def register(self, address, relay_id, public_origin=None):
        if not isinstance(address, str) or not isinstance(relay_id, str) or not TOKEN_PATTERN.fullmatch(relay_id):
            raise ValueError('Invalid relay registration.')
        host, colon, port = address.rpartition(':')
        ip = ipaddress.IPv4Address(host)
        if not colon or not port.isdecimal() or not 0 < int(port) <= 65535 or not ip.is_private:
            raise ValueError('Invalid relay address.')
        if public_origin is not None and (not isinstance(public_origin, str)
                                          or not PUBLIC_ORIGIN.fullmatch(public_origin)):
            raise ValueError('Invalid public viewer address.')
        with self.lock:
            if relay_id != self.relay_id or address != self.relay_address or not self._relay_online():
                self._end()
            if self.scope == 'internet' and self.public_origin != public_origin:
                self._end()
            self.relay_id = relay_id
            self.relay_address = address
            self.public_origin = public_origin
            self.relay_seen = time.monotonic()

    def stop_relay(self, relay_id):
        with self.lock:
            if relay_id == self.relay_id:
                self.relay_id = None
                self.relay_address = None
                self.public_origin = None
                self._end()

    def create(self, minutes, scope='local'):
        if type(minutes) is not int or not 1 <= minutes <= 240:
            raise ValueError('Choose an expiry between 1 and 240 minutes.')
        if scope not in ('local', 'internet'):
            raise ValueError('Choose local Wi-Fi or internet sharing.')
        with self.lock:
            if not self._relay_online():
                raise RuntimeError('Start the Windows phone relay to share the live view.')
            if scope == 'internet' and not self.public_origin:
                raise RuntimeError('Start warehouse_phone.py --internet and wait for the HTTPS tunnel.')
            self._end()
            self.link = secrets.token_urlsafe(24)
            self.scope = scope
            self.expires_at = time.time() + minutes * 60

    def revoke(self):
        with self.lock:
            self._end()

    def disconnect(self, device_id):
        if not isinstance(device_id, str):
            raise ValueError('Choose a viewer.')
        with self.lock:
            self._expire()
            for token, device in list(self.viewers.items()):
                if device['id'] == device_id:
                    del self.viewers[token]
                    return
            raise ValueError('That viewer has already been disconnected.')

    def _device(self, name, kind, access):
        now = time.time()
        return {'id': secrets.token_urlsafe(18), 'name': name, 'type': kind, 'access': access,
                'connected_at': now, 'last_seen': now}

    def note_operator(self, relay_id, peer, user_agent):
        with self.lock:
            remote = relay_id and relay_id == self.relay_id
            kind = device_type(user_agent)
            identity = (peer if remote else 'local', user_agent[:300])
            if identity not in self.operators:
                name = f'{kind} operator' if remote else 'PC browser'
                self.operators[identity] = self._device(name, kind, 'operator')
            self.operators[identity]['last_seen'] = time.time()

    def join(self, share_token, name, user_agent, scope='local'):
        if not isinstance(name, str) or not 1 <= len(name.strip()) <= 40 or not name.isprintable():
            raise ValueError('Enter a name (1–40 characters).')
        with self.lock:
            self._expire()
            if (not self.link or self.scope != scope or not isinstance(share_token, str)
                    or not TOKEN_PATTERN.fullmatch(share_token)
                    or not secrets.compare_digest(share_token, self.link)):
                raise PermissionError('The sharing link has expired or been revoked.')
            if len(self.viewers) >= MAX_VIEWERS:
                raise RuntimeError('Viewer limit reached. Ask the operator to disconnect an unused session.')
            token = secrets.token_urlsafe(32)
            self.viewers[token] = self._device(name.strip(), device_type(user_agent), 'viewer')
            self.viewers[token]['connection'] = scope
            return token

    def authorized(self, token, scope='local'):
        with self.lock:
            self._expire()
            device = self.viewers.get(token)
            if device is None or scope != self.scope:
                return False
            device['last_seen'] = time.time()
            return True

    def url(self):
        with self.lock:
            self._expire()
            return self._url()

    def _url(self):
        if not self.link:
            return None
        base = self.public_origin if self.scope == 'internet' else f'http://{self.relay_address}'
        return f'{base}/view/{self.link}'

    def state(self):
        with self.lock:
            self._expire()
            now = time.time()
            devices = [dict(device, online=now - device['last_seen'] <= ONLINE_TTL)
                       for device in (*self.operators.values(), *self.viewers.values())]
            return {'relay_available': self._relay_online(),
                    'internet_available': self._relay_online() and self.public_origin is not None,
                    'scope': self.scope, 'link': self._url(),
                    'expires_at': self.expires_at, 'devices': devices,
                    'viewers_online': sum(device['online'] for device in devices if device['access'] == 'viewer')}
