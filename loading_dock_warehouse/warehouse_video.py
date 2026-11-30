"""Bounded latest-frame encoding for the simulated warehouse camera dashboard."""
from collections import deque
from io import BytesIO
from threading import BoundedSemaphore, Condition, Thread
from types import SimpleNamespace
import time

PROFILES = {
    'economy': dict(width=320, height=180, fps=20, stream=False),
    # Match the sensor workload of the successful isolated V2 navigation
    # test, while retaining continuous JPEG streams for web and mobile.
    'compact': dict(width=320, height=180, fps=20, driving_fps=15, stream=True),
    'balanced': dict(width=854, height=480, fps=30, stream=True),
    'hd': dict(width=1280, height=720, fps=30, stream=True),
    'hd60': dict(width=1280, height=720, fps=60, stream=True),
}


def camera_render_settings(quality, *, reduced_graphics=False):
    """Return width, height, fork FPS and driving FPS in simulation time."""
    profile = PROFILES[quality]
    if quality in ('economy', 'compact'):
        rates = (16, 10) if reduced_graphics else (20, 15)
    else:
        rates = (profile['fps'], profile['fps'])
    return profile['width'], profile['height'], *rates
STREAM_PATHS = {'/api/stream/driving', '/api/stream/fork'}
BOUNDARY = 'warehouse-frame'
STREAM_TYPE = f'multipart/x-mixed-replace; boundary={BOUNDARY}'


def frame_jpeg(message):
    from PIL import Image
    width, height, stride = message.width, message.height, message.step
    if (message.encoding not in ('rgb8', 'bgr8') or width <= 0 or height <= 0
            or width > 1920 or height > 1080 or stride < width * 3
            or len(message.data) != stride * height):
        raise ValueError('Unsupported camera image layout')
    rgb = Image.frombytes('RGB', (width, height), bytes(message.data), 'raw',
                          'RGB' if message.encoding == 'rgb8' else 'BGR', stride, 1)
    out = BytesIO()
    rgb.save(out, format='JPEG', quality=85, subsampling=0)
    return out.getvalue()


def gazebo_rgb(sample):
    """Adapt a native Gazebo RGB image without a ROS message round trip."""
    enum = sample.DESCRIPTOR.fields_by_name['pixel_format_type'].enum_type
    pixel_type = enum.values_by_number.get(sample.pixel_format_type)
    encoding = {'RGB_INT8': 'rgb8', 'BGR_INT8': 'bgr8'}.get(
        pixel_type.name if pixel_type is not None else None)
    if encoding is None:
        raise ValueError('Unsupported Gazebo RGB format')
    return SimpleNamespace(width=sample.width, height=sample.height,
                           step=sample.step or sample.width * 3,
                           encoding=encoding, data=sample.data)


class VideoHub:
    """One latest-frame mailbox and one encoder per camera; never queue history."""
    def __init__(self, quality):
        from PIL import Image  # Fail clearly before the simulation is started.
        self.profile = PROFILES[quality]
        self.condition = Condition()
        self.closed = False
        self.pending = {}
        self.frames = {}
        self.recent = {name: deque() for name in ('driving', 'fork')}
        self.next_seq = 0
        self.capacity = BoundedSemaphore(8)
        self.workers = [Thread(target=self.encode, args=(name,), daemon=True,
                               name=f'warehouse-camera-{name}') for name in self.recent]
        for worker in self.workers:
            worker.start()

    def receive(self, name, message, *, native=False):
        with self.condition:
            if not self.closed and name in self.recent:
                self.pending[name] = (time.monotonic(), message, native)
                self.condition.notify_all()

    def encode(self, name):
        interval = 1. / self.profile['fps']
        next_frame = 0.
        while True:
            with self.condition:
                while not self.closed and name not in self.pending:
                    self.condition.wait()
                if self.closed:
                    return
                delay = next_frame - time.monotonic()
                if delay > 0:
                    self.condition.wait(delay)
                    continue
                captured, message, native = self.pending.pop(name)
            started = time.monotonic()
            try:
                if native:
                    message = gazebo_rgb(message)
                jpeg = frame_jpeg(message)
            except (ValueError, OSError):
                continue
            now = time.monotonic()
            next_frame = max(started + interval, now)
            with self.condition:
                if self.closed:
                    return
                self.next_seq += 1
                self.frames[name] = (self.next_seq, captured, jpeg, message.width, message.height)
                window = self.recent[name]
                window.append(now)
                while window and window[0] < now - 2.:
                    window.popleft()
                self.condition.notify_all()

    def latest(self, name):
        with self.condition:
            frame = self.frames.get(name)
            return frame if frame and time.monotonic() - frame[1] < 3. else None

    def wait_next(self, name, after, timeout=3.):
        deadline = time.monotonic() + timeout
        with self.condition:
            while not self.closed:
                frame = self.frames.get(name)
                if frame and frame[0] > after and time.monotonic() - frame[1] < 3.:
                    return frame
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    return None
                self.condition.wait(remaining)
        return None

    def stats(self):
        now = time.monotonic()
        with self.condition:
            result = {}
            for name, window in self.recent.items():
                while window and window[0] < now - 2.:
                    window.popleft()
                frame = self.frames.get(name)
                fresh = bool(frame and now - frame[1] < 3.)
                fps = (len(window)-1) / (window[-1]-window[0]) if len(window)>1 else 0.
                result[name] = dict(fresh=fresh, fps=round(fps,1) if fresh else 0.,
                                    width=frame[3] if frame else 0, height=frame[4] if frame else 0)
            return result

    def close(self):
        with self.condition:
            self.closed = True
            self.pending.clear()
            self.condition.notify_all()
        for worker in self.workers:
            worker.join(timeout=1.)
