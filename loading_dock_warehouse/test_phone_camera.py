"""Offline regressions for the phone camera relay; no ROS or network required."""
from io import BytesIO
from threading import Event, Thread
from types import SimpleNamespace
from unittest import TestCase, main
from unittest.mock import Mock, patch
import time

from warehouse_phone import (PHONE_NEXT_FRAME_WAIT, PhoneCameraCache,
                             PhoneCameraFeed, PhoneRelay, read_stream_frame)
from warehouse_video import BOUNDARY, STREAM_TYPE
from warehouse_web import DashboardHandler


PATH = '/api/camera/driving'


def part(data):
    return (f'--{BOUNDARY}\r\nContent-Type: image/jpeg\r\n'
            f'Content-Length: {len(data)}\r\n\r\n').encode() + data + b'\r\n'


class PhoneCameraTests(TestCase):
    def test_bounded_multipart(self):
        stream = BytesIO(part(b'first') + part(b'latest'))
        self.assertEqual(read_stream_frame(stream), b'first')
        self.assertEqual(read_stream_frame(stream), b'latest')
        self.assertIsNone(read_stream_frame(stream))
        for bad in (b'invalid', part(b'frame')[:-1],
                    part(b'frame').replace(b'Content-Length: 5', b'Content-Length: 999999999')):
            with self.assertRaises(ValueError):
                read_stream_frame(BytesIO(bad))

    def test_latest_response_duplicate_and_stale(self):
        feed = Mock()
        handler = SimpleNamespace(server=SimpleNamespace(camera_feeds={PATH: feed}),
                                  respond=Mock(), headers={})
        feed.request.return_value = (b'latest', 'token')
        PhoneRelay.latest_camera(handler, PATH)
        self.assertEqual(handler.respond.call_args.args,
                         (200, b'latest', 'image/jpeg', [('X-Warehouse-Frame', 'token')]))
        handler.headers['X-Warehouse-After'] = 'token'
        handler.headers['X-Warehouse-Next'] = '1'
        PhoneRelay.latest_camera(handler, PATH)
        feed.request.assert_called_with('token', PHONE_NEXT_FRAME_WAIT)
        self.assertEqual(handler.respond.call_args.args,
                         (204, b'', 'image/jpeg', [('X-Warehouse-Frame', 'token')]))
        feed.request.return_value = None
        PhoneRelay.latest_camera(handler, PATH)
        self.assertEqual(handler.respond.call_args.args,
                         (204, b'', 'image/jpeg', [('X-Warehouse-Camera-State', 'waiting')]))

    def test_feed_reconnects_and_replaces_frame(self):
        ended = Event()
        cache = PhoneCameraCache('hd')
        feed = PhoneCameraFeed(PATH, cache, ended)
        connections = []

        def connection(*args, **kwargs):
            data = b'first' if not connections else b'second'
            conn = Mock()
            response = BytesIO(part(data))
            response.status = 200
            response.getheader = lambda name: STREAM_TYPE
            conn.getresponse.return_value = response
            connections.append(conn)
            return conn

        with patch('warehouse_phone.HTTPConnection', side_effect=connection):
            try:
                feed.request()
                deadline = time.monotonic() + 2
                seen = None
                while time.monotonic() < deadline:
                    seen = feed.request()
                    if seen and seen[0] == b'second':
                        break
                    time.sleep(.02)
                self.assertIsNotNone(seen)
                self.assertEqual(seen[0], b'second')
                self.assertGreaterEqual(len(connections), 2)
                connections[0].request.assert_called_with(
                    'GET', '/api/stream/driving?phone=1', headers={'Host': 'localhost:8765'})
            finally:
                ended.set()
                feed.close()
        with feed.lock:
            feed.latest = (time.monotonic() - 3., b'old', 'old-token')
        self.assertIsNone(feed.request())

    def test_wait_for_next_frame_wakes_on_arrival(self):
        ended = Event()
        feed = PhoneCameraFeed(PATH, PhoneCameraCache('hd'), ended)
        # Real upstream connection is not necessary for this synchronization test.
        feed.worker = Mock()
        feed.latest = (time.monotonic(), b'previous', 'old')
        result = []
        started = Event()

        def waiter():
            started.set()
            result.append(feed.request('old', .8))

        thread = Thread(target=waiter)
        thread.start()
        self.assertTrue(started.wait(.5))
        time.sleep(.03)
        self.assertTrue(thread.is_alive())
        with feed.condition:
            feed.latest = (time.monotonic(), b'newest', 'new')
            feed.condition.notify_all()
        thread.join(.5)
        self.assertFalse(thread.is_alive())
        self.assertEqual(result, [(b'newest', 'new')])

    def test_wait_timeout_returns_fresh_duplicate_without_busy_polling(self):
        feed = PhoneCameraFeed(PATH, PhoneCameraCache('hd'), Event())
        feed.worker = Mock()
        feed.latest = (time.monotonic(), b'still', 'same')
        started = time.monotonic()
        self.assertEqual(feed.request('same', .06), (b'still', 'same'))
        self.assertGreaterEqual(time.monotonic() - started, .05)

    def test_only_phone_stream_is_paced(self):
        for phone in (False, True):
            video = Mock(closed=False)
            video.capacity.acquire.return_value = True
            video.wait_next.side_effect = [(1, 0., b'frame', 1280, 720), None]
            handler = SimpleNamespace(dashboard=SimpleNamespace(video=video),
                                      send_response=Mock(), send_header=Mock(),
                                      end_headers=Mock(), wfile=Mock())
            with patch('warehouse_web.time.sleep') as sleep:
                DashboardHandler.stream_camera(handler, 'driving', phone=phone)
            self.assertEqual(sleep.called, phone)
            video.wait_next.assert_called_with('driving', 1)
            video.capacity.release.assert_called_once()


if __name__ == '__main__':
    main()
