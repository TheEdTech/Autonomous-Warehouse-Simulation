"""Relay the actual Gazebo Harmonic sensor payloads used by RViz and SLAM."""
from array import array
from functools import partial
import math
import sys
from threading import Lock
import time

from warehouse_sensors import (
    CAMERA_OPTICAL_FRAME, CAMERA_TOPIC, DRIVING_CAMERA_OPTICAL_FRAME, DRIVING_IMAGE_TOPIC,
    LIDAR_FRAME, LIDAR_TOPIC,
)

DRIVE_COMMAND_TOPIC = '/forklift/cmd_vel'
LIFT_COMMAND_TOPIC = '/forklift/lift_cmd'
RGB_TOPICS = (('RGB', f'{CAMERA_TOPIC}/image'), ('Driving RGB', DRIVING_IMAGE_TOPIC))
DASHBOARD_RGB_TOPICS = {f'{CAMERA_TOPIC}/image': 'fork', DRIVING_IMAGE_TOPIC: 'driving'}


class GazeboCommands:
    """Send the mission's existing velocity and lift commands to Gazebo Transport."""

    def __init__(self):
        from gz.msgs10.double_pb2 import Double
        from gz.msgs10.twist_pb2 import Twist
        from gz.transport13 import Node

        self.transport = Node()
        self.drive = self.transport.advertise(DRIVE_COMMAND_TOPIC, Twist)
        self.lift = self.transport.advertise(LIFT_COMMAND_TOPIC, Double)
        self.twist = Twist()
        self.height = Double()

    def publish(self, linear, angular, lift_height):
        self.twist.linear.x = linear
        self.twist.angular.z = angular
        self.height.data = lift_height
        drive_sent = self.drive.publish(self.twist)
        lift_sent = self.lift.publish(self.height)
        return drive_sent and lift_sent


def scan_hits(message):
    return sum(math.isfinite(distance) and message.range_min <= distance <= message.range_max
               for distance in message.ranges)


def copy_header(target, source, frame):
    target.header.stamp.sec = source.header.stamp.sec
    target.header.stamp.nanosec = source.header.stamp.nsec
    target.header.frame_id = frame


def copy_scan(sample, message):
    copy_header(message, sample, LIDAR_FRAME)
    message.angle_min = sample.angle_min
    message.angle_max = sample.angle_max
    message.angle_increment = sample.angle_step
    message.range_min = sample.range_min
    message.range_max = sample.range_max
    message.ranges = array('f', sample.ranges)
    message.intensities = array('f', sample.intensities)
    return message


def copy_image(sample, message, frame=CAMERA_OPTICAL_FRAME):
    formats = {
        'RGB_INT8': ('rgb8', 3),
        'BGR_INT8': ('bgr8', 3),
        'RGBA_INT8': ('rgba8', 4),
        'BGRA_INT8': ('bgra8', 4),
        'L_INT8': ('mono8', 1),
        'L_INT16': ('16UC1', 2),
        'R_FLOAT32': ('32FC1', 4),
    }
    enum = sample.DESCRIPTOR.fields_by_name['pixel_format_type'].enum_type
    pixel_type = enum.values_by_number.get(sample.pixel_format_type)
    if pixel_type is None or pixel_type.name not in formats:
        raise ValueError(f'Unsupported Gazebo image format {sample.pixel_format_type}')
    encoding, bytes_per_pixel = formats[pixel_type.name]
    row_bytes = sample.width * bytes_per_pixel
    step = sample.step or row_bytes
    if not sample.width or not sample.height or step < row_bytes or len(sample.data) != step*sample.height:
        raise ValueError('Invalid Gazebo image dimensions, stride or payload length')
    copy_header(message, sample, frame)
    message.height = sample.height
    message.width = sample.width
    message.encoding = encoding
    message.is_bigendian = int(sys.byteorder == 'big')
    message.step = step
    message.data = array('B', sample.data)
    return message


def load_gazebo_sensor_bindings():
    from gz.msgs10.image_pb2 import Image
    from gz.msgs10.laserscan_pb2 import LaserScan
    from gz.transport13 import Node

    return Node, LaserScan, Image


class SensorRelay:
    """Retain the latest native samples and publish them on the mission node."""

    def __init__(self, ros, bindings, log, *, video=None):
        from rclpy.clock import Clock, ClockType
        from sensor_msgs.msg import Image, LaserScan

        transport_node, gz_scan, gz_image = bindings
        self.transport = transport_node()
        self.log = log
        self.video = video
        self.pending = {}
        self.lock = Lock()
        self.errors = set()
        self.publishers = {}
        self.last_report = time.monotonic()
        self.last_rgb_counts = {topic: (0, 0) for _, topic in RGB_TOPICS}
        feeds = [
            (LIDAR_TOPIC, gz_scan, LaserScan, copy_scan, 5),
            (f'{CAMERA_TOPIC}/image', gz_image, Image, copy_image, 2),
            (f'{CAMERA_TOPIC}/depth_image', gz_image, Image, copy_image, 2),
            (DRIVING_IMAGE_TOPIC, gz_image, Image,
             partial(copy_image, frame=DRIVING_CAMERA_OPTICAL_FRAME), 2),
        ]
        self.received = dict.fromkeys((topic for topic, *_ in feeds), 0)
        self.forwarded = self.received.copy()
        for topic, gz_type, ros_type, converter, qos in feeds:
            self.publishers[topic] = (ros.create_publisher(ros_type, topic, qos), ros_type, converter)
            if not self.transport.subscribe(gz_type, topic, lambda sample, key=topic: self.receive(key, sample)):
                raise RuntimeError(f'Could not subscribe to Gazebo topic {topic}')
        ros.create_timer(.04, self.publish_frames, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def receive(self, topic, sample):
        with self.lock:
            self.pending[topic] = sample
            self.received[topic] += 1
        # Keep the high-rate dashboard off the mission's ROS relay timer.
        # The latest-frame encoder accepts native RGB only; LiDAR and all
        # ROS publishers continue at their existing cadence.
        name = DASHBOARD_RGB_TOPICS.get(topic)
        if self.video is not None and name is not None:
            self.video.receive(name, sample, native=True)

    def publish_frames(self):
        with self.lock:
            frames = self.pending
            self.pending = {}
            native_counts = self.received.copy()
        for topic, sample in frames.items():
            publisher, ros_type, converter = self.publishers[topic]
            try:
                message = converter(sample, ros_type())
            except (ValueError, TypeError, OverflowError) as exc:
                if topic not in self.errors:
                    print(f'{topic}: {exc}', file=self.log, flush=True)
                    self.errors.add(topic)
                continue
            publisher.publish(message)
            self.forwarded[topic] += 1
            if self.forwarded[topic] == 1:
                print(f'First Gazebo sensor message forwarded to ROS {topic}', file=self.log, flush=True)

        now = time.monotonic()
        elapsed = now - self.last_report
        if elapsed >= 5:
            status = '; '.join(
                f'{topic}: Gazebo={native_counts[topic]}, ROS publishes={count}, '
                f'matched subscribers={self.publishers[topic][0].get_subscription_count()}'
                for topic, count in self.forwarded.items()
            )
            rates = []
            for label, topic in RGB_TOPICS:
                native_rgb, forwarded_rgb = native_counts[topic], self.forwarded[topic]
                last_native_rgb, last_forwarded_rgb = self.last_rgb_counts[topic]
                rates.append(f'{label} wall-clock FPS: '
                             f'Gazebo={(native_rgb - last_native_rgb) / elapsed:.1f}, '
                             f'ROS={(forwarded_rgb - last_forwarded_rgb) / elapsed:.1f}')
                self.last_rgb_counts[topic] = native_rgb, forwarded_rgb
            print(' | '.join((f'Sensor totals | {status}', *rates)), file=self.log, flush=True)
            self.last_report = now


def probe_ros_sensors():
    """Subscribe from a separate ROS process to check interprocess delivery."""
    import rclpy
    from nav_msgs.msg import OccupancyGrid
    from rclpy.executors import ExternalShutdownException
    from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
    from rclpy.time import Time
    from sensor_msgs.msg import Image, LaserScan
    from tf2_ros import Buffer, TransformListener

    rclpy.init()
    node = rclpy.create_node('warehouse_external_sensor_check')
    transforms = Buffer()
    listener = TransformListener(transforms, node)
    counts = dict.fromkeys(('scan', 'RGB', 'Driving RGB', 'depth', 'map'), 0)
    latest_scan = None
    scan_tf_ready = False
    peak_hits = 0

    def scan_received(message):
        nonlocal latest_scan, scan_tf_ready, peak_hits
        counts['scan'] += 1
        peak_hits = max(peak_hits, scan_hits(message))
        # Check the preceding scan to give the matching odometry time to arrive.
        if latest_scan is not None and not scan_tf_ready:
            frame, stamp = latest_scan
            scan_tf_ready = transforms.can_transform('odom', frame, stamp)
        latest_scan = (message.header.frame_id, Time.from_msg(message.header.stamp))

    def image_received(name, message):
        if message.width and message.height and message.data:
            counts[name] += 1

    def map_received(message):
        if message.info.width and message.info.height:
            counts['map'] += 1

    node.create_subscription(LaserScan, LIDAR_TOPIC, scan_received, qos_profile_sensor_data)
    for name, topic in (*RGB_TOPICS, ('depth', f'{CAMERA_TOPIC}/depth_image')):
        node.create_subscription(Image, topic, partial(image_received, name), 2)
    map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(OccupancyGrid, '/map', map_received, map_qos)

    try:
        deadline = time.monotonic() + 30.
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.1)
            if all(counts.values()) and scan_tf_ready and peak_hits:
                break
    except (ExternalShutdownException, KeyboardInterrupt):
        pass
    finally:
        print(f'EXTERNAL ROS RECEIVER | {counts} | peak in-range rays={peak_hits} '
              f'| scan-time odom transform={scan_tf_ready}', flush=True)
        listener.unregister()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    probe_ros_sensors()
