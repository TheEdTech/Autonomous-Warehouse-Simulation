"""RViz2 visualization publisher for the autonomous warehouse forklift.

Publishes:
- /warehouse/layout_map: Reference layout in the simulator's odom frame
- /tf: Coordinate transforms (odom -> base_link -> fork_carriage, and loads)
- /tf_static: Fixed LiDAR, camera and optical frames
- /warehouse/planned_path: Route trajectory line (nav_msgs/msg/Path)
- /warehouse/current_goal: Active target arrow (geometry_msgs/msg/PoseStamped)
- /warehouse/markers: 3D scene markers (visualization_msgs/msg/MarkerArray)
"""
import math
import time

from warehouse_sensors import (
    CAMERA_FRAME, CAMERA_OPTICAL_FRAME, CAMERA_PITCH, CAMERA_POSITION, FORK_REST_POSITION,
    DRIVING_CAMERA_FRAME, DRIVING_CAMERA_OPTICAL_FRAME, DRIVING_CAMERA_PITCH, DRIVING_CAMERA_POSITION,
    LIDAR_FRAME, LIDAR_POSITION,
)

from geometry_msgs.msg import TransformStamped, PoseStamped, Point, Quaternion
from nav_msgs.msg import Path
from visualization_msgs.msg import Marker, MarkerArray
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster
from warehouse_map import WarehouseMapPublisher


def quaternion_from_yaw(yaw):
    q = Quaternion()
    q.w = math.cos(yaw * 0.5)
    q.x = 0.0
    q.y = 0.0
    q.z = math.sin(yaw * 0.5)
    return q


def make_marker(marker_id, ns, mtype, pose, scale, color, frame_id='odom', text=''):
    m = Marker()
    m.header.frame_id = frame_id
    m.ns = ns
    m.id = marker_id
    m.type = mtype
    m.action = Marker.ADD
    m.pose.position.x = float(pose[0])
    m.pose.position.y = float(pose[1])
    m.pose.position.z = float(pose[2])
    if len(pose) >= 7:
        m.pose.orientation.x = float(pose[3])
        m.pose.orientation.y = float(pose[4])
        m.pose.orientation.z = float(pose[5])
        m.pose.orientation.w = float(pose[6])
    elif len(pose) == 4:
        q = quaternion_from_yaw(pose[3])
        m.pose.orientation = q
    else:
        m.pose.orientation.w = 1.0
    m.scale.x = float(scale[0])
    m.scale.y = float(scale[1])
    m.scale.z = float(scale[2])
    m.color.r = float(color[0])
    m.color.g = float(color[1])
    m.color.b = float(color[2])
    m.color.a = float(color[3])
    if text:
        m.text = text
    return m


class WarehouseVisualizer:
    def __init__(self, node, *, lidar_position=LIDAR_POSITION, isolated=False):
        self.node = node
        self.tf_broadcaster = TransformBroadcaster(node)
        self.path_pub = node.create_publisher(Path, '/warehouse/planned_path', 10)
        self.goal_pub = node.create_publisher(PoseStamped, '/warehouse/current_goal', 10)
        self.marker_pub = node.create_publisher(MarkerArray, '/warehouse/markers', 10)
        self.last_marker_time = 0.0
        self.lidar_position = lidar_position
        self.isolated = isolated
        self.static_broadcaster = StaticTransformBroadcaster(node)
        self.publish_sensor_frames()

        # Initialize and latch 2D Occupancy Grid Map
        self.map_publisher = None if isolated else WarehouseMapPublisher(node)

    def publish_sensor_frames(self):
        def fixed_frame(parent, child, xyz, rotation):
            tf = TransformStamped()
            tf.header.frame_id = parent
            tf.child_frame_id = child
            tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z = xyz
            tf.transform.rotation.x, tf.transform.rotation.y, tf.transform.rotation.z, tf.transform.rotation.w = rotation
            return tf

        self.static_broadcaster.sendTransform([
            fixed_frame('base_link', LIDAR_FRAME, self.lidar_position, (0., 0., 0., 1.)),
            fixed_frame('fork_carriage', CAMERA_FRAME, CAMERA_POSITION,
                        (0., math.sin(CAMERA_PITCH / 2), 0., math.cos(CAMERA_PITCH / 2))),
            fixed_frame(CAMERA_FRAME, CAMERA_OPTICAL_FRAME, (0., 0., 0.),
                        (-.5, .5, -.5, .5)),
            fixed_frame('base_link', DRIVING_CAMERA_FRAME, DRIVING_CAMERA_POSITION,
                        (0., math.sin(DRIVING_CAMERA_PITCH / 2), 0., math.cos(DRIVING_CAMERA_PITCH / 2))),
            fixed_frame(DRIVING_CAMERA_FRAME, DRIVING_CAMERA_OPTICAL_FRAME, (0., 0., 0.),
                        (-.5, .5, -.5, .5)),
        ])

    def publish_tf(self, base_pose, lift_height, poses, stamp):
        """Broadcast the measured pose on the same time base as the scan."""
        now = stamp
        tfs = []

        bx, by, bh = base_pose
        lift_z = max(0.0, float(lift_height or 0.0))

        # SLAM Toolbox owns map -> odom. The simulation pose supplies odometry.
        t_base = TransformStamped()
        t_base.header.stamp = now
        t_base.header.frame_id = 'odom'
        t_base.child_frame_id = 'base_link'
        t_base.transform.translation.x = float(bx)
        t_base.transform.translation.y = float(by)
        t_base.transform.translation.z = 0.0
        t_base.transform.rotation = quaternion_from_yaw(bh)
        tfs.append(t_base)

        # The camera follows this joint transform as the fork carriage lifts.
        t_fork = TransformStamped()
        t_fork.header.stamp = now
        t_fork.header.frame_id = 'base_link'
        t_fork.child_frame_id = 'fork_carriage'
        t_fork.transform.translation.x = FORK_REST_POSITION[0]
        t_fork.transform.translation.y = FORK_REST_POSITION[1]
        t_fork.transform.translation.z = FORK_REST_POSITION[2] + lift_z
        t_fork.transform.rotation.w = 1.0
        tfs.append(t_fork)

        # Tracked load poses are measured in the simulator's world frame.
        if poses:
            for name, p in poses.items():
                if name == 'warehouse_forklift':
                    continue
                t_load = TransformStamped()
                t_load.header.stamp = now
                t_load.header.frame_id = 'odom'
                t_load.child_frame_id = name
                t_load.transform.translation.x = float(p[0])
                t_load.transform.translation.y = float(p[1])
                t_load.transform.translation.z = float(p[2])
                q = p[3]
                t_load.transform.rotation.x = float(q[0])
                t_load.transform.rotation.y = float(q[1])
                t_load.transform.rotation.z = float(q[2])
                t_load.transform.rotation.w = float(q[3])
                tfs.append(t_load)

        self.tf_broadcaster.sendTransform(tfs)

    def publish_path(self, waypoints, current_pose=None):
        """Publish the current phase trajectory to /warehouse/planned_path."""
        now = self.node.get_clock().now().to_msg()
        path = Path()
        path.header.stamp = now
        path.header.frame_id = 'odom'

        points = []
        if current_pose is not None:
            points.append(current_pose[:2])
        points.extend(waypoints)

        for pt in points:
            pose = PoseStamped()
            pose.header.stamp = now
            pose.header.frame_id = 'odom'
            pose.pose.position.x = float(pt[0])
            pose.pose.position.y = float(pt[1])
            pose.pose.position.z = 0.05
            pose.pose.orientation.w = 1.0
            path.poses.append(pose)

        self.path_pub.publish(path)

    def publish_goal(self, target_xy, heading=0.0):
        """Publish the current destination waypoint arrow to /warehouse/current_goal."""
        now = self.node.get_clock().now().to_msg()
        goal = PoseStamped()
        goal.header.stamp = now
        goal.header.frame_id = 'odom'
        goal.pose.position.x = float(target_xy[0])
        goal.pose.position.y = float(target_xy[1])
        goal.pose.position.z = 0.10
        goal.pose.orientation = quaternion_from_yaw(heading)
        self.goal_pub.publish(goal)

    def publish_markers(self, status_text, base_pose, lift_height, poses=None, plan=None):
        """Publish full 3D warehouse scene markers to /warehouse/markers."""
        now = time.monotonic()
        if now - self.last_marker_time < 0.10:
            return
        self.last_marker_time = now

        markers = []
        mid = 0

        # --- 1. Forklift Visual (frame: base_link) ---
        markers.append(make_marker(mid, 'forklift', Marker.CUBE,
                                   [0.0, 0.0, 0.22, 0.0],
                                   [1.52, 0.82, 0.44],
                                   [1.0, 0.50, 0.05, 1.0], frame_id='base_link'))
        mid += 1

        markers.append(make_marker(mid, 'forklift', Marker.CUBE,
                                   [-0.45, 0.0, 0.50, 0.0],
                                   [0.55, 0.78, 0.55],
                                   [0.25, 0.25, 0.25, 1.0], frame_id='base_link'))
        mid += 1

        markers.append(make_marker(mid, 'forklift', Marker.CUBE,
                                   [0.45, 0.26, 1.15, 0.0],
                                   [0.08, 0.08, 2.30],
                                   [0.30, 0.30, 0.35, 1.0], frame_id='base_link'))
        mid += 1

        markers.append(make_marker(mid, 'forklift', Marker.CUBE,
                                   [0.45, -0.26, 1.15, 0.0],
                                   [0.08, 0.08, 2.30],
                                   [0.30, 0.30, 0.35, 1.0], frame_id='base_link'))
        mid += 1

        markers.append(make_marker(mid, 'forklift', Marker.CUBE,
                                   [-0.10, 0.0, 1.95, 0.0],
                                   [0.90, 0.76, 0.05],
                                   [0.20, 0.20, 0.20, 0.9], frame_id='base_link'))
        mid += 1

        clean_text = status_text.replace('---', '').strip()
        markers.append(make_marker(mid, 'forklift', Marker.TEXT_VIEW_FACING,
                                   [0.0, 0.0, 2.35, 0.0],
                                   [0.35, 0.35, 0.35],
                                   [0.1, 1.0, 1.0, 1.0], frame_id='base_link',
                                   text=f"FORKLIFT: {clean_text}"))
        mid += 1

        # --- 2. Forks (frame: fork_carriage) ---
        markers.append(make_marker(mid, 'forks', Marker.CUBE,
                                   [0.0, 0.0, 0.0, 0.0],
                                   [0.08, 0.65, 0.25],
                                   [0.40, 0.40, 0.40, 1.0], frame_id='fork_carriage'))
        mid += 1

        markers.append(make_marker(mid, 'forks', Marker.CUBE,
                                   [0.40, 0.18, -0.02, 0.0],
                                   [0.85, 0.10, 0.04],
                                   [0.85, 0.88, 0.90, 1.0], frame_id='fork_carriage'))
        mid += 1

        markers.append(make_marker(mid, 'forks', Marker.CUBE,
                                   [0.40, -0.18, -0.02, 0.0],
                                   [0.85, 0.10, 0.04],
                                   [0.85, 0.88, 0.90, 1.0], frame_id='fork_carriage'))
        mid += 1

        # --- 3. Warehouse Staging & Shelf Target Zones (frame: map) ---
        if self.isolated:
            self.marker_pub.publish(MarkerArray(markers=markers))
            return
        markers.append(make_marker(mid, 'zones', Marker.CUBE,
                                   [-8.0, 2.5, 0.005, 0.0],
                                   [2.40, 1.80, 0.01],
                                   [0.0, 0.80, 1.0, 0.35]))
        mid += 1
        markers.append(make_marker(mid, 'zones', Marker.TEXT_VIEW_FACING,
                                   [-8.0, 2.5, 0.60, 0.0],
                                   [0.35, 0.35, 0.35],
                                   [0.0, 0.90, 1.0, 1.0], text="HOME / PARKING"))
        mid += 1

        markers.append(make_marker(mid, 'zones', Marker.CUBE,
                                   [3.0, -3.0, 0.005, 0.0],
                                   [1.50, 1.40, 0.01],
                                   [1.0, 0.85, 0.0, 0.35]))
        mid += 1
        markers.append(make_marker(mid, 'zones', Marker.TEXT_VIEW_FACING,
                                   [3.0, -3.0, 1.10, 0.0],
                                   [0.30, 0.30, 0.30],
                                   [1.0, 0.90, 0.1, 1.0], text="PICKUP 6 (Box 1)"))
        mid += 1

        markers.append(make_marker(mid, 'zones', Marker.CUBE,
                                   [-2.0, -3.0, 0.005, 0.0],
                                   [1.50, 1.40, 0.01],
                                   [1.0, 0.85, 0.0, 0.35]))
        mid += 1
        markers.append(make_marker(mid, 'zones', Marker.TEXT_VIEW_FACING,
                                   [-2.0, -3.0, 1.10, 0.0],
                                   [0.30, 0.30, 0.30],
                                   [1.0, 0.90, 0.1, 1.0], text="PICKUP 5 (Box 2)"))
        mid += 1

        # Destination Shelf Target Slots (Wall Rack 0, Level 2, Height 1.20 m)
        markers.append(make_marker(mid, 'shelf_slots', Marker.CUBE,
                                   [16.2, 0.0, 1.35, 0.0],
                                   [0.85, 0.65, 0.30],
                                   [0.1, 1.0, 0.3, 0.35]))
        mid += 1
        markers.append(make_marker(mid, 'shelf_slots', Marker.TEXT_VIEW_FACING,
                                   [16.2, 0.0, 1.70, 0.0],
                                   [0.25, 0.25, 0.25],
                                   [0.2, 1.0, 0.4, 1.0], text="SHELF SLOT 1"))
        mid += 1

        markers.append(make_marker(mid, 'shelf_slots', Marker.CUBE,
                                   [16.2, -0.78, 1.35, 0.0],
                                   [0.85, 0.65, 0.30],
                                   [0.2, 0.9, 0.1, 0.35]))
        mid += 1
        markers.append(make_marker(mid, 'shelf_slots', Marker.TEXT_VIEW_FACING,
                                   [16.2, -0.78, 1.70, 0.0],
                                   [0.25, 0.25, 0.25],
                                   [0.2, 1.0, 0.4, 1.0], text="SHELF SLOT 0"))
        mid += 1

        # Destination Rack Frame Visual
        markers.append(make_marker(mid, 'racks', Marker.CUBE,
                                   [16.2, 0.0, 0.48, 0.0],
                                   [0.95, 2.40, 0.05],
                                   [0.10, 0.65, 0.25, 0.85]))
        mid += 1
        markers.append(make_marker(mid, 'racks', Marker.CUBE,
                                   [16.2, 0.0, 1.18, 0.0],
                                   [0.95, 2.40, 0.05],
                                   [0.10, 0.65, 0.25, 0.85]))
        mid += 1

        # --- 4. Pallets and Boxes (live tracked) ---
        if poses:
            for name, p in poses.items():
                if name.startswith('pallet'):
                    markers.append(make_marker(mid, 'loads', Marker.CUBE,
                                               [p[0], p[1], p[2], p[3][0], p[3][1], p[3][2], p[3][3]],
                                               [0.80, 0.60, 0.14],
                                               [0.72, 0.50, 0.28, 1.0]))
                    mid += 1
                elif name.startswith('test_box'):
                    markers.append(make_marker(mid, 'loads', Marker.CUBE,
                                               [p[0], p[1], p[2], p[3][0], p[3][1], p[3][2], p[3][3]],
                                               [0.40, 0.30, 0.30],
                                               [0.85, 0.70, 0.45, 1.0]))
                    mid += 1

        ma = MarkerArray()
        ma.markers = markers
        self.marker_pub.publish(ma)
