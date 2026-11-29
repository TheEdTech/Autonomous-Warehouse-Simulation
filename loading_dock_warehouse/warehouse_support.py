"""Shared ROS/Gazebo feedback helpers for the warehouse launchers."""
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time
import xml.etree.ElementTree as ET
from warehouse_sensors import add_driving_camera
try:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
    from geometry_msgs.msg import Twist
    from sensor_msgs.msg import JointState
    from std_msgs.msg import Float64
    from tf2_msgs.msg import TFMessage
except ImportError as exc:
    raise SystemExit('ROS Python modules unavailable. Run: source /opt/ros/jazzy/setup.bash\n' + str(exc))
SHELF_HEIGHT = 1.2
APPROACH_LIFT = SHELF_HEIGHT + 0.1
WITHDRAW_LIFT = SHELF_HEIGHT + 0.005
TRAVEL_SPEED = 0.25
EMPTY_APPROACH_SPEED = 6.0 / 3.6
EMPTY_SPEED = 8.0 / 3.6
PICKUP_SPEED = 0.18
PRECISE_SPEED = 0.1
WITHDRAW_SPEED = 0.12
TURN_SPEED = 0.35
PICKUP_X = 1.3
LANE_Y = 2.5
START_X = -8.0
PICKUP_BASE_X = 0.11
SLOW_APPROACH_X = PICKUP_BASE_X - 0.8
EMPTY_LIFT_RATE = 0.18
EMPTY_LOWER_RATE = 0.25
LOADED_LIFT_RATE = 0.14
LOADED_LOWER_RATE = 0.12

def clamp(v, lo, hi):
    return max(lo, min(hi, v))

def lift_ramp(current, target, dt, up_rate, down_rate):
    rate = up_rate if target >= current else down_rate
    step = rate * clamp(dt, 0.0, 0.1)
    return current + clamp(target - current, -step, step)

def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))

def yaw(q):
    x, y, z, w = q
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))

def rotation(q):
    x, y, z, w = q
    return ((1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)), (2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)), (2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)))

def half_extents(q, size):
    rot = rotation(q)
    return tuple((sum((abs(a) * b / 2 for a, b in zip(row, size))) for row in rot))

def box_on_pallet(pallet, box):
    px, py, pz, pq = pallet
    bx, by, bz, bq = box
    pr, br = (rotation(pq), rotation(bq))
    d = (bx - px, by - py, bz - pz)
    local = [sum((pr[j][i] * d[j] for j in range(3))) for i in range(3)]
    ext = [0.2 * sum((abs(sum((pr[k][i] * br[k][j] for k in range(3)))) for j in range(3))) for i in range(3)]
    return abs(local[0]) + ext[0] < 0.39 and abs(local[1]) + ext[1] < 0.29 and (abs(local[2] - ext[2] - 0.07) < 0.025)

def centered_pose(name, position, q):
    if name.startswith('pallet'):
        r = rotation(q)
        position = tuple((v + 0.07 * r[i][2] for i, v in enumerate(position)))
    return (*position, q)

def prepare_world(source, destination, straight_test=False, tracked_models=None,
                  enable_sensors=False, reduced_graphics=False, camera_quality="economy"):
    tree = ET.parse(source)
    world = tree.find('world')
    if world is None or world.get('name') != 'loading_dock_warehouse':
        raise RuntimeError('Unexpected world; use the included loading_dock_warehouse.sdf.')
    label_mesh = world.find(".//visual[@name='pickup_bay_lettering']/geometry/mesh/uri")
    if label_mesh is not None:
        label_mesh.text = str((Path(source).parent / label_mesh.text).resolve())
    robot = world.find("model[@name='warehouse_forklift']")
    renderer = world.find("plugin[@name='gz::sim::systems::Sensors']")
    if enable_sensors:
        lidar = robot.find("link[@name='base_link']/sensor[@type='gpu_lidar']")
        camera = robot.find("link[@name='fork_carriage']/sensor[@type='rgbd_camera']")
        if renderer is None or lidar is None or camera is None:
            raise RuntimeError('Warehouse sensors are missing. Rebuild the world with build_world.py.')
        # Render smaller RGB-D frames more often for the live dashboard.
        scene_shadows = world.find('scene/shadows')
        if scene_shadows is not None:
            scene_shadows.text = 'false'
        camera.find('update_rate').text = '16' if reduced_graphics else '20'
        camera.find('camera/image/width').text = '320'
        camera.find('camera/image/height').text = '180'
        driving_camera = add_driving_camera(robot.find("link[@name='base_link']"))
        if reduced_graphics:
            driving_camera.find('update_rate').text = '10'
        if camera_quality != 'economy':
            from warehouse_video import PROFILES
            profile = PROFILES[camera_quality]
            for sensor in (camera, driving_camera):
                sensor.find('update_rate').text = str(profile['fps'])
                sensor.find('camera/image/width').text = str(profile['width'])
                sensor.find('camera/image/height').text = str(profile['height'])
    else:
        if renderer is not None:
            world.remove(renderer)
        if robot is not None:
            for link in robot.findall('link'):
                for sensor in link.findall('sensor'):
                    link.remove(sensor)
    gui = world.find('gui')
    if gui is not None:
        for panel in gui.findall("plugin[@filename='ImageDisplay']"):
            if panel.get('name') == 'Forklift POV':
                gui.remove(panel)
    if straight_test:
        for name, position in {'warehouse_forklift': f'{START_X} {LANE_Y} 0 0 0 0', 'pallet': f'{PICKUP_X} {LANE_Y} .002 0 0 0', 'test_box': f'{PICKUP_X} {LANE_Y} .343 0 0 0'}.items():
            model = world.find(f"model[@name='{name}']")
            pose = model.find('pose')
            if pose is None:
                pose = ET.SubElement(model, 'pose')
            pose.text = position
        floor = world.find("model[@name='floor']/link")
        for size in floor.findall('./visual/geometry/box/size') + floor.findall('./collision/geometry/box/size'):
            size.text = '24 12 .10'
    for name in (tracked_models or ['warehouse_forklift', 'pallet', 'test_box']):
        model = world.find(f"model[@name='{name}']")
        if model is None:
            raise RuntimeError('World is missing ' + name)
        p = ET.SubElement(model, 'plugin', filename='gz-sim-pose-publisher-system', name='gz::sim::systems::PosePublisher')
        params = {'publish_model_pose': 'true', 'publish_link_pose': 'false', 'publish_nested_model_pose': 'false', 'publish_visual_pose': 'false', 'publish_collision_pose': 'false', 'publish_sensor_pose': 'false', 'use_pose_vector_msg': 'true', 'static_publisher': 'false', 'update_frequency': '30', 'topic': '/trial/' + name + '/pose'}
        for key, value in params.items():
            ET.SubElement(p, key).text = value
    ET.indent(tree, space='  ')
    tree.write(destination, encoding='utf-8', xml_declaration=True)

def configure_dds(directory):
    config = directory / 'local_dds.xml'
    config.write_text('<CycloneDDS xmlns="https://cdds.io/config"><Domain Id="any">\n<General><Interfaces><NetworkInterface name="lo"/></Interfaces><AllowMulticast>false</AllowMulticast></General>\n<Discovery><ParticipantIndex>auto</ParticipantIndex><MaxAutoParticipantIndex>50</MaxAutoParticipantIndex><Peers><Peer Address="127.0.0.1"/></Peers></Discovery>\n</Domain></CycloneDDS>')
    os.environ['CYCLONEDDS_URI'] = config.as_uri()

class Trial(Node):

    def __init__(self, logs, processes, load_models=None, *, live_dashboard=False, gazebo_commands=None):
        if live_dashboard:
            from rclpy.parameter import Parameter
            super().__init__('forklift_automatic_trial',
                             parameter_overrides=[Parameter('use_sim_time', value=True)])
        else:
            super().__init__('forklift_automatic_trial')
        self.logs = logs
        self.processes = processes
        self.gazebo_commands = gazebo_commands
        self.stage = 'Waiting for feedback'
        self.poses = {}
        self.stamps = {}
        self.lift = None
        self.lift_stamp = 0.0
        self.goal = 0.0
        self.sent_lift = 0.0
        self.motion = (0.0, 0.0)
        self.carry_offset = None
        self.require_load = False
        self.last_progress = 0.0
        self.last_send = 0.0
        self.measured_speed = None
        self.previous_base_sample = None
        self.peak_speed = 0.0
        self.sim_time = None
        self.lift_ramp_stamp = None
        self.lift_rates = (EMPTY_LIFT_RATE, EMPTY_LOWER_RATE)
        self.model_names = dict(warehouse_forklift='warehouse_forklift')
        if load_models:
            self.model_names.update(load_models)
        else:
            self.model_names.update(pallet='pallet', test_box='test_box')
        self.vel = self.create_publisher(Twist, '/forklift/cmd_vel', 10)
        self.lifter = self.create_publisher(Float64, '/forklift/lift_cmd', 10)
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE)
        self.create_subscription(JointState, '/forklift/joint_states', self.on_joints, qos)
        for name, model in self.model_names.items():
            self.create_subscription(TFMessage, '/trial/' + model + '/pose', lambda msg, n=name: self.on_pose(n, msg), qos)
        self.visualizer = None
        if live_dashboard:
            from warehouse_visualizer import WarehouseVisualizer
            self.visualizer = WarehouseVisualizer(self)

    def on_joints(self, msg):
        if not hasattr(self, 'wheel_velocities'):
            self.wheel_velocities = {}
        for name, value in zip(msg.name, msg.velocity):
            if name.split('::')[-1].endswith('_wheel_joint'):
                self.wheel_velocities[name.split('::')[-1]] = value
        for name, value in zip(msg.name, msg.position):
            if name.split('::')[-1] == 'fork_carriage_joint':
                self.lift = value
                self.lift_stamp = time.monotonic()

    def on_pose(self, name, msg):
        transforms = [t for t in msg.transforms if t.child_frame_id.split('::')[-1] == self.model_names[name]]
        if not transforms and len(msg.transforms) == 1:
            transforms = msg.transforms
        if not transforms:
            return
        t = transforms[0].transform
        p, q = (t.translation, t.rotation)
        posed = centered_pose(name, (p.x, p.y, p.z), (q.x, q.y, q.z, q.w))
        self.poses[name] = posed
        self.stamps[name] = time.monotonic()
        actual = self.model_names[name]
        self.poses[actual] = posed
        self.stamps[actual] = time.monotonic()
        active_p = getattr(self, 'active_pallet', None)
        active_b = getattr(self, 'active_box', None)
        if active_p and (name == active_p or actual == active_p):
            self.poses['pallet'] = posed
            self.stamps['pallet'] = time.monotonic()
        if active_b and (name == active_b or actual == active_b):
            self.poses['test_box'] = posed
            self.stamps['test_box'] = time.monotonic()
        if name == 'warehouse_forklift':
            stamp = transforms[0].header.stamp
            if self.visualizer is not None:
                self.visualizer.publish_tf(self.base(), self.lift, self.poses, stamp)
            sim_time = stamp.sec + stamp.nanosec * 1e-09
            self.sim_time = sim_time
            if self.previous_base_sample:
                old_time, old_x, old_y = self.previous_base_sample
                dt = sim_time - old_time
                if 0.005 < dt < 0.5:
                    speed = math.hypot(p.x - old_x, p.y - old_y) / dt
                    self.measured_speed = speed if self.measured_speed is None else 0.75 * self.measured_speed + 0.25 * speed
                    self.peak_speed = max(self.peak_speed, self.measured_speed)
            self.previous_base_sample = (sim_time, p.x, p.y)

    def base(self):
        x, y, z, q = self.poses['warehouse_forklift']
        return (x, y, yaw(q))

    def snapshot(self):
        return dict(stage=self.stage, lift_measured=self.lift, lift_target=self.goal, lift_command_sent=self.sent_lift, controller='force_position_pid', shelf_height=SHELF_HEIGHT, travel_speed=TRAVEL_SPEED, pickup_speed=PICKUP_SPEED, commanded_linear_speed=self.motion[0], measured_linear_speed=self.measured_speed, empty_approach_kmh=EMPTY_APPROACH_SPEED * 3.6, empty_return_kmh=EMPTY_SPEED * 3.6, lift_up_rate=self.lift_rates[0], lift_down_rate=self.lift_rates[1], peak_measured_kmh=self.peak_speed * 3.6, poses=self.poses, feedback_age={k: time.monotonic() - t for k, t in self.stamps.items()})

    def publish(self, stop=False):
        if not rclpy.ok():
            if stop and self.gazebo_commands is not None:
                self.gazebo_commands.publish(0., 0., float(self.sent_lift))
            return
        msg = Twist()
        msg.linear.x = 0.0 if stop else self.motion[0]
        msg.angular.z = 0.0 if stop else self.motion[1]
        self.vel.publish(msg)
        dt = 0.0 if self.sim_time is None or self.lift_ramp_stamp is None else self.sim_time - self.lift_ramp_stamp
        self.lift_ramp_stamp = self.sim_time
        if not stop:
            self.sent_lift = lift_ramp(self.sent_lift, self.goal, dt, *self.lift_rates)
        m = Float64()
        m.data = float(self.sent_lift)
        self.lifter.publish(m)
        if self.gazebo_commands is not None:
            sent = self.gazebo_commands.publish(msg.linear.x, msg.angular.z, m.data)
            if not sent and not stop:
                raise RuntimeError('Gazebo Transport could not publish the wheel or lift command.')

    def fresh(self):
        now = time.monotonic()
        return self.lift is not None and now - self.lift_stamp < 3.5 and all((now - self.stamps.get(n, 0) < 3.5 for n in self.model_names))

    def tick(self, duration=0.05, check=True):
        until = time.monotonic() + duration
        while time.monotonic() < until:
            if not rclpy.ok():
                raise KeyboardInterrupt
            for p in self.processes:
                exit_code = p.poll()
                if exit_code is not None:
                    command = ' '.join(p.args[:4])
                    raise RuntimeError(f'{command} exited with code {exit_code}. See gazebo_trial.log.')
            rclpy.spin_once(self, timeout_sec=0.02)
            if check and (not self.fresh()):
                self.publish(stop=True)
                deadline = time.monotonic() + 8
                while not self.fresh() and time.monotonic() < deadline:
                    rclpy.spin_once(self, timeout_sec=0.05)
                    self.publish(stop=True)
                if not self.fresh():
                    raise RuntimeError('Fresh model/joint feedback stopped; base has been stopped.')
            if check and self.require_load:
                self.check_load()
            now = time.monotonic()
            if now - self.last_send >= 0.05:
                self.publish()
                if getattr(self, 'visualizer', None) and 'warehouse_forklift' in self.poses:
                    try:
                        self.visualizer.publish_markers(self.stage, self.base(), self.lift, self.poses)
                    except Exception:
                        pass
                self.last_send = now
            if now - self.last_progress >= 2:
                (self.logs / 'live_progress.json').write_text(json.dumps(self.snapshot(), indent=2))
                self.last_progress = now

    def announce(self, text):
        self.stage = text
        print('\nTEST: ' + text, flush=True)

    def check_load(self):
        p_name = getattr(self, 'active_pallet', 'pallet')
        b_name = getattr(self, 'active_box', 'test_box')
        px, py, pz, pq = self.poses[p_name]
        bx, by, bz, bq = self.poses[b_name]
        x, y, h = self.base()
        dx, dy = (px - x, py - y)
        local = (math.cos(h) * dx + math.sin(h) * dy, -math.sin(h) * dx + math.cos(h) * dy)
        if self.carry_offset and (abs(local[0] - self.carry_offset[0]) > 0.12 or abs(local[1] - self.carry_offset[1]) > 0.08):
            raise RuntimeError('Pallet shifted on the forks; stopping before further travel.')
        hx, hy, hz = half_extents(pq, (0.8, 0.6, 0.14))
        if not box_on_pallet(self.poses[p_name], self.poses[b_name]):
            raise RuntimeError('Box is no longer supported on the pallet.')
        if pz - hz < 0.045:
            raise RuntimeError('Loaded pallet is too close to the floor during travel.')

def pause_world():
    try:
        subprocess.run(['gz', 'service', '-s', '/world/loading_dock_warehouse/control', '--reqtype', 'gz.msgs.WorldControl', '--reptype', 'gz.msgs.Boolean', '--timeout', '2000', '--req', 'pause: true'], capture_output=True, timeout=4)
    except (OSError, subprocess.TimeoutExpired):
        pass

def inspect(node, viewer, *, pause=True, viewer_name='Gazebo'):
    if viewer is None or viewer.poll() is not None:
        return
    if node:
        node.motion = (0.0, 0.0)
        node.publish(stop=True)
    if pause:
        pause_world()
    status = 'paused for inspection' if pause else 'running for live sensor viewing'
    print(f'\n{viewer_name} stays open, {status}. Close its window or press Ctrl+C to finish.', flush=True)
    try:
        while viewer.poll() is None:
            if node:
                if not rclpy.ok():
                    break
                rclpy.spin_once(node, timeout_sec=0.1)
                node.publish(stop=True)
            else:
                time.sleep(0.1)
    except KeyboardInterrupt:
        pass

def stop_process(p):
    if p is None or p.poll() is not None:
        return
    try:
        os.killpg(p.pid, signal.SIGINT)
        p.wait(timeout=5)
    except (ProcessLookupError, subprocess.TimeoutExpired):
        try:
            os.killpg(p.pid, signal.SIGTERM)
        except ProcessLookupError:
            pass
