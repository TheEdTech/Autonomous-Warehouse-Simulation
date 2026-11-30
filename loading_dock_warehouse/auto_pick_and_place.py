#!/usr/bin/env python3
"""One-command physical pickup/placement in the existing warehouse.

Uses known model positions for precise handling and optionally Nav2 for aisle
navigation. Models are never teleported: wheel and lift commands do all handling.
"""
import argparse
from functools import partial
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import tempfile
from threading import Thread
import time

from warehouse_route import (make_plan, make_two_box_plan, point_command, line_command, pallet_supported,
                             DOCKING_CROSS_LIMIT, DOCKING_HEADING_LIMIT,
                             EMPTY_TRAVEL_SPEED, LOADED_TRAVEL_SPEED, ramp_travel_speed,
                             turn_command)
from warehouse_docking import (frame_xy, frame_pose, turn_samples, travel_samples,
                               staging_ready, choose_staging_plan, departure_choice,
                               rear_aisle_entry_pose, rear_aisle_straight_plan, rear_aisle_entry_correction,
                               rolling_travel_samples)
from warehouse_sensor_relay import (
    DRIVE_COMMAND_TOPIC, LIFT_COMMAND_TOPIC, RGB_TOPICS, GazeboCommands, SensorRelay,
    load_gazebo_sensor_bindings, scan_hits,
)
from warehouse_sensors import CAMERA_TOPIC, DRIVING_IMAGE_TOPIC, LIDAR_FRAME, LIDAR_TOPIC, SENSOR_BRIDGES
from warehouse_speed import STANDARD, V2_FAST_CRUISE, nav_speed_profile


def arguments():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--pickup', type=int, choices=range(1, 7), default=6,
                        help='Pickup ID from world_layout.json (default: 6 at 3,-3).')
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--two-boxes', action='store_true',
                        help='Complete 2-box sequence: pick Box 1 -> shelf -> pick Box 2 -> shelf -> return and park.')
    mode.add_argument('--sensor-check', action='store_true',
                      help='Launch Gazebo and RViz with the forklift parked for live sensor testing.')
    mode.add_argument('--nav2-test', action='store_true',
                      help='Launch an unloaded Nav2 aisle drive with live LiDAR and RViz.')
    mode.add_argument('--web', action='store_true',
                      help='Run the live browser dashboard and accept missions from localhost.')
    parser.add_argument('--nav2', action='store_true',
                        help='Use Nav2 for aisle travel during --two-boxes, with RViz.')
    parser.add_argument('--forklift', choices=['v1', 'v2'], default='v1',
                        help='Select V2 for isolated tests or the experimental full web warehouse.')
    parser.add_argument('--fast', action='store_true',
                        help='Use higher aisle and lift speeds for the two-box Nav2 mission.')
    parser.add_argument('--boost', action='store_true',
                        help='Experimental higher speeds; requires --fast. Omit for the previous fast profile.')
    parser.add_argument('--turbo', action='store_true',
                        help='Experimental simulated aisle cruise upgrade; requires --fast --boost. Precision motions stay at Boost.')
    parser.add_argument('--v2-fast-cruise', action='store_true',
                        help='Experimental V2 web-only aisle cruise at 0.88 m/s empty and 0.60 loaded; precision handling remains Standard.')
    parser.add_argument('--retrieval', action='store_true',
                        help='Opt-in V2 warehouse shelf retrieval and dispatch pilot.')
    parser.add_argument('--legacy-handling', action='store_true',
                        help='Use the previous positioning and mandatory pickup withdrawal for comparison.')
    parser.add_argument('--rviz', action='store_true',
                        help='Launch RViz2 3D visualization dashboard alongside Gazebo.')
    parser.add_argument('--rviz-only', action='store_true',
                        help='Show only RViz2 and run Gazebo physics and sensors without its 3D window.')
    parser.add_argument('--performance', action='store_true',
                        help='Web performance mode: headless Gazebo and lightweight RViz map; cameras stay on the web and phone.')
    parser.add_argument('--v2-performance', action='store_true',
                        help='Experimental V2 warehouse: lighter decorative visuals and 2 ms physics step, Gazebo viewer retained.')
    parser.add_argument('--physics-step-ms', type=int, choices=(1,2), default=None,
                        help='With --v2-performance, compare original 1 ms against experimental 2 ms physics.')
    parser.add_argument('--render-backend', choices=['auto', 'system', 'software', 'nvidia'], default='nvidia',
                        help='Dashboard rendering. Defaults to hardware-accelerated NVIDIA GPU.')
    parser.add_argument('--camera-quality', choices=['economy', 'compact', 'balanced', 'hd', 'hd60'], default='economy',
                        help='Camera rendering profile. Compact: 180p stream at 20/15 simulated FPS; HD: 720p/30, HD60: 720p/60, balanced: 480p/30.')
    parser.add_argument('--windowed-sensors', action='store_true',
                        help='Use the original Gazebo rendering context instead of headless EGL.')
    parser.add_argument('--ros-middleware', choices=['auto', 'system'], default='auto',
                        help='Use Fast DDS for the dashboard, or keep the existing ROS middleware.')
    parser.add_argument('--row', choices=['front', 'back'], default='back')
    parser.add_argument('--level', type=int, choices=[1, 2], default=2)
    parser.add_argument('--plan-only', action='store_true', help='Print route without ROS or Gazebo.')
    args = parser.parse_args()
    if args.forklift == 'v2' and not (args.nav2_test or args.sensor_check or args.web):
        parser.error('--forklift v2 requires --nav2-test, --sensor-check or --web.')
    if args.forklift == 'v2' and args.web and (args.fast or args.boost or args.turbo or args.legacy_handling):
        parser.error('V2 warehouse uses Standard/direct handling; use --v2-fast-cruise to test faster aisles.')
    if args.v2_fast_cruise and not (args.forklift == 'v2' and args.web):
        parser.error('--v2-fast-cruise requires --forklift v2 --web.')
    if args.retrieval and not (args.forklift == 'v2' and args.web):
        parser.error('--retrieval requires --forklift v2 --web.')
    if args.v2_performance and not (args.forklift == 'v2' and args.web):
        parser.error('--v2-performance requires --forklift v2 --web.')
    if args.physics_step_ms is not None and not args.v2_performance:
        parser.error('--physics-step-ms requires --v2-performance.')
    if args.performance:
        if not args.web:
            parser.error('--performance requires --web.')
        args.rviz_only = True
    if args.web:
        args.nav2 = True
    if args.nav2 and not (args.two_boxes or args.web):
        parser.error('--nav2 requires --two-boxes or --web. Use --nav2-test for the unloaded aisle test.')
    if args.fast and not args.nav2 and not (args.forklift == 'v2' and args.nav2_test):
        parser.error('--fast requires --two-boxes --nav2 or --web.')
    if args.boost and not args.fast:
        parser.error('--boost requires --fast with Nav2.')
    if args.turbo and not args.boost:
        parser.error('--turbo requires --fast --boost with Nav2.')
    if args.camera_quality != 'economy' and not args.web and args.forklift != 'v2':
        parser.error('--camera-quality compact/balanced/hd/hd60 requires --web.')
    if args.rviz_only and args.windowed_sensors:
        parser.error('--rviz-only requires headless sensors. Remove --windowed-sensors.')
    return args


def probe_gazebo_sensors(diagnostic_log):
    """Check payload delivery on the Gazebo side of the ROS bridge."""
    with diagnostic_log.open('w', encoding='utf-8') as log:
        for topic in (LIDAR_TOPIC, f'{CAMERA_TOPIC}/image', f'{CAMERA_TOPIC}/depth_image', DRIVING_IMAGE_TOPIC):
            try:
                sample = subprocess.run(['gz', 'topic', '-e', '-t', topic, '-n', '1'],
                                        capture_output=True, timeout=8, check=False)
                if sample.returncode == 0 and sample.stdout.strip():
                    result = 'Gazebo delivered one message'
                else:
                    detail = sample.stderr.decode(errors='replace').strip()
                    result = f'Gazebo probe exited ({sample.returncode}): {detail}'
            except subprocess.TimeoutExpired:
                result = 'no Gazebo message arrived within 8 seconds'
            except OSError as exc:
                result = str(exc)
            print(f'{topic}: {result}', file=log, flush=True)


def monitor_sensors(node, diagnostic_log, on_map_ready, parked=False):
    """Report sensor data independently of the drive controller."""
    from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
    from rclpy.clock import Clock, ClockType
    from nav_msgs.msg import OccupancyGrid
    from sensor_msgs.msg import CameraInfo, Image, LaserScan

    expected = ('LiDAR', 'RGB', 'Driving RGB', 'depth', 'calibration')
    received_at = {}
    received_count = dict.fromkeys(expected, 0)
    nearest = None
    hits = None
    scan_frame = None
    ready = False
    last_warning = time.monotonic()
    last_parked_report = last_warning - 15.
    diagnostic_requested = False
    mapping_ready = False
    costmap_ready = False

    def scan_received(msg):
        nonlocal nearest, hits, scan_frame
        scan_frame = msg.header.frame_id
        if scan_frame != LIDAR_FRAME or not msg.ranges or msg.angle_increment <= 0:
            return
        half_angle = math.radians(10)
        first = max(0, math.ceil((-half_angle - msg.angle_min) / msg.angle_increment))
        last = 1 + math.floor((half_angle - msg.angle_min) / msg.angle_increment)
        forward = [r for r in msg.ranges[first:last]
                   if math.isfinite(r) and msg.range_min <= r <= msg.range_max]
        nearest = min(forward, default=None)
        hits = scan_hits(msg)
        received_at['LiDAR'] = time.monotonic()
        received_count['LiDAR'] += 1

    def image_received(name, msg):
        if msg.width and msg.height and msg.data:
            received_at[name] = time.monotonic()
            received_count[name] += 1

    def camera_info_received(msg):
        if msg.width and msg.height and msg.k[0] > 0:
            received_at['calibration'] = time.monotonic()
            received_count['calibration'] += 1

    def map_received(msg):
        nonlocal mapping_ready
        if msg.header.frame_id != 'map' or not msg.info.width or not msg.info.height:
            return
        if not mapping_ready:
            print('SLAM MAP READY | Live scan map is available in RViz.', flush=True)
            mapping_ready = True
            if on_map_ready is not None:
                on_map_ready()

    def costmap_received(msg):
        nonlocal costmap_ready
        if not costmap_ready and msg.info.width and msg.info.height:
            print('NAV2 COSTMAP READY | Obstacle costmap is available in RViz.', flush=True)
            costmap_ready = True

    def report():
        nonlocal ready, last_warning, last_parked_report, diagnostic_requested
        now = time.monotonic()
        missing = [name for name in expected if now - received_at.get(name, -math.inf) > 5.]
        node.sensor_status = {'missing': missing, 'scan_frame': scan_frame,
                              'ros_received_count': received_count.copy(),
                              'ros_clock_s': node.get_clock().now().nanoseconds / 1e9,
                              'slam_map_received': mapping_ready,
                              'costmap_received': costmap_ready,
                              'scan_return_count': hits,
                              'forward_range_m': nearest if 'LiDAR' not in missing else None}
        if missing:
            ready = False
            if now - last_warning >= 15:
                print('Waiting for live sensor data: ' + ', '.join(missing), flush=True)
                if scan_frame and scan_frame != LIDAR_FRAME:
                    print(f'LiDAR frame received: {scan_frame!r}; expected {LIDAR_FRAME!r}.', flush=True)
                if not diagnostic_requested:
                    diagnostic_requested = True
                    Thread(target=probe_gazebo_sensors, args=(diagnostic_log,), daemon=True).start()
                last_warning = now
            return
        if not ready:
            print('SENSORS READY | Launcher received live scan, both RGB camera feeds, depth and calibration.',
                  flush=True)
            ready = True
        if parked and now - last_parked_report >= 15.:
            distance = 'no hit' if nearest is None else f'{nearest:.2f} m'
            map_status = 'ready' if mapping_ready else 'waiting for SLAM map'
            print(f'LiDAR | Full scan: {hits} in-range returns | Forward (+/-10 deg): {distance} | {map_status}',
                  flush=True)
            last_parked_report = now

    node.create_subscription(LaserScan, LIDAR_TOPIC, scan_received, qos_profile_sensor_data)
    for name, topic in (*RGB_TOPICS, ('depth', f'{CAMERA_TOPIC}/depth_image')):
        node.create_subscription(Image, topic, partial(image_received, name), qos_profile_sensor_data)
    node.create_subscription(CameraInfo, f'{CAMERA_TOPIC}/camera_info',
                             camera_info_received, qos_profile_sensor_data)
    map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(OccupancyGrid, '/map', map_received, map_qos)
    node.create_subscription(OccupancyGrid, '/global_costmap/costmap', costmap_received, map_qos)
    node.create_timer(2., report, clock=Clock(clock_type=ClockType.STEADY_TIME))


def dashboard_environment(mode):
    env = os.environ.copy()
    use_software = (mode == 'software')
    if use_software:
        env.pop('GALLIUM_DRIVER', None)
        env.pop('MESA_LOADER_DRIVER_OVERRIDE', None)
        env.pop('MESA_D3D12_DEFAULT_ADAPTER_NAME', None)
        env['LIBGL_ALWAYS_SOFTWARE'] = '1'
    elif mode == 'nvidia':
        # Explicitly select NVIDIA through Mesa D3D12 on WSL.
        env['GALLIUM_DRIVER'] = 'd3d12'
        env['MESA_D3D12_DEFAULT_ADAPTER_NAME'] = 'NVIDIA'
        env.pop('LIBGL_ALWAYS_SOFTWARE', None)
    return env, use_software


def prepare_performance_rviz(source, destination):
    """Make a temporary map-focused RViz config; leave the original untouched."""
    import yaml
    config = yaml.safe_load(source.read_text(encoding='utf-8'))
    manager = config['Visualization Manager']
    manager['Global Options']['Frame Rate'] = 15
    for display in manager['Displays']:
        if display.get('Class') == 'rviz_default_plugins/Image':
            display['Enabled'] = False
            display['Value'] = False
    destination.write_text(yaml.safe_dump(config, sort_keys=False), encoding='utf-8')
    return destination


class GazeboGui:
    """Give the separate viewer one software-rendering retry after a crash."""

    args = ('gz', 'sim', '-g', '-v', '3')

    def __init__(self, log, env):
        self.log = log
        self.can_retry = env.get('LIBGL_ALWAYS_SOFTWARE') not in ('1', 'true')
        self.process = self.launch(env)

    def launch(self, env):
        return subprocess.Popen(self.args, stdout=self.log, stderr=subprocess.STDOUT,
                                start_new_session=True, env=env)

    def poll(self):
        exit_code = self.process.poll()
        if exit_code in (None, 0) or not self.can_retry:
            return exit_code

        self.can_retry = False
        message = (f'Gazebo GUI exited with code {exit_code}. '
                   'Reopening the window with software rendering.')
        print(message, flush=True)
        print(message, file=self.log, flush=True)
        try:
            env, _ = dashboard_environment('software')
            self.process = self.launch(env)
        except OSError as exc:
            print(f'Gazebo GUI restart failed: {exc}', file=self.log, flush=True)
            return exit_code
        return None


def configure_dashboard_middleware(mode):
    if mode == 'system':
        return
    from ament_index_python.packages import PackageNotFoundError, get_package_prefix

    try:
        get_package_prefix('rmw_fastrtps_cpp')
    except PackageNotFoundError:
        print('Fast DDS is unavailable. Using the existing ROS middleware for this run.', flush=True)
        return

    os.environ['RMW_IMPLEMENTATION'] = 'rmw_fastrtps_cpp'


def start_slam(root, log, processes):
    from ament_index_python.packages import PackageNotFoundError, get_package_share_directory

    try:
        get_package_share_directory('slam_toolbox')
    except PackageNotFoundError:
        print('Live mapping needs SLAM Toolbox. Install ros-jazzy-slam-toolbox and relaunch.', flush=True)
        return False
    processes.append(subprocess.Popen(
        ['ros2', 'launch', 'slam_toolbox', 'online_async_launch.py',
         'use_sim_time:=true', f'slam_params_file:={root / "warehouse_slam.yaml"}'],
        stdout=log, stderr=subprocess.STDOUT, start_new_session=True))
    return True


def start_costmap(root, log, processes, *, navigate=False, costmap_overrides=None):
    """Start the costmap display or the full aisle-test navigation stack."""
    config = root / ('warehouse_navigation.yaml' if navigate else 'warehouse_costmap.yaml')
    parameters = ['--params-file', str(config)]
    if costmap_overrides is not None:
        parameters += ['--params-file', str(costmap_overrides)]
    commands = [('nav2_planner', 'planner_server', parameters)]
    if navigate:
        from warehouse_navigation import CMD_TOPIC

        velocity_remap = ['-r', f'cmd_vel:={CMD_TOPIC}']
        commands.extend([
            ('nav2_controller', 'controller_server', parameters + velocity_remap),
            ('nav2_behaviors', 'behavior_server', parameters + velocity_remap),
            ('nav2_bt_navigator', 'bt_navigator',
             parameters + ['-p', f'default_nav_to_pose_bt_xml:={root / "warehouse_replan.xml"}']),
        ])
    node_names = ','.join(executable for _, executable, _ in commands)
    commands.append(('nav2_lifecycle_manager', 'lifecycle_manager',
                     ['-r', '__node:=warehouse_costmap_lifecycle', '-p', 'use_sim_time:=true',
                      '-p', 'autostart:=true', '-p', f'node_names:=[{node_names}]']))
    prefixes = [Path(p) for p in os.environ.get('AMENT_PREFIX_PATH', '').split(os.pathsep) if p]
    if not all(any((prefix/'lib'/package/executable).is_file() for prefix in prefixes)
               for package, executable, _ in commands):
        detail = 'Nav2 unavailable. Install ros-jazzy-navigation2 and source ROS Jazzy.'
        if navigate:
            raise RuntimeError(detail)
        print(detail, flush=True)
        return
    for package, executable, parameters in commands:
        processes.append(subprocess.Popen(['ros2', 'run', package, executable,
                                           '--ros-args', *parameters], stdout=log,
                                          stderr=subprocess.STDOUT, start_new_session=True))


def main():
    args = arguments()
    speed_profile = (V2_FAST_CRUISE if args.v2_fast_cruise else
                     nav_speed_profile(fast=args.fast, boost=args.boost, turbo=args.turbo))
    root = Path(__file__).resolve().parent
    v2 = args.forklift == 'v2'
    v2_mission = v2 and args.web
    v2_test = v2 and not args.web
    map_focused_rviz = args.performance or (v2_mission and args.camera_quality == 'compact')
    if v2:
        from build_forklift_v2_nav_test import (
            build as build_v2_navigation_world, V2_LIDAR_POSITION, V2_START, V2_GOAL,
            build_warehouse as build_v2_warehouse, V2_RETURN_WAYPOINTS, mast_retracted,
        )
    if v2_mission:
        from warehouse_v2_integration import (
            v2_layout, baseline, MAX_LIFT_TRAVEL, LOADED_TRAVEL_HEIGHT, MAX_TURN_SPEED,
            LOADED_APPROACH_SPEED, EMPTY_REPOSITION_SPEED, SHELF_INSERT_SPEED, EMPTY_WITHDRAW_SPEED,
            split_lift_target, step_toward, lift_rates, shelf_targets, motion_allowed,
        )
    layout = json.loads((root / 'world_layout.json').read_text(encoding='utf-8'))
    if v2_mission:
        layout = v2_layout(layout)
    if args.retrieval:
        from warehouse_retrieval import retrieval_layout, dispatch_supported, activate_stock
        layout = retrieval_layout(layout)
    if args.nav2_test:
        plan = {'mode': 'nav2_test', 'goal_pose': [.30, 2.50, 0.]}
    elif v2_test and args.sensor_check:
        plan = {'mode': 'sensor_check'}
    elif args.web:
        plan = {'mode': 'web', 'speed_profile': speed_profile.name}
        plan['handling_profile'] = 'legacy' if args.legacy_handling else 'direct'
        plan['camera_quality'] = args.camera_quality
        if args.performance:
            plan['performance'] = 'headless_gazebo_map_rviz'
        elif map_focused_rviz:
            plan['performance'] = 'gazebo_viewer_map_rviz'
    elif args.two_boxes:
        plan = make_two_box_plan(layout, (6, 5), args.row, args.level)
        if args.nav2:
            plan['aisle_navigation'] = 'nav2'
            plan['speed_profile'] = speed_profile.name
            plan['handling_profile'] = 'legacy' if args.legacy_handling else 'direct'
    else:
        plan = make_plan(layout, args.pickup, args.row, args.level)
    if v2_test:
        plan.update(forklift='v2', environment='isolated_obstacle_arena',
                    speed_profile=speed_profile.name, camera_quality=args.camera_quality,
                    start_pose=list(V2_START))
        if args.nav2_test:
            plan.update(goal_pose=list(V2_GOAL), return_pose=list(V2_START),
                        return_waypoints=[list(pose) for pose in V2_RETURN_WAYPOINTS])
    elif v2_mission:
        plan.update(forklift='v2', environment='full_warehouse', speed_profile=speed_profile.name,
                    baseline=baseline())
        if args.v2_fast_cruise:
            plan['active_speed_settings'] = baseline(speed_profile)
        if args.v2_performance:
            plan.update(warehouse_visuals='simplified_decor', physics_step_ms=args.physics_step_ms or 2,
                        v2_performance=True)
        if args.retrieval:
            plan.update(retrieval_enabled=True, shelf_load_count=len(layout['shelf_stock']),
                        dispatch_bays=layout['dispatch_bays'], shelf_physics='on_demand',
                        parked_stock_geometry='single_static_envelope')
    if args.turbo:
        plan['nav2_cruise_mps'] = {'empty': speed_profile.empty, 'loaded': speed_profile.loaded}
    if args.plan_only:
        print(json.dumps(plan, indent=2))
        return 0
    if os.name != 'posix':
        raise SystemExit('Run in Ubuntu/WSL with ROS 2 Jazzy sourced.')
    if args.web and args.camera_quality != 'economy':
        try:
            from PIL import Image
        except ImportError:
            raise SystemExit('HD camera streaming requires Pillow. Install with: sudo apt install python3-pil')
    navigation_enabled = args.nav2_test or args.nav2
    live_dashboard = args.rviz or args.rviz_only or args.sensor_check or navigation_enabled
    temp = Path(tempfile.mkdtemp(prefix='warehouse_trial_'))
    os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
    if live_dashboard:
        os.environ.pop('ROS_LOCALHOST_ONLY', None)
        configure_dashboard_middleware(args.ros_middleware)
    from warehouse_support import (Trial, configure_dds, prepare_world, inspect,
        stop_process, rclpy, wrap, yaw, half_extents, box_on_pallet,
        EMPTY_LIFT_RATE, EMPTY_LOWER_RATE, LOADED_LIFT_RATE, LOADED_LOWER_RATE)
    from rclpy.utilities import get_rmw_implementation_identifier

    class WarehouseTrial(Trial):
        def __init__(self, logs, processes, load_models, gazebo_commands):
            super().__init__(logs, processes, load_models, live_dashboard=live_dashboard,
                             gazebo_commands=gazebo_commands,
                             visualizer_options={'lidar_position': V2_LIDAR_POSITION, 'isolated': v2_test}
                             if v2 else None)
            if v2:
                from std_msgs.msg import Float64
                self.mast_pub = self.create_publisher(Float64, '/forklift/mast_cmd', 10)
                self.v2_mast = self.v2_carriage = None
                self.v2_joint_stamp = 0.
                self.v2_shelf_precision = False
            self.v2_warehouse = v2_mission
            self.plan = plan
            self.timing_sample = None
            self.observed_real_time_factor = None
            self.last_performance_report = time.monotonic()
            if plan.get('mode') == 'two_boxes':
                self.active_pallet = plan['box1']['pickup']['pallet_model']
                self.active_box = plan['box1']['pickup']['box_model']
            elif 'pickup' in plan:
                self.active_pallet = plan['pickup']['pallet_model']
                self.active_box = plan['pickup']['box_model']

        def on_joints(self, msg):
            super().on_joints(msg)
            if v2:
                positions = {n.split('::')[-1]: v for n, v in zip(msg.name, msg.position)}
                if 'mast_extension_joint' in positions and 'fork_carriage_joint' in positions:
                    self.v2_mast = positions['mast_extension_joint']
                    self.v2_carriage = positions['fork_carriage_joint']
                    self.v2_joint_stamp = time.monotonic()
                    self.lift = self.v2_mast+self.v2_carriage

        def fresh(self):
            return super().fresh() and (not v2 or (
                self.v2_mast is not None and self.v2_carriage is not None
                and time.monotonic()-self.v2_joint_stamp < 1.5))

        def publish(self, stop=False):
            if v2_mission:
                from geometry_msgs.msg import Twist
                from std_msgs.msg import Float64
                if not rclpy.ok():
                    if stop and self.gazebo_commands is not None:
                        _, carriage = split_lift_target(max(0., min(MAX_LIFT_TRAVEL, self.sent_lift)))
                        self.gazebo_commands.publish(0., 0., carriage)
                    return
                linear, angular = (0., 0.) if stop else self.motion
                if not stop and (abs(linear) > 1e-6 or abs(angular) > 1e-6):
                    fast_cruise = (args.v2_fast_cruise
                                   and getattr(getattr(self, 'navigation', None), 'enabled', False))
                    if not self.v2_shelf_precision:
                        from warehouse_speed import limit_cruise
                        profile = speed_profile if fast_cruise else STANDARD
                        limit = profile.loaded if self.require_load else profile.empty
                        linear, angular = limit_cruise(linear, angular, limit)
                        if abs(angular) > MAX_TURN_SPEED:
                            scale = MAX_TURN_SPEED/abs(angular)
                            linear, angular = linear*scale, angular*scale
                    if (not self.fresh() or not motion_allowed(
                            self.v2_mast, self.v2_carriage, linear, angular, self.goal,
                            loaded=self.require_load, precision=self.v2_shelf_precision,
                            fast_cruise=fast_cruise)):
                        self.motion = (0., 0.)
                        self.publish(stop=True)
                        raise RuntimeError('V2 motion interlock: lift position, feedback or speed outside permitted travel.')
                dt = (0. if self.sim_time is None or self.lift_ramp_stamp is None
                      else self.sim_time-self.lift_ramp_stamp)
                self.lift_ramp_stamp = self.sim_time
                if not stop:
                    self.sent_lift = step_toward(self.sent_lift, self.goal, dt, self.lift_rates)
                mast, carriage = split_lift_target(max(0., min(MAX_LIFT_TRAVEL, self.sent_lift)))
                msg = Twist()
                msg.linear.x, msg.angular.z = linear, angular
                self.vel.publish(msg)
                self.mast_pub.publish(Float64(data=mast))
                self.lifter.publish(Float64(data=carriage))
                if self.gazebo_commands is not None:
                    sent = self.gazebo_commands.publish(linear, angular, carriage)
                    if not sent and not stop:
                        raise RuntimeError('Gazebo Transport could not publish V2 wheel/carriage commands.')
                return
            if v2_test:
                from std_msgs.msg import Float64
                self.goal = 0.
                if not stop and any(abs(v) > 1e-6 for v in self.motion):
                    if not self.fresh() or not mast_retracted(self.v2_mast, self.v2_carriage):
                        self.motion = (0., 0.)
                        super().publish(stop=True)
                        raise RuntimeError('V2 mast not retracted or joint feedback stale; aisle movement stopped.')
                if rclpy.ok():
                    self.mast_pub.publish(Float64(data=0.))
            super().publish(stop=stop)

        def announce(self, text):
            super().announce(text)
            if getattr(self, 'dashboard', None) is not None:
                self.dashboard.set_detail(text)

        def snapshot(self):
            report = super().snapshot()
            now = time.monotonic()
            if self.sim_time is not None:
                previous = getattr(self, 'timing_sample', None)
                if previous is None or self.sim_time < previous[1]:
                    self.timing_sample = (now, self.sim_time)
                elif now-previous[0] > .5:
                    self.observed_real_time_factor = (self.sim_time-previous[1])/(now-previous[0])
                    self.timing_sample = (now, self.sim_time)
                if ((args.performance or v2_mission) and self.observed_real_time_factor is not None
                        and now-self.last_performance_report >= 10.):
                    print(f'PERFORMANCE | Real-time factor: {self.observed_real_time_factor:.3f}x '
                          '(1.0x = real time)', flush=True)
                    self.last_performance_report = now
            report.update(test='warehouse_pick_place_v6_wheel_contact_fix', plan=plan,
                          shelf_height=plan.get('height'), selected_models=self.model_names,
                          empty_approach_kmh=EMPTY_TRAVEL_SPEED*3.6, empty_return_kmh=None,
                          loaded_travel_kmh=LOADED_TRAVEL_SPEED*3.6,
                          travel_speed=LOADED_TRAVEL_SPEED, pickup_speed=.12,
                          simulation_time=self.sim_time,
                          wheel_speeds_rad_s=getattr(self, 'wheel_velocities', {}),
                          observed_real_time_factor=getattr(self, 'observed_real_time_factor', None),
                          turn_feedback=getattr(self, 'turn_feedback', None),
                          navigation_feedback=getattr(self, 'navigation_feedback', None))
            if live_dashboard:
                report.update(sensor_status=getattr(self, 'sensor_status', None),
                              render_backend='software' if software_rendering else 'system',
                              render_backend_requested=args.render_backend)
            if v2:
                report.update(mast_extension_m=self.v2_mast, carriage_travel_m=self.v2_carriage,
                              mast_retracted=mast_retracted(self.v2_mast, self.v2_carriage))
            if v2_mission:
                report.update(test='warehouse_forklift_v2', speed_profile=baseline(speed_profile),
                              empty_approach_kmh=EMPTY_REPOSITION_SPEED*3.6,
                              loaded_travel_kmh=speed_profile.loaded*3.6,
                              empty_return_kmh=speed_profile.empty*3.6,
                              travel_speed=speed_profile.loaded, pickup_speed=EMPTY_REPOSITION_SPEED,
                              shelf_precision=self.v2_shelf_precision)
            if hasattr(self, 'navigation'):
                report.update(nav2_paths=self.navigation.path_count,
                              peak_aisle_deviation_m=self.navigation.peak_detour,
                              nav2_legs=self.navigation.legs)
            return report

        def settle(self, seconds=.5):
            self.motion = (0., 0.)
            self.tick(seconds)

        def brake(self):
            """Confirm a physical stop instead of assuming a wall-time pause stopped it."""
            self.motion = (0., 0.)
            began = self.sim_time
            deadline = time.monotonic()+60
            last = None
            angular_rate = 0.
            stable = None
            while time.monotonic() < deadline:
                self.tick(.02)
                h = self.base()[2]
                if last is None:
                    last = self.sim_time, h
                elif self.sim_time > last[0]:
                    angular_rate = wrap(h-last[1])/(self.sim_time-last[0])
                    last = self.sim_time, h
                if self.measured_speed is not None and self.measured_speed < .025 and abs(angular_rate) < .025:
                    stable = self.sim_time if stable is None else stable
                    if self.sim_time-stable >= .10:
                        self.braked_at_sim_time = self.sim_time
                        return
                else:
                    stable = None
                if self.sim_time-began > 8:
                    break
            raise RuntimeError('Measured base did not stop under a zero velocity command; refusing to pivot while rolling.')

        def lift_to(self, target, loaded=False):
            if not 0. <= target <= (MAX_LIFT_TRAVEL if v2_mission else 1.35):
                raise RuntimeError('Requested height exceeds the mast travel.')
            self.motion = (0., 0.)
            self.goal = target
            self.lift_rates = ((LOADED_LIFT_RATE, LOADED_LOWER_RATE) if loaded
                               else (EMPTY_LIFT_RATE, EMPTY_LOWER_RATE))
            if v2_mission:
                self.lift_rates = lift_rates(loaded, fast_lift=loaded)
            elif args.fast:
                self.lift_rates = (.18, .15) if loaded else (.23, .30)
            if args.boost:
                self.lift_rates = (.20, .17) if loaded else (.26, .30)
            rate = self.lift_rates[0] if target > self.lift else self.lift_rates[1]
            deadline = time.monotonic() + max(45., abs(target - self.lift) / rate * (12 if v2_mission else 5) + 15)
            began = time.monotonic()
            initial = self.lift
            stable = None
            while time.monotonic() < deadline:
                self.tick()
                reached = abs(self.lift - target) < .008
                if v2_mission:
                    mast, carriage = split_lift_target(target)
                    reached = (reached and abs(self.sent_lift-target) < .002
                               and abs(self.v2_mast-mast) < .025 and abs(self.v2_carriage-carriage) < .025)
                if reached:
                    stable = stable or time.monotonic()
                    if time.monotonic() - stable > .6:
                        return
                else:
                    stable = None
                if time.monotonic() - began > 12 and abs(target-initial) > .05 and abs(self.lift-initial) < .003:
                    raise RuntimeError(f'Lift did not respond: measured {self.lift:.3f}, requested {target:.3f} m.')
            raise RuntimeError(f'Lift timed out at {self.lift:.3f} m, target {target:.3f} m.')

        def turn(self, heading, *, guarded=False):
            # Straight departures do not need a full pivot/settle cycle.
            if abs(wrap(heading-self.base()[2])) < .012 and (self.measured_speed or 0.) < .02:
                self.motion = (0., 0.)
                return
            if self.sim_time-getattr(self, 'braked_at_sim_time', -100.) >= .15:
                self.brake()
            clearance_stamp = None
            if guarded:
                clearance_stamp = self.navigation.guard_path(turn_samples(self.base(), heading))
            deadline = time.monotonic() + 240
            stable = None
            last = None
            rate = 0.
            began_sim = self.sim_time
            last_print = 0.
            boost = 0.
            stalled_since = None
            while time.monotonic() < deadline:
                self.tick()
                h = self.base()[2]
                if guarded:
                    clearance_stamp = self.navigation.guard_path(
                        turn_samples(self.base(), heading), clearance_stamp)
                error = wrap(heading-h)
                # Repeated control ticks may see the SAME pose sample. Retain
                # the rate and its timestamp until a genuinely new sample arrives.
                if last is None:
                    last = self.sim_time, h
                elif self.sim_time > last[0]:
                    observed = wrap(h-last[1]) / (self.sim_time-last[0])
                    rate = .5*rate + .5*observed
                    last = self.sim_time, h
                command = turn_command(error, rate, self.require_load, boost)
                if command != 0. and abs(rate) < .015 and abs(error) >= .018:
                    stalled_since = self.sim_time if stalled_since is None else stalled_since
                    if self.sim_time-stalled_since > .4:
                        boost = min(.30, boost+.04)
                        stalled_since = self.sim_time
                        command = turn_command(error, rate, self.require_load, boost)
                else:
                    stalled_since = None
                if v2_mission:
                    command = max(-MAX_TURN_SPEED, min(MAX_TURN_SPEED, command))
                self.motion = (0., command)
                self.turn_feedback = dict(target_degrees=math.degrees(heading),
                    measured_degrees=math.degrees(h), error_degrees=math.degrees(error),
                    measured_rate=rate, angular_command=command, stiction_boost=boost)
                if abs(error) < .025 and abs(rate) < .025:
                    stable = self.sim_time if stable is None else stable
                    if self.sim_time-stable > .08:
                        self.motion = (0., 0.)
                        return
                else:
                    stable = None
                if time.monotonic()-last_print > 4:
                    factor = getattr(self, 'observed_real_time_factor', None)
                    sim_rate = '' if factor is None else f', simulation {factor:.2f}x real-time'
                    print(f'  Turning: error {math.degrees(error):+.2f} deg, '
                          f'command {command:+.3f} rad/s, measured {rate:+.3f} rad/s{sim_rate}', flush=True)
                    last_print = time.monotonic()
                if self.sim_time-began_sim > 90:
                    break
            raise RuntimeError(f'Turn did not settle: error {math.degrees(error):+.2f} deg, '
                               f'measured rate {rate:+.3f} rad/s. See turn_feedback in trial_result.json.')

        def set_route(self, waypoints):
            if getattr(self, 'visualizer', None):
                try:
                    self.visualizer.publish_path(waypoints, self.base())
                except Exception:
                    pass

        def travel_aisle(self, waypoints, approach, label, *, parking=False, pickup=False,
                         shelf_row=None, shelf_center_y=None, retrieval=False, dispatch=False):
            """Give Nav2 one approach goal or follow the scripted waypoints."""
            if v2_mission:
                target = LOADED_TRAVEL_HEIGHT if self.require_load else 0.
                if abs(self.lift-target) > .008 or abs(self.goal-target) > .002:
                    self.lift_to(target, loaded=self.require_load)
            if not args.nav2:
                self.set_route(waypoints)
                for target in waypoints if parking else waypoints[:-1]:
                    self.go(target)
                return

            from warehouse_navigation import STAGING_DISTANCE, pickup_handoff_pose, shelf_handoff_pose

            # A loaded turn towards a shelf belongs at the end of the
            # narrow rear corridor, not inside a curved Nav2 approach.
            if not args.legacy_handling and (not self.require_load or dispatch) and not retrieval:
                exit_y = getattr(self, 'rear_aisle_exit_y', None)
                if exit_y is not None:
                    self.drive_rear_aisle(exit_y, 'return to the wide opening')
                    self.rear_aisle_exit_y = None

            if not args.legacy_handling and not pickup and not parking and not dispatch and (self.require_load or retrieval):
                entry = rear_aisle_entry_pose(approach, shelf_row or self.plan['row'])
                if entry is not None:
                    self.navigation.drive_to(entry, f'{label} via rear aisle entrance')
                    self.visualizer.publish_path([])
                    self.drive_rear_aisle(approach[1], label, shelf_target=approach)
                    self.rear_aisle_exit_y = entry[1]
                    self.announce(f'PRECISION CONTROL | {label}')
                    return

            if pickup:
                goal = (pickup_handoff_pose(approach) if args.legacy_handling
                        else self.navigation.pickup_goal(approach))
            elif parking:
                x, y = approach
                goal = (x + STAGING_DISTANCE, y, math.pi)
            elif dispatch:
                goal = (*approach, 0.)
            else:
                goal = shelf_handoff_pose(approach, shelf_row or self.plan['row'], shelf_center_y)
            self.navigation.drive_to(goal, label)
            self.visualizer.publish_path([])
            self.announce(f'PRECISION CONTROL | {label}')
            if parking:
                self.go(approach)

        def drive_rear_aisle(self, destination_y, label, *, shelf_target=None):
            """Travel a checked straight corridor segment; stop if its lane is blocked."""
            self.navigation.update_footprint()
            self.navigation.refresh_clearance()
            pose = self.base()
            plan = rear_aisle_straight_plan(pose, destination_y,
                                            self.navigation.reference_path_clear,
                                            shelf_target=shelf_target)
            if plan is None and shelf_target is not None:
                # The standard Nav2 goal tolerance can leave the loaded
                # base too far left to turn at the rack. Correct once in
                # the wide opening rather than waiting until the tight aisle.
                correction = rear_aisle_entry_correction(
                    pose, destination_y, shelf_target, self.navigation.reference_path_clear)
                if correction is not None:
                    point, direction = correction
                    self.announce(f'REAR AISLE ALIGN | ({point[0]:.2f}, {point[1]:.2f})')
                    if abs(wrap(direction - pose[2])) > .025:
                        self.turn(direction, guarded=True)
                    speed = (LOADED_APPROACH_SPEED if self.require_load else EMPTY_REPOSITION_SPEED) if v2_mission else .22
                    self.line(point, 1, speed, braking=.25, heading=direction, guarded=True)
                    pose = self.base()
                    plan = rear_aisle_straight_plan(
                        pose, destination_y, self.navigation.reference_path_clear,
                        shelf_target=shelf_target)
            if plan is None:
                raise RuntimeError('Rear aisle geometry does not permit a clear straight approach; '
                                   'forklift remains stopped.')
            goal, heading = plan
            self.announce(f'REAR AISLE | {label} along x={goal[0]:.2f} to y={goal[1]:.2f}')
            if abs(goal[1] - pose[1]) < .025:
                return
            if abs(wrap(heading - pose[2])) > .025:
                self.turn(heading, guarded=True)
            # Only the next 2m of the route need to be inside the rolling
            # local costmap. The whole reference sweep was validated above.
            speed = (.35 if args.boost else .30 if args.fast else .25)
            if v2_mission:
                speed = LOADED_APPROACH_SPEED if self.require_load else EMPTY_REPOSITION_SPEED
            self.line(goal, 1, speed, braking=.25, heading=heading,
                      guarded=True, guard_horizon=2.)

        def go(self, target):
            """Travel in clear space; use the proven pivot controller to realign."""
            self.announce(f'Travel to ({target[0]:.2f}, {target[1]:.2f})')
            if getattr(self, 'visualizer', None):
                try:
                    self.visualizer.publish_goal(target, math.atan2(target[1]-self.base()[1], target[0]-self.base()[0]))
                except Exception:
                    pass
            distance = math.dist(self.base()[:2], target)
            if distance < .022:
                return
            self.turn(math.atan2(target[1]-self.base()[1], target[0]-self.base()[0]))
            origin = self.base()[:2]
            length = math.dist(origin, target)
            speed = LOADED_TRAVEL_SPEED if self.require_load else EMPTY_TRAVEL_SPEED
            if args.nav2:
                speed = .50 if args.boost else .45 if args.fast else .35
            if v2_mission:
                speed = LOADED_APPROACH_SPEED if self.require_load else EMPTY_REPOSITION_SPEED
            sent_speed = 0.
            speed_stamp = self.sim_time
            deadline = time.monotonic() + max(100, length / speed * 6 + 40)
            previous_distance = length
            progress_time = time.monotonic()
            last_print = 0.
            realignments = 0
            while time.monotonic() < deadline:
                self.tick()
                pose = self.base()
                cross = abs((target[0]-origin[0])*(pose[1]-origin[1])
                            -(target[1]-origin[1])*(pose[0]-origin[0])) / length
                if cross > .30:
                    raise RuntimeError('Route drift exceeded 30 cm; stopping before leaving the clear lane.')
                bearing_error = wrap(math.atan2(target[1]-pose[1], target[0]-pose[0])-pose[2])
                distance = math.dist(pose[:2], target)
                self.navigation_feedback = dict(target=list(target), distance_m=distance,
                    cross_track_m=cross, bearing_error_degrees=math.degrees(bearing_error))
                # Only do an in-place pivot if genuinely stalled near a waypoint, not while cruising mid-aisle.
                if distance < .35 and abs(bearing_error) > .35 and (self.measured_speed or 0.) < .05:
                    realignments += 1
                    if realignments > 8:
                        raise RuntimeError('Repeated waypoint corrections did not converge; see navigation_feedback.')
                    self.brake()
                    self.turn(math.atan2(target[1]-self.base()[1], target[0]-self.base()[0]))
                    sent_speed = 0.
                    speed_stamp = self.sim_time
                    if math.dist(self.base()[:2], target) < previous_distance-.01:
                        previous_distance = math.dist(self.base()[:2], target)
                        realignments = 0
                    # A completed measured pivot is legitimate progress; exclude
                    # its wall-clock duration from the translation watchdog.
                    progress_time = time.monotonic()
                    continue
                v, w, done = point_command(pose, target, speed,
                                          braking=.50 if self.require_load else .65)
                dt = self.sim_time-speed_stamp
                speed_stamp = self.sim_time
                sent_speed = ramp_travel_speed(sent_speed, v, dt, self.require_load)
                # Stop translation for a significant heading correction; braking
                # in the drive plugin remains active when the command drops.
                if v == 0.:
                    sent_speed = 0.
                v = sent_speed
                self.motion = v, w
                distance = math.dist(pose[:2], target)
                if distance < previous_distance-.02:
                    previous_distance = distance
                    progress_time = time.monotonic()
                    realignments = 0
                if done:
                    self.settle()
                    if math.dist(self.base()[:2], target) < .045:
                        return
                if time.monotonic()-progress_time > 35:
                    raise RuntimeError('No measured driving progress for 35 seconds.')
                if time.monotonic()-last_print > 4:
                    measured = 'waiting' if self.measured_speed is None else f'{self.measured_speed*3.6:.2f} km/h'
                    print(f'  Base ({pose[0]:.3f}, {pose[1]:.3f}), remaining {distance:.3f} m; '
                          f'command {v*3.6:.2f} km/h, measured {measured}', flush=True)
                    last_print = time.monotonic()
            raise RuntimeError('Clear-lane travel timed out.')

        def line(self, target, direction, speed=.10, *, braking=None, heading=0., guarded=False,
                 guard_horizon=None):
            """No turns beside the load: precision entry and straight withdrawal."""
            if getattr(self, 'visualizer', None):
                try:
                    self.visualizer.publish_goal(target, heading)
                except Exception:
                    pass
            if abs(wrap(self.base()[2]-heading)) > .035:
                raise RuntimeError('Precision driving requires the measured heading to match the entry axis.')
            world_target = target
            target = frame_xy(world_target, heading)
            origin = frame_pose(self.base(), heading)[:2]
            length = abs(target[0]-origin[0])
            deadline = time.monotonic()+max(90, length/speed*5+30)
            if guard_horizon is not None:
                # A long precision leg also needs time at low simulation RTF.
                deadline = time.monotonic()+max(120, length/speed*10+60)
            speed_stamp = self.sim_time
            clearance_stamp = None
            clearance_pose = None
            progress_position, progress_time = origin[0], self.sim_time
            while time.monotonic() < deadline:
                self.tick()
                world_pose = self.base()
                if guarded:
                    samples = ([world_pose] + travel_samples(world_pose, world_target, heading)
                               if guard_horizon is None else
                               rolling_travel_samples(world_pose, world_target, heading, guard_horizon))
                    new_stamp = self.navigation.guard_path(samples, clearance_stamp)
                    if guard_horizon is not None:
                        if clearance_pose is None or new_stamp != clearance_stamp:
                            clearance_pose = world_pose
                        elif math.dist(world_pose[:2], clearance_pose[:2]) > guard_horizon * .30:
                            self.motion = (0., 0.)
                            self.publish(stop=True)
                            raise RuntimeError('Rear aisle costmap did not refresh while advancing; stopped.')
                    clearance_stamp = new_stamp
                pose = frame_pose(world_pose, heading)
                if guard_horizon is not None:
                    if abs(pose[0] - progress_position) >= .025:
                        progress_position, progress_time = pose[0], self.sim_time
                    elif self.sim_time - progress_time > 8.:
                        raise RuntimeError('Rear aisle has no measured driving progress; stopped.')
                cross = pose[1] - target[1]
                relative_heading = wrap(pose[2])
                if abs(cross) > DOCKING_CROSS_LIMIT or abs(relative_heading) > DOCKING_HEADING_LIMIT:
                    raise RuntimeError(
                        f'{self.stage}: docking alignment exceeded its limit. '
                        f'Lateral error {cross * 1000:+.1f} mm (limit {DOCKING_CROSS_LIMIT * 1000:.0f} mm), '
                        f'heading error {math.degrees(relative_heading):+.2f}° '
                        f'(limit {math.degrees(DOCKING_HEADING_LIMIT):.2f}°).')
                v, w, done = line_command(pose, target, direction, speed, braking=braking)
                if braking is not None and v != 0.:
                    v = math.copysign(ramp_travel_speed(
                        abs(self.motion[0]), abs(v), self.sim_time - speed_stamp, self.require_load), v)
                speed_stamp = self.sim_time
                self.motion = v, w
                if done:
                    if braking is None:
                        self.settle(.7)
                    else:
                        self.brake()
                    final = frame_pose(self.base(), heading)
                    if abs(final[0]-target[0]) > .02 or abs(final[1]-target[1]) > .018 or abs(final[2]) > .025:
                        raise RuntimeError('Docking position did not pass measured alignment checks.')
                    return
            raise RuntimeError('Precision driving timed out.')

        def align(self, target):
            if args.nav2 and not args.legacy_handling:
                return self.align_centerline(target)
            return self.align_legacy(target)

        def align_centerline(self, target):
            """One selected straight approach, then only the needed final turn."""
            if self.sim_time-getattr(self, 'braked_at_sim_time', -100.) >= .15:
                self.brake()
            self.navigation.refresh_clearance()
            loaded = self.require_load
            pose = self.base()
            plan = choose_staging_plan(pose, target, loaded, self.navigation.path_clear)
            if plan is None:
                raise RuntimeError('No clear centreline approach; forklift remains stopped. Check docking clearance.')
            goal, heading = plan
            if goal is not None:
                self.announce(f'CENTRELINE APPROACH | ({goal[0]:.2f}, {goal[1]:.2f})')
                # Nav2 normally hands off pointing down the approach aisle.
                # Do not pivot to chase the nominal X coordinate.
                if abs(wrap(heading-self.base()[2])) > .025:
                    self.turn(heading, guarded=True)
                speed = ((LOADED_APPROACH_SPEED if loaded else EMPTY_REPOSITION_SPEED) if v2_mission
                         else (.25 if loaded else .32) if args.boost else (.22 if loaded else .30))
                self.line(goal, 1, speed, braking=.25,
                          heading=heading, guarded=True)
            if abs(wrap(self.base()[2])) > .025:
                self.announce('DOCKING | Final turn towards the load')
                self.turn(0., guarded=True)
            if not staging_ready(self.base(), target, loaded):
                raise RuntimeError('Measured staging alignment is outside its limits; refusing fork insertion.')
            self.announce('DOCKING ALIGNED | Ready for straight fork insertion')

        def align_legacy(self, target):
            # Retain the previously successful Nav2 handoff positions. Skip a
            # redundant position correction only for an already centred,
            # fork-facing base behind the insertion target. No Nav2 tolerance
            # changes or bypass of line()'s measured docking checks.
            def near_centerline():
                x, y, heading = self.base()
                return -.35 <= x-target[0] <= .05 and abs(y-target[1]) < .018
            if args.nav2 and near_centerline() and abs(wrap(self.base()[2])) <= .10:
                if abs(wrap(self.base()[2])) > .025:
                    self.turn(0.)
                if near_centerline() and abs(wrap(self.base()[2])) <= .025:
                    self.announce('DOCKING ALIGNED | No redundant reposition')
                    return
            # Stay in the checked clear space between adjacent staging pallets.
            # The former 0.85 m backoff could turn too close to the previous load.
            for attempt in range(3):
                candidate = target if attempt == 0 else [target[0]+.45, target[1]]
                self.go(candidate)
                self.turn(0.)
                if abs(self.base()[1]-target[1]) < .038 and abs(self.base()[0]-candidate[0]) < .050:
                    return
            raise RuntimeError('Could not align in the approach lane; forks have not entered the load.')

        def supported(self, pallet_name=None, box_name=None, shelf_xy=None, height=None):
            p_name = pallet_name or getattr(self, 'active_pallet', 'pallet')
            b_name = box_name or getattr(self, 'active_box', 'test_box')
            s_xy = shelf_xy or self.plan['shelf_xy']
            h = height or self.plan['height']
            return pallet_supported(self.poses[p_name], self.poses[b_name],
                                    s_xy, h, half_extents, box_on_pallet)

        def pick_load(self, pickup_info):
            pallet_model = pickup_info['pallet_model']
            box_model = pickup_info['box_model']
            self.active_pallet = pallet_model
            self.active_box = box_model
            initial_p = self.poses[pallet_model]
            initial_b = self.poses[box_model]

            self.announce(f'Entering {pallet_model} with forks lowered')
            px, py = pickup_info['position_xy_m']
            if math.dist(self.poses[pallet_model][:2], (px, py)) > .025 or abs(yaw(self.poses[pallet_model][3])) > .025:
                raise RuntimeError(f'Selected pallet {pallet_model} moved before pickup; re-run a fresh trial.')

            insert = [px - 1.19, py]
            approach = [px - 2.7, py]
            self.line(insert, 1, EMPTY_REPOSITION_SPEED if v2_mission else .24 if args.boost else .22)

            self.announce(f'Lifting: verifying that BOTH {pallet_model} and {box_model} rise')
            self.lift_to(LOADED_TRAVEL_HEIGHT if v2_mission else .16, loaded=True)
            self.settle(1.)
            pallet = self.poses[pallet_model]
            box = self.poses[box_model]
            if pallet[2] < initial_p[2] + .075 or box[2] < initial_b[2] + .075 or not box_on_pallet(pallet, box):
                raise RuntimeError(f'Pickup failed: {pallet_model} and {box_model} did not both rise on the forks.')

            x, y, h = self.base()
            dx, dy = pallet[0] - x, pallet[1] - y
            self.carry_offset = (math.cos(h) * dx + math.sin(h) * dy, -math.sin(h) * dx + math.cos(h) * dy)
            self.require_load = True
            self.check_load()

            if args.nav2 and not args.legacy_handling:
                # Publish the new map and loaded footprint only after BOTH
                # physical models have lifted and load support is verified.
                self.navigation.map.remove_lifted_load(pallet_model, box_model)
                self.navigation.update_footprint()
                self.navigation.refresh_clearance()
                departure = departure_choice(self.base(), approach, self.navigation.path_clear)
                if departure == 'blocked':
                    # The old static pallet cell can survive one asynchronous
                    # costmap publication. Recheck once while stationary.
                    self.navigation.refresh_clearance()
                    departure = departure_choice(self.base(), approach, self.navigation.path_clear)
                if departure == 'forward':
                    self.announce('DIRECT DEPARTURE | Load verified; Nav2 continues from pickup pose')
                    return
                if departure == 'blocked':
                    raise RuntimeError('Both forward and withdrawal paths are blocked; forklift remains stopped.')
                self.announce('CLEARANCE FALLBACK | Forward departure blocked; withdrawing straight')
                self.line(approach, -1, LOADED_APPROACH_SPEED if v2_mission else .25 if args.boost else .22 if args.fast else .12,
                          braking=.25, guarded=True)
                return

            self.announce(f'Reversing away from {pallet_model} pickup before turning')
            withdrawal_start = time.monotonic()
            withdrawal_sim_start = self.sim_time
            if args.fast:
                self.line(approach, -1, .25 if args.boost else .22, braking=.25)
            else:
                self.line(approach, -1, .12)
            print(f'  Pickup withdrawal complete in {time.monotonic()-withdrawal_start:.1f} s elapsed '
                  f'({self.sim_time-withdrawal_sim_start:.1f} s simulated).', flush=True)
            if args.nav2:
                self.navigation.map.remove_lifted_load(pallet_model, box_model)

        def shelf_line(self, target, direction):
            if not v2_mission:
                self.line(target, direction, (.09 if args.boost else .08) if direction > 0
                          else (.12 if args.boost else .10))
                return
            self.v2_shelf_precision = True
            try:
                self.line(target, direction, SHELF_INSERT_SPEED if direction > 0 else EMPTY_WITHDRAW_SPEED)
                self.brake()
            finally:
                self.motion = (0., 0.)
                self.v2_shelf_precision = False
                self.publish(stop=True)

        def place_load(self, shelf_xy, height, shelf_approach):
            pallet_model = self.active_pallet
            box_model = self.active_box

            self.align(shelf_approach)
            if v2_mission:
                self.brake()
            self.announce(f'Raising to shelf surface {height:.2f} m')
            raise_target, release_target = shelf_targets(height) if v2_mission else (height+.10, height+.005)
            self.lift_to(raise_target, loaded=True)

            pallet = self.poses[pallet_model]
            hx, hy, hz = half_extents(pallet[3], (.8, .6, .14))
            if not height + .035 < pallet[2] - hz < height + .085:
                raise RuntimeError(f'Loaded pallet {pallet_model} did not reach the required shelf clearance.')

            target = [shelf_xy[0] - self.carry_offset[0], shelf_xy[1] - self.carry_offset[1]]
            if v2_mission:
                target[0] -= .025  # Stage 3 mast clearance and pallet support.
            self.announce(f'Inserting {pallet_model} above shelf space ({shelf_xy[0]:.2f}, {shelf_xy[1]:.2f})')
            self.shelf_line(target, 1)

            pallet = self.poses[pallet_model]
            hx, hy, hz = half_extents(pallet[3], (.8, .6, .14))
            if abs(pallet[0] - shelf_xy[0]) + hx >= .465 or abs(pallet[1] - shelf_xy[1]) + hy >= .36:
                raise RuntimeError(f'Pallet {pallet_model} is not over the empty shelf space; refusing to lower.')

            self.announce(f'Lowering until shelf supports {pallet_model}')
            self.require_load = False
            self.lift_to(release_target, loaded=True)
            self.settle(2.)
            if not self.supported(pallet_model, box_model, shelf_xy, height):
                raise RuntimeError(f'Load {pallet_model} has not settled on destination shelf; holding for inspection.')

            self.announce('Withdrawing forks without moving the placed load')
            self.shelf_line(shelf_approach, -1)
            self.settle(1.)
            if not self.supported(pallet_model, box_model, shelf_xy, height):
                raise RuntimeError(f'Load {pallet_model} moved during withdrawal; placement did not pass.')

            pallet = self.poses[pallet_model]
            hx, hy, hz = half_extents(pallet[3], (.8, .6, .14))
            if self.base()[0] + 1.52 > pallet[0] - hx - .04:
                raise RuntimeError('Forks have not fully cleared the pallet; holding lift.')

            self.lift_to(0.)
            self.settle(1.)
            if not self.supported(pallet_model, box_model, shelf_xy, height):
                raise RuntimeError('Final shelf support check failed.')
            if args.retrieval:
                self.navigation.map.mark_load_placed(pallet_model, box_model,
                                                     self.poses[pallet_model], self.poses[box_model])

        def track_retrieval_load(self, load):
            """Activate and track only the selected initial shelf pair."""
            from tf2_msgs.msg import TFMessage
            from rclpy.qos import qos_profile_sensor_data
            self.active_pallet, self.active_box = load['pallet_model'], load['box_model']
            new_names = [n for n in (self.active_pallet,self.active_box) if n not in self.model_names]
            if new_names:
                self.brake()
                for n in new_names:
                    self.model_names[n] = n
                    self.create_subscription(TFMessage, '/trial/'+n+'/pose',
                                             lambda msg, name=n: self.on_pose(name,msg), qos_profile_sensor_data)
                bridge_topics = ['/trial/'+n+'/pose@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V' for n in new_names]
                process = subprocess.Popen(['ros2','run','ros_gz_bridge','parameter_bridge', *bridge_topics],
                                           stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
                self.processes.append(process)
                nav2_processes.append(process)
                if load.get('initial_stock'):
                    self.announce('RETRIEVAL | Activating selected shelf pallet and carton physics')
                    def advance(seconds):
                        start=self.sim_time
                        deadline=time.monotonic()+60.
                        while self.sim_time-start<seconds and time.monotonic()<deadline:
                            self.tick(check=False)
                        if self.sim_time-start<seconds:
                            raise RuntimeError('Gazebo clock did not advance during shelf activation.')
                    activate_stock(load,root/'robot_assets.sdf',temp,advance)
            self.motion = (0.,0.)
            deadline = time.monotonic()+60.
            while not self.fresh() and time.monotonic()<deadline:
                self.tick(check=False)
            if not self.fresh():
                raise RuntimeError('Selected shelf pallet/box feedback unavailable; stopped.')

        def retrieve_load(self, load, row, rack_center_y):
            p_name, b_name = self.active_pallet, self.active_box
            shelf_xy, height = load['position_xy_m'], load['height']
            p0, b0 = self.poses[p_name], self.poses[b_name]
            hx, hy, hz = half_extents(p0[3], (.8,.6,.14))
            if (not self.supported(p_name,b_name,shelf_xy,height)
                    or abs(p0[1]-shelf_xy[1])+hy >= .36 or abs(yaw(p0[3])) > .04):
                raise RuntimeError('Selected pallet is not correctly seated in its shelf slot.')
            approach = [shelf_xy[0]-2.7,p0[1]]
            self.travel_aisle([],approach,'shelf retrieval approach',shelf_row=row,
                              shelf_center_y=rack_center_y,retrieval=True)
            self.align(approach)
            self.brake()
            if math.dist(self.poses[p_name][:3],p0[:3]) > .025:
                raise RuntimeError('Selected pallet moved before retrieval.')
            raise_target, engage_target = shelf_targets(height)
            self.announce(f'RETRIEVE | Raise empty forks under shelf at {height:.2f} m')
            self.lift_to(engage_target)
            self.shelf_line([p0[0]-1.18,p0[1]],1)
            self.settle(.5)
            if (math.dist(self.poses[p_name][:3],p0[:3]) > .025
                    or not self.supported(p_name,b_name,shelf_xy,height)):
                raise RuntimeError('Pallet shifted during fork insertion; holding for inspection.')
            self.announce('RETRIEVE | Lifting pallet and box above the deck')
            self.lift_to(raise_target, loaded=True)
            self.settle(.6)
            p, b = self.poses[p_name],self.poses[b_name]
            hx,hy,hz=half_extents(p[3],(.8,.6,.14))
            if (p[2]-hz < height+.035 or b[2]-b0[2] < .035
                    or math.dist(p[:2],p0[:2]) > .06 or not box_on_pallet(p,b)):
                raise RuntimeError('Pallet and box did not physically clear the shelf.')
            x,y,h=self.base(); dx,dy=p[0]-x,p[1]-y
            self.carry_offset=(math.cos(h)*dx+math.sin(h)*dy,-math.sin(h)*dx+math.cos(h)*dy)
            self.require_load=True
            self.check_load()
            self.announce('RETRIEVE | Withdrawing pallet at precision speed')
            self.shelf_line(approach,-1)
            p=self.poses[p_name]; hx,hy,hz=half_extents(p[3],(.8,.6,.14))
            front=shelf_xy[0]-.475
            if p[0]+hx >= front-.035 or self.base()[0]+1.52 >= front-.035:
                raise RuntimeError('Pallet or forks still overlap shelf; refusing to lower.')
            self.lift_to(LOADED_TRAVEL_HEIGHT,loaded=True)
            self.settle(.6)
            self.check_load()
            self.navigation.map.remove_lifted_load(p_name,b_name)
            self.navigation.update_footprint()
            self.navigation.refresh_clearance()
            self.announce('RETRIEVE PASS | Shelf load verified at low travel height')

        def place_dispatch(self, point, approach):
            p_name,b_name=self.active_pallet,self.active_box
            self.align(approach)
            self.brake()
            target=[point[0]-self.carry_offset[0],point[1]-self.carry_offset[1]]
            self.announce('DISPATCH | Align carried load over the marked bay')
            self.line(target,1,LOADED_APPROACH_SPEED,braking=.25,guarded=True)
            p=self.poses[p_name]
            if abs(p[0]-point[0])>.075 or abs(p[1]-point[1])>.055:
                raise RuntimeError('Pallet is not centered at the dispatch bay; refusing to lower.')
            self.require_load=False
            self.lift_to(0.,loaded=True)
            self.settle(1.5)
            def supported():
                return dispatch_supported(self.poses[p_name],self.poses[b_name],point,half_extents,box_on_pallet)
            if not supported():
                raise RuntimeError('Dispatch pallet did not settle on the floor.')
            self.announce('DISPATCH | Withdrawing empty forks')
            self.shelf_line(approach,-1)
            self.settle(1.)
            p=self.poses[p_name]; hx,_,_=half_extents(p[3],(.8,.6,.14))
            if not supported() or self.base()[0]+1.52 > p[0]-hx-.04:
                raise RuntimeError('Dispatch load shifted or forks have not cleared the pallet.')
            self.navigation.map.mark_load_placed(p_name,b_name,self.poses[p_name],self.poses[b_name])
            self.navigation.update_footprint()
            self.navigation.refresh_clearance()
            self.announce('DISPATCH PASS | Pallet physically supported and forks clear')

        def return_to_start(self, return_route, park_pose):
            self.announce('Returning to warehouse starting point and parking')
            self.require_load = False
            self.travel_aisle(return_route, park_pose[:2], 'parking approach', parking=True)
            self.turn(park_pose[2])
            self.brake()
            self.settle(1.5)
            cur_x, cur_y, cur_h = self.base()
            if math.dist((cur_x, cur_y), park_pose[:2]) > .15 or abs(wrap(cur_h - park_pose[2])) > .06:
                raise RuntimeError(f'Parking position ({cur_x:.2f}, {cur_y:.2f}) not aligned with start.')
            self.announce(f'Parked cleanly at ({cur_x:.2f}, {cur_y:.2f}), heading {math.degrees(cur_h):+.1f} deg')

        def prepare_motion(self):
            self.announce('Waiting for selected robot, pallet, box and lift feedback')
            deadline = time.monotonic() + 45
            while not self.fresh() and time.monotonic() < deadline:
                self.tick(check=False)
            if not self.fresh():
                now = time.monotonic()
                missing = [name for name in self.model_names if now - self.stamps.get(name, 0.) >= 3.5]
                if self.lift is None or now - self.lift_stamp >= 3.5:
                    missing.append('lift joint')
                raise RuntimeError(f'Missing Gazebo feedback for {", ".join(missing)}. See gazebo_trial.log.')
            print('MOTION FEEDBACK READY | Forklift, pallets, boxes and lift joint received.', flush=True)
            if abs(self.lift) > .008:
                self.lift_to(0.)
            else:
                self.goal = self.sent_lift = 0.
            self.settle(.15)

        def verify_v2_sensors(self):
            self.navigation.wait_until(
                lambda: bool(getattr(self, 'sensor_status', None))
                and not self.sensor_status['missing']
                and self.sensor_status['slam_map_received']
                and self.sensor_status['costmap_received']
                and self.fresh() and mast_retracted(self.v2_mast, self.v2_carriage),
                90., 'V2 sensor, map, costmap or mast readiness timed out.')
            print('V2 WAREHOUSE READY | Both cameras, LiDAR map, costmaps and retracted mast verified.', flush=True)

        def run_test(self):
            self.prepare_motion()
            if args.nav2:
                self.navigation.prepare(prompt=True)

            if self.plan.get('mode') == 'two_boxes':
                b1 = self.plan['box1']
                b2 = self.plan['box2']

                # --- MISSION STEP 1: Pick up Box 1 ---
                self.announce('--- MISSION STEP 1/5: Pick up Box 1 (Station 6) ---')
                self.travel_aisle(b1['empty_route'], b1['pickup_approach'], 'Box 1 pickup approach', pickup=True)
                self.align(b1['pickup_approach'])
                self.pick_load(b1['pickup'])

                # --- MISSION STEP 2: Carry & Place Box 1 ---
                self.announce('--- MISSION STEP 2/5: Carry & Place Box 1 on Shelf Slot 1 ---')
                self.travel_aisle(b1['carry_route'], b1['shelf_approach'], 'Box 1 shelf approach')
                self.place_load(b1['shelf_xy'], b1['height'], b1['shelf_approach'])
                self.announce('Box 1 placed successfully on shelf slot 1!')

                # --- MISSION STEP 3: Transition & Pick up Box 2 ---
                self.announce('--- MISSION STEP 3/5: Transition & Pick up Box 2 (Station 5) ---')
                self.travel_aisle(self.plan['transition_route'], b2['pickup_approach'], 'Box 2 pickup approach',
                                  pickup=True)
                self.align(b2['pickup_approach'])
                self.pick_load(b2['pickup'])

                # --- MISSION STEP 4: Carry & Place Box 2 ---
                self.announce('--- MISSION STEP 4/5: Carry & Place Box 2 on Shelf Slot 0 ---')
                self.travel_aisle(b2['carry_route'], b2['shelf_approach'], 'Box 2 shelf approach')
                self.place_load(b2['shelf_xy'], b2['height'], b2['shelf_approach'])
                self.announce('Box 2 placed successfully on shelf slot 0!')

                # --- MISSION STEP 5: Return to Home Station & Park ---
                self.announce('--- MISSION STEP 5/5: Return to Home Station & Park ---')
                self.return_to_start(self.plan['return_route'], self.plan['park_pose'])

                if not self.supported(b1['pickup']['pallet_model'], b1['pickup']['box_model'], b1['shelf_xy'], b1['height']):
                    raise RuntimeError('Box 1 final shelf support check failed.')
                if not self.supported(b2['pickup']['pallet_model'], b2['pickup']['box_model'], b2['shelf_xy'], b2['height']):
                    raise RuntimeError('Box 2 final shelf support check failed.')

                self.announce('PASS: Complete 2-box pick, place, and return-to-park mission verified!')

            else:
                self.set_route(self.plan['empty_route'])
                for target in self.plan['empty_route'][:-1]:
                    self.go(target)
                self.align(self.plan['pickup_approach'])
                self.pick_load(self.plan['pickup'])
                self.set_route(self.plan['carry_route'])
                for target in self.plan['carry_route'][:-1]:
                    self.go(target)
                self.place_load(self.plan['shelf_xy'], self.plan['height'], self.plan['shelf_approach'])
                self.announce('PASS: pickup, warehouse travel, shelf placement and fork withdrawal verified')

    log_directory = ('forklift_v2_perf_retrieval_web_logs' if args.v2_performance and args.retrieval
                     else 'forklift_v2_perf_web_logs' if args.v2_performance
                     else 'forklift_v2_nav_logs' if v2_test else 'forklift_v2_retrieval_web_logs' if args.retrieval else 'forklift_v2_web_logs' if v2_mission else 'web_logs' if args.web else 'nav2_mission_logs' if args.nav2 else 'nav2_logs' if args.nav2_test
                     else 'sensor_logs' if args.sensor_check else 'test_logs')
    logs = root/log_directory
    logs.mkdir(exist_ok=True)
    world = temp/'automatic_world.sdf'
    if args.web:
        names = ['warehouse_forklift'] + [station[key] for station in layout['pickup_stations']
                                         for key in ('pallet_model', 'box_model')]
        load_models = {name: name for name in names[1:]}
    elif args.nav2_test or v2_test:
        names = ['warehouse_forklift']
        load_models = dict(warehouse_forklift='warehouse_forklift')
    elif plan.get('mode') == 'two_boxes':
        b1_p = plan['box1']['pickup']['pallet_model']
        b1_b = plan['box1']['pickup']['box_model']
        b2_p = plan['box2']['pickup']['pallet_model']
        b2_b = plan['box2']['pickup']['box_model']
        names = ['warehouse_forklift', b1_p, b1_b, b2_p, b2_b]
        load_models = {b1_p: b1_p, b1_b: b1_b, b2_p: b2_p, b2_b: b2_b}
    else:
        names = ['warehouse_forklift', plan['pickup']['pallet_model'], plan['pickup']['box_model']]
        load_models = dict(pallet=plan['pickup']['pallet_model'], test_box=plan['pickup']['box_model'])
    os.environ['GZ_PARTITION'] = 'warehouse_trial_'+str(os.getpid())
    os.environ['ROS_DOMAIN_ID'] = str(60+os.getpid()%40)
    configure_dds(temp)
    graphics_env, software_rendering = dashboard_environment(args.render_backend if live_dashboard else 'system')
    headless_sensors = live_dashboard and not args.windowed_sensors
    source_world = (build_v2_navigation_world(temp/'v2_navigation_source.sdf') if v2_test
                    else build_v2_warehouse(temp/'v2_warehouse_source.sdf', retrieval=layout if args.retrieval else None,
                                            performance=args.v2_performance, physics_step_ms=args.physics_step_ms or 2) if v2_mission
                    else root/'warehouse_world.sdf')
    # Parked stock has collisions but is static and has no pose publishers.
    # The selected pair is activated and given publishers at mission start.
    prepare_world(source_world, world, tracked_models=names,
                  enable_sensors=live_dashboard, reduced_graphics=software_rendering,
                  camera_quality=args.camera_quality)
    topics = ['/forklift/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model']
    if v2:
        topics.append('/forklift/mast_cmd@std_msgs/msg/Float64]gz.msgs.Double')
    topics += ['/trial/'+name+'/pose@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V' for name in names]
    if navigation_enabled:
        topics.append('/forklift/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry')
    if live_dashboard:
        clock = '/world/loading_dock_warehouse/clock'
        topics.append(f'{clock}@rosgraph_msgs/msg/Clock[gz.msgs.Clock')
    gazebo = gazebo_gui = bridge = rviz = node = sensor_probe = None
    dashboard = web_server = None
    sensor_bindings = None
    gazebo_commands = None
    nav2_processes = []
    interrupted = False
    result, reason = 'STOPPED', 'Interrupted or startup failed'
    with (logs/'gazebo_trial.log').open('w', encoding='utf-8') as log:
        try:
            if args.web:
                from warehouse_web import Dashboard, ORIGINS, start_dashboard
                dashboard = Dashboard(layout, camera_quality=args.camera_quality)
                web_server = start_dashboard(dashboard)
                if args.camera_quality != 'economy':
                    from warehouse_video import PROFILES
                    profile = PROFILES[args.camera_quality]
                    print(f'CAMERA PROFILE | {args.camera_quality.upper()} {profile["width"]}x{profile["height"]} at up to {profile["fps"]} simulated FPS | continuous JPEG streaming', flush=True)
                print(f'WAREHOUSE CONTROL | Open {ORIGINS[1]} in your browser.', flush=True)
            if live_dashboard:
                context = 'EGL' if headless_sensors else 'windowed'
                print(f'RViz live LiDAR mapping and fork camera | Sensor context: {context}',
                      flush=True)
                if args.rviz_only:
                    print('RVIZ ONLY | Gazebo server and sensors running without the Gazebo window.',
                          flush=True)
                if map_focused_rviz:
                    print('PERFORMANCE | Lightweight RViz map (15 FPS); duplicate camera views disabled. '
                          'Camera feeds remain on web and phone.', flush=True)
            if args.web:
                print(f'Browser missions | Log: {log.name}', flush=True)
                if args.retrieval:
                    print('RETRIEVAL PILOT | 48 parked shelf loads, on-demand physics, 3 dispatch bays | Store and Retrieve enabled.', flush=True)
                if v2_mission:
                    print(f'FORKLIFT V2 | Full warehouse | {speed_profile.name.upper()} drive, Fast Lift, 4 shelf levels | Trial Level 1.', flush=True)
            elif args.nav2_test:
                print(f'WAREHOUSE NAV2 TEST | Unloaded aisle drive | Log: {log.name}', flush=True)
            elif args.sensor_check:
                print('WAREHOUSE SENSOR CHECK | Forklift parked | Both cameras and LiDAR', flush=True)
                print(f'Sensor and mapping diagnostics: {log.name}', flush=True)
            elif plan.get('mode') == 'two_boxes':
                print(f'WAREHOUSE PICK AND PLACE: 2-Box Multi-Station Mission + Return to Park\n'
                      f'Box 1: {plan["box1"]["pickup"]["position_xy_m"]} -> {plan["rack"]} Level {args.level} Slot 1\n'
                      f'Box 2: {plan["box2"]["pickup"]["position_xy_m"]} -> {plan["rack"]} Level {args.level} Slot 0\n'
                      f'Return to start: {plan["park_pose"][:2]}\n'
                      f'Log: {logs / "gazebo_trial.log"}', flush=True)
            else:
                print(f'WAREHOUSE PICK AND PLACE v6: wheel contact fix; 8 km/h empty, 6 km/h loaded\nPickup {args.pickup}: {plan["pickup"]["position_xy_m"]}'
                      f' -> {args.row} row, {plan["rack"]}, level {args.level} ({plan["height"]:.2f} m).'
                      '\nKnown-layout route; wheel/fork commands only. The simulation stays open afterwards.'
                      '\nLog: '+str(logs/'gazebo_trial.log'), flush=True)
            gazebo_command = ['gz', 'sim', '-r', '-v', '3']
            if headless_sensors:
                gazebo_command += ['-s', '--headless-rendering']
            gazebo = subprocess.Popen([*gazebo_command, str(world)], stdout=log,
                                      stderr=subprocess.STDOUT, start_new_session=True,
                                      env=graphics_env)
            if headless_sensors and not args.rviz_only:
                gazebo_gui = GazeboGui(log, graphics_env)
            if live_dashboard:
                if not args.sensor_check:
                    try:
                        gazebo_commands = GazeboCommands()
                    except (ImportError, OSError) as exc:
                        print(f'Direct Gazebo commands unavailable: {exc}', file=log, flush=True)
                        print('Using ros_gz_bridge for wheel and lift commands.', flush=True)
                    else:
                        print('MOTION COMMANDS | Direct Gazebo Transport for wheels and lift.', flush=True)
                try:
                    sensor_bindings = load_gazebo_sensor_bindings()
                except (ImportError, OSError) as exc:
                    print(f'Gazebo sensor bindings could not load: {exc}', file=log, flush=True)
                    print('Using ros_gz_bridge for live sensors. See gazebo_trial.log for the binding error.',
                          flush=True)
                topics.extend(
                    bridge for bridge in SENSOR_BRIDGES
                    if sensor_bindings is None or '/camera_info@' in bridge
                )
            if gazebo_commands is None and not args.sensor_check:
                topics.extend([f'{DRIVE_COMMAND_TOPIC}@geometry_msgs/msg/Twist]gz.msgs.Twist',
                               f'{LIFT_COMMAND_TOPIC}@std_msgs/msg/Float64]gz.msgs.Double'])
            if live_dashboard:
                topics += ['--ros-args', '-r', f'{clock}:=/clock']
            bridge = subprocess.Popen(['ros2','run','ros_gz_bridge','parameter_bridge']+topics,
                                      stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
            if live_dashboard:
                start_slam(root, log, nav2_processes)
                rviz_config = root / 'warehouse_rviz.rviz'
                if map_focused_rviz:
                    rviz_config = prepare_performance_rviz(rviz_config, temp/'performance.rviz')
                rviz = subprocess.Popen(['rviz2', '-d', str(rviz_config),
                                         '--ros-args', '-p', 'use_sim_time:=true'], stdout=log,
                                        stderr=subprocess.STDOUT, start_new_session=True, env=graphics_env)
            rclpy.init()
            if live_dashboard:
                diagnostic = f'ROS middleware: {get_rmw_implementation_identifier()}'
                print(diagnostic, flush=True)
                print(diagnostic, file=log, flush=True)
            required_processes = [gazebo, bridge]
            if args.rviz_only:
                required_processes.append(rviz)
            elif gazebo_gui is not None:
                required_processes.append(gazebo_gui)
            node = WarehouseTrial(logs, required_processes, load_models, gazebo_commands)
            native_video = (dashboard.video if dashboard is not None
                            and (v2_mission or args.camera_quality == 'hd60' or args.performance or args.camera_quality == 'compact')
                            and sensor_bindings is not None else None)
            if dashboard is not None:
                node.dashboard = dashboard
                if native_video is None:
                    dashboard.attach_cameras(node)
            if live_dashboard:
                if sensor_bindings is not None:
                    node.sensor_relay = SensorRelay(node, sensor_bindings, log, video=native_video)
                    if native_video is not None:
                        print('CAMERA | Native camera frames feed the JPEG encoder directly; ROS sensor relay unchanged.', flush=True)
                    print('Gazebo LiDAR and fork camera relay active on the mission node.', flush=True)
                if navigation_enabled:
                    from warehouse_navigation import (
                        WarehouseNavigation, write_mission_costmap_overrides,
                    )

                    navigation_processes = []
                    node.navigation = WarehouseNavigation(
                        node, world, navigation_processes, mission=args.nav2,
                        fast=args.fast, boost=args.boost, turbo=args.turbo,
                        v2_fast_cruise=args.v2_fast_cruise)
                    overrides = write_mission_costmap_overrides(
                        temp, fast=args.fast, boost=args.boost, turbo=args.turbo,
                        v2_fast_cruise=args.v2_fast_cruise) if args.nav2 or (v2_test and args.fast) else None
                    if args.fast or args.v2_fast_cruise:
                        empty = speed_profile.empty
                        loaded = speed_profile.loaded
                        profile = speed_profile.name.upper() + ' PROFILE' + (' (experimental)' if args.boost or args.v2_fast_cruise else '')
                        print(f'{profile} | Nav2 cruise up to {empty:.2f} m/s empty and '
                              f'{loaded:.2f} m/s loaded.', flush=True)
                    try:
                        start_costmap(root, log, navigation_processes, navigate=True,
                                      costmap_overrides=overrides)
                    finally:
                        nav2_processes.extend(navigation_processes)
                    on_map_ready = None
                else:
                    on_map_ready = partial(start_costmap, root, log, nav2_processes)
                monitor_sensors(node, logs/'gazebo_sensor_delivery.txt', on_map_ready,
                                parked=args.sensor_check)
                sensor_probe = subprocess.Popen(
                    [sys.executable, str(root/'warehouse_sensor_relay.py')],
                    stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
            if dashboard is not None:
                dashboard.run(node)
            elif args.nav2_test:
                node.navigation.prepare(prompt=True)
                if v2_test:
                    node.navigation.wait_until(
                        lambda: bool(getattr(node, 'sensor_status', None))
                        and not node.sensor_status['missing']
                        and node.sensor_status['slam_map_received']
                        and node.sensor_status['costmap_received']
                        and mast_retracted(node.v2_mast, node.v2_carriage),
                        90., 'V2 sensor, map, costmap or mast readiness timed out.')
                    print('V2 READY | Both cameras, LiDAR map, Nav2 costmaps and retracted mast verified.', flush=True)
                    node.navigation.drive_to(plan['goal_pose'], 'V2 obstacle detour goal')
                    if node.navigation.peak_detour < .70:
                        raise RuntimeError('V2 did not demonstrate a detour around the central obstacle.')
                    for waypoint, label in zip(plan['return_waypoints'], (
                            'V2 return east staging', 'V2 return west staging', 'V2 return to start')):
                        node.navigation.drive_to(waypoint, label)
                    print('V2 STAGE 4 PASS | Outbound obstacle detour and autonomous return verified.', flush=True)
                else:
                    node.navigation.drive_to(plan['goal_pose'], 'unloaded aisle goal')
                result, reason = 'PASS', ''
            elif args.sensor_check:
                node.stage = 'Parked sensor check'
                while all(process.poll() is None for process in required_processes):
                    rclpy.spin_once(node, timeout_sec=.1)
                    if not rclpy.ok():
                        raise KeyboardInterrupt
                    if bridge.poll() is not None:
                        raise RuntimeError('ROS bridge exited. See gazebo_trial.log.')
                if gazebo.poll() not in (None, 0) or bridge.poll() is not None:
                    raise RuntimeError('Gazebo server or bridge exited. See gazebo_trial.log.')
                viewer_name = 'RViz' if args.rviz_only else 'Gazebo'
                result, reason = 'CLOSED', f'{viewer_name} window closed'
            else:
                node.run_test()
                result, reason = 'PASS', ''
        except KeyboardInterrupt:
            interrupted = True
            result, reason = 'INTERRUPTED', 'Stopped from terminal'
        except Exception as exc:
            reason = str(exc)
            if dashboard is not None:
                dashboard.update('error', reason)
            print('\nTEST STOPPED: '+reason+'\nLog: '+str(logs/'gazebo_trial.log'), flush=True)
        finally:
            if node:
                node.motion = (0., 0.)
                node.publish(stop=True)
            report = node.snapshot() if node else dict(plan=plan)
            report.update(result=result, reason=reason)
            (logs/'trial_result.json').write_text(json.dumps(report, indent=2), encoding='utf-8')
            try:
                if not interrupted and rclpy.ok():
                    viewer = rviz if args.rviz_only else gazebo_gui or gazebo
                    inspect(node, viewer, pause=not live_dashboard,
                            viewer_name='RViz' if args.rviz_only else 'Gazebo')
            finally:
                if dashboard is not None:
                    dashboard.close()
                if web_server is not None:
                    web_server.shutdown()
                    web_server.server_close()
                if node:
                    node.destroy_node()
                if rclpy.ok():
                    rclpy.shutdown()
                stop_process(sensor_probe)
                stop_process(rviz)
                for process in reversed(nav2_processes):
                    stop_process(process)
                stop_process(bridge)
                if gazebo_gui is not None:
                    stop_process(gazebo_gui.process)
                stop_process(gazebo)
    return 0 if result in ('PASS', 'CLOSED') else 130 if interrupted else 1


if __name__ == '__main__':
    sys.exit(main())
