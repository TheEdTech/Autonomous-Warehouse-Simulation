#!/usr/bin/env python3
"""Isolated Forklift V2 lift, placement and retrieval verification in Gazebo."""
import argparse
from functools import partial
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import time

from build_forklift_v2_lift_test import (
    ROOT, WORLD_NAME, LOADED_WORLD_NAME, MODEL_NAME, PREFIX, MAST_JOINT, CARRIAGE_JOINT,
    MAST_LIMIT, CARRIAGE_LIMIT, FORK_TOP_AT_REST, build,
    PALLET_NAME, BOX_NAME, PALLET_UNDERSIDE_M,
    RETRIEVAL_WORLD_NAME, RETRIEVAL_HOME_X, RETRIEVAL_PALLET_X, RETRIEVAL_DISPATCH_X,
)

MAX_TRAVEL = MAST_LIMIT + CARRIAGE_LIMIT
TARGET_HEIGHTS = (.60, 1.30, 2.00, 2.70, FORK_TOP_AT_REST)
# Include pallet underside clearance above all four real shelf surfaces.
LOADED_TARGET_HEIGHTS = (.68, 1.38, 2.08, 2.78, FORK_TOP_AT_REST)
# Keep the original successful unladen rates. The loaded trial is slightly
# faster, with the original equal-rate profile retained for comparison.
UP_RATE = .18
DOWN_RATE = .25
LOADED_UP_RATE = .20
LOADED_DOWN_RATE = .27
FAST_LOADED_UP_RATE = .25
FAST_LOADED_DOWN_RATE = .30
SHELF_LEVELS = (.50, 1.20, 1.90, 2.60)
RACK_CENTER_X = 3.0
RACK_HALF_DEPTH = .475
RACK_HALF_WIDTH = 1.20
APPROACH_X = .78
PARKED_TRAVEL_HEIGHT = .24
LOADED_APPROACH_SPEED = .20
SHELF_INSERT_SPEED = .13
EMPTY_WITHDRAW_SPEED = .13
EMPTY_REPOSITION_SPEED = .26
MAX_RAISED_PRECISION_SPEED = .13


def placement_plan(level, pallet_offset=1.18):
    if level not in range(1, 5):
        raise ValueError('Choose shelf level 1–4.')
    shelf = SHELF_LEVELS[level-1]
    # Position the pallet slightly toward the aisle while leaving adequate
    # support on all sides and keeping the fixed mast clear of the rack.
    pallet_x = RACK_CENTER_X-.025
    return dict(level=level, shelf_height=shelf, approach_x=APPROACH_X,
                insert_x=pallet_x-pallet_offset, pallet_x=pallet_x,
                travel_height=PARKED_TRAVEL_HEIGHT,
                raise_height=shelf+.18, release_height=shelf+FORK_TOP_AT_REST)


def pallet_on_shelf(pallet, shelf):
    x, y, z, tilt, yaw = pallet
    ext_x = .4*abs(math.cos(yaw))+.3*abs(math.sin(yaw))
    ext_y = .4*abs(math.sin(yaw))+.3*abs(math.cos(yaw))
    return (abs(x-RACK_CENTER_X)+ext_x <= RACK_HALF_DEPTH-.01
            and abs(y)+ext_y <= RACK_HALF_WIDTH-.01
            and abs(y) <= .08 and abs(z-shelf) <= .025
            and tilt < 3. and abs(yaw) < .06)


def retrieval_plan(level, pallet_offset=1.18):
    plan = placement_plan(level, pallet_offset)
    plan.update(pallet_x=RETRIEVAL_PALLET_X,
                insert_x=RETRIEVAL_PALLET_X-pallet_offset,
                pickup_height=plan['release_height'],
                dispatch_x=RETRIEVAL_DISPATCH_X,
                dispatch_base_x=RETRIEVAL_DISPATCH_X-pallet_offset,
                home_x=RETRIEVAL_HOME_X)
    return plan


def pallet_on_dispatch(pallet, dispatch_x=RETRIEVAL_DISPATCH_X):
    x, y, z, tilt, yaw = pallet
    return (all(math.isfinite(v) for v in pallet)
            and abs(x-dispatch_x) <= .10 and abs(y) <= .08
            and abs(z) <= .025 and tilt < 3. and abs(yaw) < .06)


def lift_rates(loaded=False, same_rate=False, fast_lift=False):
    if fast_lift:
        if not loaded or same_rate:
            raise ValueError('Fast lift requires loaded mode without same-rate.')
        return FAST_LOADED_UP_RATE, FAST_LOADED_DOWN_RATE
    return ((LOADED_UP_RATE, LOADED_DOWN_RATE)
            if loaded and not same_rate else (UP_RATE, DOWN_RATE))


def split_lift_target(travel):
    """Return mast and carriage travel; carriage extends first, mast second."""
    if not math.isfinite(travel) or not 0. <= travel <= MAX_TRAVEL + 1e-9:
        raise ValueError('Lift target exceeds V2 test travel.')
    carriage = min(CARRIAGE_LIMIT, travel)
    mast = min(MAST_LIMIT, max(0., travel - carriage))
    return mast, carriage


def step_toward(current, target, dt, rates=(UP_RATE, DOWN_RATE)):
    rate = rates[0] if target >= current else rates[1]
    limit = rate * min(.15, max(0., dt))
    return current + max(-limit, min(limit, target - current))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--loaded', action='store_true',
                        help='Stage 2: lift the existing physical pallet and box with the tuned loaded rates.')
    operation = parser.add_mutually_exclusive_group()
    operation.add_argument('--place-level', type=int, choices=range(1, 5),
                        help='Stage 3: isolated physical shelf placement at the selected level; implies loaded Fast Lift.')
    operation.add_argument('--retrieve-level', type=int, choices=range(1, 5),
                           help='Stage 6A: retrieve a physical pallet from the selected shelf and deliver it to dispatch.')
    parser.add_argument('--plan-only', action='store_true', help='Print the isolated shelf operation geometry without ROS or Gazebo.')
    parser.add_argument('--physics-step-ms', type=int, choices=(1, 2), default=1,
                        help='Use 2 ms physics timestep for an isolated experimental performance comparison.')
    profile_options = parser.add_mutually_exclusive_group()
    profile_options.add_argument('--same-rate', action='store_true',
                        help='With --loaded, compare against the original unladen rates.')
    profile_options.add_argument('--fast-lift', action='store_true',
                                 help='With --loaded, test 0.25 m/s up and 0.30 m/s down.')
    args = parser.parse_args()
    moving = bool(args.place_level or args.retrieve_level)
    if moving:
        args.loaded = True
        if not args.same_rate:
            args.fast_lift = True
    if args.same_rate and not args.loaded:
        parser.error('--same-rate requires --loaded.')
    if args.fast_lift and not args.loaded:
        parser.error('--fast-lift requires --loaded.')
    if args.plan_only:
        if not moving:
            parser.error('--plan-only requires --place-level or --retrieve-level.')
        plan = retrieval_plan(args.retrieve_level) if args.retrieve_level else placement_plan(args.place_level)
        if args.physics_step_ms != 1:
            plan['physics_step_ms'] = args.physics_step_ms
        print(json.dumps(plan, indent=2))
        return 0
    if os.name != 'posix':
        raise SystemExit('Run in Ubuntu / WSL with ROS 2 Jazzy sourced.')
    try:
        import rclpy
        from geometry_msgs.msg import Twist
        from sensor_msgs.msg import JointState
        from rosgraph_msgs.msg import Clock
        from std_msgs.msg import Float64
        from tf2_msgs.msg import TFMessage
        from rclpy.qos import qos_profile_sensor_data
        from warehouse_support import configure_dds, stop_process
    except ImportError as exc:
        raise SystemExit('Source /opt/ros/jazzy/setup.bash before starting.') from exc
    temp = Path(tempfile.mkdtemp(prefix='forklift_v2_lift_'))
    world = build(loaded=args.loaded, retrieve_level=args.retrieve_level,
                  destination=temp/'performance_test.sdf' if args.physics_step_ms != 1 else None,
                  physics_step_ms=args.physics_step_ms)
    world_name = RETRIEVAL_WORLD_NAME if args.retrieve_level else LOADED_WORLD_NAME if args.loaded else WORLD_NAME
    stage = '6A' if args.retrieve_level else 3 if args.place_level else 2 if args.loaded else 1
    target_heights = LOADED_TARGET_HEIGHTS if args.loaded else TARGET_HEIGHTS
    rates = lift_rates(args.loaded, args.same_rate, args.fast_lift)
    logs = ROOT / ('forklift_v2_2ms_logs' if args.physics_step_ms != 1 else 'forklift_v2_logs')
    logs.mkdir(exist_ok=True)
    os.environ['GZ_PARTITION'] = 'warehouse_v2_lift_' + str(os.getpid())
    os.environ['ROS_DOMAIN_ID'] = str(120 + os.getpid() % 90)
    os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
    os.environ.pop('ROS_LOCALHOST_ONLY', None)
    configure_dds(temp)

    class Feedback:
        def __init__(self, node, processes):
            self.node, self.processes = node, processes
            self.joints = None
            self.pose = None
            self.load_poses = {}
            self.load_origin = None
            self.load_offset = None
            self.load_phase = 'shelved' if args.retrieve_level else 'carried'
            self.placement = retrieval_plan(args.retrieve_level) if args.retrieve_level else None
            self.placement_steps = []
            self.linear_command = 0.
            self.drive_bounds = None
            self.raised_precision = False
            self.stationary_origin = None
            self.peak_lateral_error = 0.
            self.sim_time = None
            self.stamps = {}
            self.results = []
            self.commands = (0., 0.)
            self.base_origin = None
            self.peak_tilt = 0.
            self.peak_drift = 0.
            self.last_publish = -math.inf
            self.drive = node.create_publisher(Twist, PREFIX + '/cmd_vel', 1)
            self.mast = node.create_publisher(Float64, PREFIX + '/mast_cmd', 1)
            self.carriage = node.create_publisher(Float64, PREFIX + '/carriage_cmd', 1)
            node.create_subscription(JointState, PREFIX + '/joint_states', self.on_joint, qos_profile_sensor_data)
            node.create_subscription(TFMessage, PREFIX + '/pose', self.on_pose, qos_profile_sensor_data)
            node.create_subscription(Clock, '/clock', self.on_clock, qos_profile_sensor_data)
            if args.loaded:
                node.create_subscription(TFMessage, PREFIX+'/pallet_pose',
                                         partial(self.on_load_pose, PALLET_NAME), qos_profile_sensor_data)
                node.create_subscription(TFMessage, PREFIX+'/box_pose',
                                         partial(self.on_load_pose, BOX_NAME), qos_profile_sensor_data)

        def on_joint(self, msg):
            positions = {name.split('::')[-1]: value for name, value in zip(msg.name, msg.position)}
            if MAST_JOINT in positions and CARRIAGE_JOINT in positions:
                self.joints = (positions[MAST_JOINT], positions[CARRIAGE_JOINT])
                self.stamps['joints'] = time.monotonic()

        def read_pose(self, model, msg):
            for transform in msg.transforms:
                if transform.child_frame_id.split('::')[-1] == model:
                    xyz = transform.transform.translation
                    q = transform.transform.rotation
                    norm = math.sqrt(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w)
                    if norm > 0:
                        tilt = math.degrees(math.acos(max(-1., min(1., 1.-2.*((q.x/norm)**2+(q.y/norm)**2)))))
                        yaw = math.atan2(2*(q.w*q.z+q.x*q.y),
                                         norm*norm-2*(q.y*q.y+q.z*q.z))
                        return xyz.x, xyz.y, xyz.z, tilt, yaw
            return None

        def on_pose(self, msg):
            pose = self.read_pose(MODEL_NAME, msg)
            if pose is not None:
                self.pose = pose
                self.stamps['pose'] = time.monotonic()

        def on_load_pose(self, name, msg):
            pose = self.read_pose(name, msg)
            if pose is not None:
                self.load_poses[name] = pose
                self.stamps[name] = time.monotonic()

        def on_clock(self, msg):
            self.sim_time = msg.clock.sec + msg.clock.nanosec/1e9
            self.stamps['clock'] = time.monotonic()

        def fresh(self):
            now = time.monotonic()
            needed = ('joints', 'pose', 'clock')
            if args.loaded:
                needed += (PALLET_NAME, BOX_NAME)
            return all(now - self.stamps.get(name, -math.inf) < 3.5 for name in needed)

        def check_load(self, measured, *, settled=False):
            if not args.loaded:
                return
            pallet, box = self.load_poses[PALLET_NAME], self.load_poses[BOX_NAME]
            if not all(math.isfinite(v) for v in (*pallet, *box)):
                raise RuntimeError('Non-finite load feedback.')
            # Verify physical support/alignment; there is no attachment or
            # teleportation. A dropped or excessively shifted load fails.
            if (math.hypot(box[0]-pallet[0], box[1]-pallet[1]) > .10
                    or abs((box[2]-pallet[2])-.34) > .055
                    or max(pallet[3], box[3]) > 10.):
                raise RuntimeError('Box moved outside the physical pallet support envelope.')
            if args.retrieve_level:
                p = self.placement
                if self.load_phase == 'shelved':
                    if (not pallet_on_shelf(pallet, p['shelf_height'])
                            or abs(pallet[0]-self.load_origin[0]) > .035
                            or abs(pallet[1]-self.load_origin[1]) > .035):
                        raise RuntimeError('Pallet disturbed or no longer supported before shelf pickup.')
                    return
                if self.load_phase == 'retrieving':
                    expected = max(p['shelf_height'], measured-PALLET_UNDERSIDE_M)
                    if (abs(pallet[0]-self.load_origin[0]) > .055 or abs(pallet[1]) > .055
                            or abs(pallet[2]-expected) > (.035 if settled else .08)):
                        raise RuntimeError('Pallet did not rise cleanly from the shelf.')
                    return
                if self.load_phase == 'dispatching':
                    expected = max(0., measured-PALLET_UNDERSIDE_M)
                    if (abs(pallet[0]-p['dispatch_x']) > .10 or abs(pallet[1]) > .08
                            or abs(pallet[2]-expected) > (.035 if settled else .08)):
                        raise RuntimeError('Pallet did not lower cleanly into dispatch zone.')
                    return
                if self.load_phase == 'dispatched':
                    if not pallet_on_dispatch(pallet, p['dispatch_x']):
                        raise RuntimeError('Delivered pallet moved outside the dispatch zone.')
                    return
            if moving:
                if self.load_phase == 'placed':
                    if not pallet_on_shelf(pallet, self.placement['shelf_height']):
                        raise RuntimeError('Deposited pallet is no longer securely on the target shelf.')
                    return
                if self.load_phase == 'depositing':
                    if abs(pallet[0]-self.placement['pallet_x']) > .055 or abs(pallet[1]) > .08:
                        raise RuntimeError('Pallet moved out of position during release.')
                    expected = max(self.placement['shelf_height'], measured-PALLET_UNDERSIDE_M)
                    if abs(pallet[2]-expected) > (.035 if settled else .08):
                        raise RuntimeError('Pallet did not settle on the shelf during release.')
                    return
                if (abs(pallet[0]-self.pose[0]-self.load_offset[0]) > .075
                        or abs(pallet[1]-self.pose[1]-self.load_offset[1]) > .055
                        or abs(pallet[4]-self.pose[4]) > .06):
                    raise RuntimeError('Pallet shifted relative to the forklift during transport.')
            elif math.hypot(pallet[0]-self.load_origin[0], pallet[1]-self.load_origin[1]) > .10:
                raise RuntimeError('Pallet moved outside the stationary test support envelope.')
            # Below the pickup contact height the pallet remains on the
            # floor. Above it the underside should follow the measured forks.
            if measured > .22:
                tolerance = .045 if settled else .09
                if abs(pallet[2]+PALLET_UNDERSIDE_M-measured) > tolerance:
                    raise RuntimeError('Pallet did not follow the rising/lowering forks.')
            elif settled and measured < .12 and abs(pallet[2]) > .035:
                raise RuntimeError('Pallet did not return to the floor.')

        def publish(self):
            motion = Twist()
            if moving and self.drive_bounds is not None:
                motion.linear.x = self.linear_command
            self.drive.publish(motion)
            self.mast.publish(Float64(data=self.commands[0]))
            self.carriage.publish(Float64(data=self.commands[1]))
            self.last_publish = time.monotonic()

        def tick(self, checked=True):
            for process in self.processes:
                if process.poll() is not None:
                    raise RuntimeError('Gazebo or the ROS bridge closed; see log.')
            if not rclpy.ok():
                raise KeyboardInterrupt
            if time.monotonic()-self.last_publish >= .05:
                self.publish()
            rclpy.spin_once(self.node, timeout_sec=.05)
            if checked:
                if not self.fresh():
                    raise RuntimeError('Joint, base pose, or simulation-clock feedback stopped.')
                if not all(math.isfinite(v) for v in (*self.joints, *self.pose, self.sim_time)):
                    raise RuntimeError('Non-finite simulation feedback.')
                x, y, _, tilt, yaw = self.pose
                anchor = self.stationary_origin if moving else self.base_origin
                drift = math.hypot(x-anchor[0], y-anchor[1])
                self.peak_tilt = max(self.peak_tilt, tilt)
                if self.drive_bounds is None:
                    self.peak_drift = max(self.peak_drift, drift)
                if tilt > 5. or (self.drive_bounds is None and drift > .10):
                    raise RuntimeError(f'Prototype moved/tilted unexpectedly: {drift:.3f} m, {tilt:.2f} deg.')
                if moving:
                    lateral = abs(y-self.base_origin[1])
                    self.peak_lateral_error = max(self.peak_lateral_error, lateral)
                    if lateral > .035 or abs(yaw) > .035:
                        raise RuntimeError('Straight-line shelf operation alignment lost.')
                    if self.drive_bounds is not None and not self.drive_bounds[0] <= x <= self.drive_bounds[1]:
                        raise RuntimeError('Forklift exceeded the permitted straight-line test travel.')
                    if self.linear_command and FORK_TOP_AT_REST+sum(self.joints) > .30:
                        if not self.raised_precision or abs(self.linear_command) > MAX_RAISED_PRECISION_SPEED:
                            raise RuntimeError('Raised-mast movement outside the precision insertion limits.')
                if not (-.035 <= self.joints[0] <= MAST_LIMIT+.035 and
                        -.035 <= self.joints[1] <= CARRIAGE_LIMIT+.035):
                    raise RuntimeError('Measured mast joint outside test travel.')
                self.check_load(FORK_TOP_AT_REST + sum(self.joints))

        def ready(self):
            deadline = time.monotonic()+45.
            while not self.fresh() and time.monotonic() < deadline:
                self.tick(checked=False)
            if not self.fresh():
                raise RuntimeError('Timed out waiting for both lift joints, base pose and simulation clock.')
            self.base_origin = self.pose[:2]
            self.stationary_origin = self.pose[:2]
            if args.loaded:
                self.load_origin = self.load_poses[PALLET_NAME][:2]
                self.load_offset = (self.load_origin[0]-self.pose[0], self.load_origin[1]-self.pose[1])
            print('V2 READY | Both prismatic joints and base feedback active.', flush=True)

        def test_height(self, height, active_rates=None):
            active_rates = active_rates or rates
            travel = height - FORK_TOP_AT_REST
            desired = split_lift_target(travel)
            start = max(0., min(MAX_TRAVEL, sum(self.commands)))
            command = start
            last_sim = self.sim_time
            start_sim = self.sim_time
            start_wall = time.monotonic()
            start_measured = FORK_TOP_AT_REST + sum(self.joints)
            deadline = start_wall + max(45., abs(travel-start)/min(active_rates)*12.+30.)
            stable_since = None
            motion_end = None
            last_report = 0.
            print(f'V2 TEST | Target fork-top height: {height:.3f} m', flush=True)
            while time.monotonic() < deadline:
                self.tick()
                dt = self.sim_time - last_sim
                if dt < 0:
                    raise RuntimeError('Simulation clock reset during lift test.')
                command = step_toward(command, travel, dt, active_rates)
                self.commands = split_lift_target(max(0., min(MAX_TRAVEL, command)))
                last_sim = self.sim_time
                measured = FORK_TOP_AT_REST + sum(self.joints)
                reached = abs(command-travel) < .001 and all(
                    abs(actual-target) < .025 for actual, target in zip(self.joints, desired))
                if reached:
                    if stable_since is None:
                        stable_since = self.sim_time
                        motion_end = (self.sim_time, time.monotonic(), measured)
                    # Hold Level 4 long enough to inspect the raised mast.
                    if self.sim_time-stable_since >= (3. if height >= 2.70 else .5):
                        self.check_load(measured, settled=True)
                        result = {'target_fork_top_m': height, 'measured_fork_top_m': measured,
                                  'mast_travel_m': self.joints[0], 'carriage_travel_m': self.joints[1]}
                        sim_elapsed = motion_end[0] - start_sim
                        wall_elapsed = motion_end[1] - start_wall
                        distance = abs(motion_end[2]-start_measured)
                        result.update(motion_sim_s=round(sim_elapsed, 3),
                                      motion_wall_s=round(wall_elapsed, 3),
                                      commanded_rate_mps=active_rates[0] if travel >= start else active_rates[1],
                                      measured_average_mps=round(distance/max(sim_elapsed, 1e-6), 4),
                                      observed_real_time_factor=round(sim_elapsed/max(wall_elapsed, 1e-6), 4))
                        if args.loaded:
                            result['pallet_bottom_m'] = self.load_poses[PALLET_NAME][2]
                            result['box_center_m'] = self.load_poses[BOX_NAME][2]
                        self.results.append(result)
                        print(f'V2 PASS | Fork top {measured:.3f} m; mast {self.joints[0]:.3f}, '
                              f'carriage {self.joints[1]:.3f} m | average {result["measured_average_mps"]:.3f} m/s, '
                              f'RTF {result["observed_real_time_factor"]:.3f}x', flush=True)
                        return
                else:
                    stable_since = None
                    motion_end = None
                now = time.monotonic()
                if now-last_report >= 3.:
                    print(f'  Measured {measured:.3f} m / {height:.3f} m; '
                          f'base tilt {self.pose[3]:.2f} deg', flush=True)
                    last_report = now
            raise RuntimeError(f'Lift did not settle at {height:.3f} m before timeout.')

        def drive_to(self, target_x, speed, label, raised_precision=False):
            start_x = self.pose[0]
            self.drive_bounds = (min(start_x, target_x)-.06, max(start_x, target_x)+.06)
            self.raised_precision = raised_precision
            deadline = time.monotonic()+max(45., abs(target_x-start_x)/speed*16.+20.)
            stable_since = None
            stopped_x = None
            print(f'V2 MOVE | {label}: x={target_x:.3f} m, max {speed:.2f} m/s', flush=True)
            try:
                while time.monotonic() < deadline:
                    error = target_x-self.pose[0]
                    if abs(error) <= .012:
                        self.linear_command = 0.
                        if stable_since is None or abs(self.pose[0]-stopped_x) > .004:
                            stable_since, stopped_x = self.sim_time, self.pose[0]
                        if self.sim_time-stable_since >= .4:
                            self.placement_steps.append(dict(step=label, target_x=target_x,
                                                             measured_x=self.pose[0],
                                                             commanded_speed_limit_mps=speed))
                            print(f'V2 MOVE PASS | {label}: x={self.pose[0]:.3f} m', flush=True)
                            return
                    else:
                        stable_since = None
                        self.linear_command = math.copysign(min(speed, max(.018, abs(error)*.65)), error)
                    self.tick()
                raise RuntimeError(f'Timed out during {label}.')
            finally:
                self.linear_command = 0.
                self.drive_bounds = None
                self.raised_precision = False
                self.stationary_origin = self.pose[:2]
                self.publish()

        def place_on_shelf(self, level):
            self.placement = placement_plan(level, self.load_offset[0])
            p = self.placement
            print(f'V2 STAGE 3 | Physical placement on Level {level}, {p["shelf_height"]:.2f} m.', flush=True)
            # Prealigned floor pickup; no attachments or pose changes.
            self.test_height(p['travel_height'])
            self.drive_to(p['approach_x'], LOADED_APPROACH_SPEED, 'low-travel approach')
            self.test_height(p['raise_height'])
            self.drive_to(p['insert_x'], SHELF_INSERT_SPEED, 'precision shelf insertion', raised_precision=True)
            self.load_phase = 'depositing'
            self.test_height(p['release_height'])
            if not pallet_on_shelf(self.load_poses[PALLET_NAME], p['shelf_height']):
                raise RuntimeError('Pallet was not verified on the target shelf before withdrawal.')
            self.load_phase = 'placed'
            print('V2 PLACEMENT | Pallet supported by the shelf; withdrawing forks.', flush=True)
            self.drive_to(p['approach_x'], EMPTY_WITHDRAW_SPEED, 'precision fork withdrawal', raised_precision=True)
            self.test_height(FORK_TOP_AT_REST, active_rates=lift_rates())
            self.drive_to(self.base_origin[0], EMPTY_REPOSITION_SPEED, 'return to start')
            self.check_load(FORK_TOP_AT_REST, settled=True)
            self.placement_steps.append(dict(step='verified_final_storage',
                                             pallet_pose=self.load_poses[PALLET_NAME],
                                             box_pose=self.load_poses[BOX_NAME]))

        def retrieve_from_shelf(self, level):
            # Reverse the verified shelf insertion geometry. Start with the
            # pallet resting on the deck; never attach or teleport the load.
            p = self.placement
            print(f'V2 STAGE 6A | Retrieve Level {level} ({p["shelf_height"]:.2f} m) to dispatch.', flush=True)
            self.check_load(FORK_TOP_AT_REST+sum(self.joints), settled=True)
            self.drive_to(p['approach_x'], EMPTY_REPOSITION_SPEED, 'empty approach to shelf')
            self.test_height(p['pickup_height'], active_rates=lift_rates())
            self.drive_to(p['insert_x'], SHELF_INSERT_SPEED, 'insert empty forks under pallet', raised_precision=True)
            self.load_offset = (self.load_poses[PALLET_NAME][0]-self.pose[0],
                                self.load_poses[PALLET_NAME][1]-self.pose[1])
            self.load_phase = 'retrieving'
            self.test_height(p['raise_height'])
            pallet = self.load_poses[PALLET_NAME]
            if pallet[2]-p['shelf_height'] < .04:
                raise RuntimeError('Pallet has not physically cleared the shelf; withdrawal refused.')
            self.load_phase = 'carried'
            self.drive_to(p['approach_x'], EMPTY_WITHDRAW_SPEED, 'withdraw lifted pallet', raised_precision=True)
            if self.load_poses[PALLET_NAME][0]+.4 >= RACK_CENTER_X-RACK_HALF_DEPTH-.035:
                raise RuntimeError('Pallet and forks have not fully cleared the shelf.')
            self.test_height(p['travel_height'])
            p['dispatch_base_x'] = p['dispatch_x']-self.load_offset[0]
            self.drive_to(p['dispatch_base_x'], LOADED_APPROACH_SPEED, 'low-height travel to dispatch')
            self.load_phase = 'dispatching'
            self.test_height(FORK_TOP_AT_REST)
            if not pallet_on_dispatch(self.load_poses[PALLET_NAME], p['dispatch_x']):
                raise RuntimeError('Pallet was not verified on the dispatch floor.')
            self.load_phase = 'dispatched'
            self.drive_to(p['dispatch_base_x']-1.25, EMPTY_WITHDRAW_SPEED, 'withdraw empty forks at dispatch')
            self.drive_to(p['home_x'], EMPTY_REPOSITION_SPEED, 'return to home zone')
            self.check_load(FORK_TOP_AT_REST+sum(self.joints), settled=True)
            self.placement_steps.append(dict(step='verified_dispatch_and_home',
                                             pallet_pose=self.load_poses[PALLET_NAME],
                                             box_pose=self.load_poses[BOX_NAME],
                                             home_pose=self.pose))

    bridges = [
        PREFIX + '/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
        PREFIX + '/mast_cmd@std_msgs/msg/Float64]gz.msgs.Double',
        PREFIX + '/carriage_cmd@std_msgs/msg/Float64]gz.msgs.Double',
        PREFIX + '/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model',
        PREFIX + '/pose@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V',
    ]
    if args.loaded:
        bridges.extend([PREFIX+'/pallet_pose@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V',
                        PREFIX+'/box_pose@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V'])
    bridges.extend([f'/world/{world_name}/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
                    '--ros-args', '-r', f'/world/{world_name}/clock:=/clock'])
    gazebo = bridge = node = feedback = None
    initialized = False
    outcome, reason = 'FAILED', 'Startup failed'
    result_path = logs/(f'retrieval_level_{args.retrieve_level}_result.json' if args.retrieve_level
                        else f'placement_level_{args.place_level}_result.json' if args.place_level
                        else 'loaded_lift_test_fast_result.json' if args.fast_lift
                        else 'loaded_lift_test_tuned_result.json' if args.loaded and not args.same_rate
                        else 'loaded_lift_test_result.json' if args.loaded else 'lift_test_result.json')

    def save_result():
        report = {'result': outcome, 'reason': reason, 'loaded': args.loaded,
                  'physics_step_ms': args.physics_step_ms,
                  'commanded_lift_up_mps': rates[0], 'commanded_lift_down_mps': rates[1],
                  'lift_profile': 'loaded-fast' if args.fast_lift else 'same-rate' if args.same_rate
                                  else 'loaded-tuned' if args.loaded else 'unloaded-original',
                  'levels': feedback.results if feedback else [],
                  'peak_base_tilt_deg': feedback.peak_tilt if feedback else None,
                  'peak_base_drift_m': feedback.peak_drift if feedback else None}
        if args.place_level:
            report.update(placement_level=args.place_level, placement_plan=feedback.placement if feedback else None,
                          placement_steps=feedback.placement_steps if feedback else [],
                          peak_lateral_error_m=feedback.peak_lateral_error if feedback else None)
        if args.retrieve_level:
            report.update(retrieval_level=args.retrieve_level, retrieval_plan=feedback.placement if feedback else None,
                          retrieval_steps=feedback.placement_steps if feedback else [],
                          peak_lateral_error_m=feedback.peak_lateral_error if feedback else None)
        result_path.write_text(json.dumps(report, indent=2), encoding='utf-8')

    log_name = (f'gazebo_v2_retrieval_level_{args.retrieve_level}.log' if args.retrieve_level
                else f'gazebo_v2_placement_level_{args.place_level}.log' if args.place_level
                else 'gazebo_v2_loaded_fast_test.log' if args.fast_lift
                else 'gazebo_v2_loaded_tuned_test.log' if args.loaded and not args.same_rate
                else 'gazebo_v2_loaded_test.log' if args.loaded else 'gazebo_v2_lift_test.log')
    with (logs/log_name).open('w', encoding='utf-8') as log:
        try:
            if args.retrieve_level:
                print(f'FORKLIFT V2 | Stage 6A: isolated shelf retrieval, Level {args.retrieve_level}.', flush=True)
            elif args.place_level:
                print(f'FORKLIFT V2 | Stage 3: isolated floor-to-shelf placement, Level {args.place_level}.', flush=True)
            else:
                print(f'FORKLIFT V2 | Stage {stage}: {"loaded" if args.loaded else "unladen"} stationary lift test. No warehouse or Nav2 mission.', flush=True)
            print(f'LIFT PROFILE | {rates[0]:.2f} m/s up, {rates[1]:.2f} m/s down (simulation time).', flush=True)
            print(f'PHYSICS | {args.physics_step_ms} ms timestep.', flush=True)
            gazebo = subprocess.Popen(['gz', 'sim', '-r', '-v', '3', str(world)],
                                      stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
            bridge = subprocess.Popen(['ros2', 'run', 'ros_gz_bridge', 'parameter_bridge', *bridges],
                                      stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
            rclpy.init(args=[])
            initialized = True
            node = rclpy.create_node('forklift_v2_lift_test')
            feedback = Feedback(node, [gazebo, bridge])
            feedback.ready()
            if args.retrieve_level:
                feedback.retrieve_from_shelf(args.retrieve_level)
                outcome, reason = 'PASS', f'Level {args.retrieve_level} retrieval, physical dispatch delivery and return verified.'
            elif args.place_level:
                feedback.place_on_shelf(args.place_level)
                outcome, reason = 'PASS', f'Level {args.place_level} placement, withdrawal and return verified.'
            else:
                for height in target_heights:
                    feedback.test_height(height)
                outcome, reason = 'PASS', 'All four approach heights reached and lift returned to rest.'
            save_result()
            print(f'V2 STAGE {stage} PASS | {reason} Ctrl+C closes Gazebo.', flush=True)
            while gazebo.poll() is None:
                try:
                    feedback.tick()
                except RuntimeError:
                    if gazebo.poll() is not None:
                        break
                    raise
        except KeyboardInterrupt:
            if outcome != 'PASS':
                outcome, reason = 'INTERRUPTED', 'Stopped before completing the test.'
        except Exception as exc:
            outcome, reason = 'FAILED', str(exc)
            print('V2 TEST STOPPED | ' + reason, flush=True)
        finally:
            if feedback is not None and feedback.joints is not None:
                feedback.commands = (max(0., min(MAST_LIMIT, feedback.joints[0])),
                                     max(0., min(CARRIAGE_LIMIT, feedback.joints[1])))
                try:
                    feedback.publish()
                except Exception:
                    pass
            save_result()
            print('Result: ' + str(result_path), flush=True)
            if node:
                node.destroy_node()
            if initialized and rclpy.ok():
                rclpy.shutdown()
            stop_process(bridge)
            stop_process(gazebo)
    return 0 if outcome == 'PASS' else 130 if outcome == 'INTERRUPTED' else 1


if __name__ == '__main__':
    sys.exit(main())
