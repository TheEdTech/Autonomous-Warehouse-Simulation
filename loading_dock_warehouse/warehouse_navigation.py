"""Nav2 aisle driving through the warehouse's existing command publisher."""
from functools import partial
import math
import select
import sys
import time

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Point32, Polygon, PolygonStamped, Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

from warehouse_map import WarehouseMapPublisher
from warehouse_sensors import LIDAR_FRAME, LIDAR_TOPIC
from warehouse_docking import choose_pickup_handoff, grid_clear


CMD_TOPIC = '/warehouse/nav2_cmd_vel'
ODOM_TOPIC = '/forklift/odom'
LOADED_NAV_SPEED = .40
FAST_NAV_SPEED = .88
FAST_LOADED_NAV_SPEED = .60
BOOST_NAV_SPEED = 1.10
BOOST_LOADED_NAV_SPEED = .72
FAST_ANGULAR_SPEED = .46
STAGING_DISTANCE = .55
EMPTY_FOOTPRINT = (-.65, 1.60, .55)
LOADED_FOOTPRINT = (-.68, 1.88, .64)
FOOTPRINT_PADDING = .04


def pickup_handoff_pose(approach):
    """Stop facing down the aisle, clear of the neighboring pallet's turn radius."""
    x, y = approach
    return x + .20, y + .65, -math.pi/2


def shelf_handoff_pose(approach, row, shelf_center_y=None):
    """Use the rack opening for the loaded turn before approaching its south slot."""
    x, y = approach
    if row == 'back':
        if shelf_center_y is not None and not math.isclose(shelf_center_y, 0., abs_tol=.001):
            # The rear aisle is narrow beside the inner racks. Hand off close
            # to the slot so precise control does not cross several rack bays.
            return x - .30, y, 0.
        if y < 0.:
            y = .65
    return x - STAGING_DISTANCE, y, 0.


def write_mission_costmap_overrides(directory, *, fast=False, boost=False):
    """Give the global planner an earlier incentive to steer around obstacles."""
    path = directory / 'mission_costmaps.yaml'
    parameters = '''global_costmap:
  global_costmap:
    ros__parameters:
      inflation_layer:
        inflation_radius: 1.85
        cost_scaling_factor: 1.6
controller_server:
  ros__parameters:
    FollowPath:
      use_cost_regulated_linear_velocity_scaling: true
      cost_scaling_dist: 0.85
      cost_scaling_gain: 1.0
      inflation_cost_scaling_factor: 3.0
'''
    if fast:
        cruise = BOOST_NAV_SPEED if boost else FAST_NAV_SPEED
        parameters += f'''      desired_linear_vel: {cruise:.2f}
      use_velocity_scaled_lookahead_dist: true
      lookahead_time: 1.5
      min_lookahead_dist: 0.85
      max_lookahead_dist: 1.20
      approach_velocity_scaling_dist: 1.05
      regulated_linear_scaling_min_radius: 1.60
      rotate_to_heading_min_angle: 1.58
'''
    path.write_text(parameters, encoding='utf-8')
    return path


class WarehouseNavigation:
    def __init__(self, node, world, processes, *, mission=False, fast=False, boost=False):
        self.node = node
        self.processes = processes
        self.fast = fast
        self.loaded_speed = (BOOST_LOADED_NAV_SPEED if boost else
                             FAST_LOADED_NAV_SPEED if fast else LOADED_NAV_SPEED)
        self.map = WarehouseMapPublisher(node, navigation_world=world)
        self.action = ActionClient(node, NavigateToPose, '/navigate_to_pose')
        self.command = (0., 0.)
        self.last_command = self.last_scan = self.last_odom = -math.inf
        self.costmaps = set()
        self.costmap_grids = {}
        self.costmap_stamps = {}
        self.enabled = False
        self.path_count = 0
        self.peak_detour = 0.
        self.legs = []
        self.footprint_publishers = {}
        self.footprints = {}
        self.loaded_footprint = False
        node.create_subscription(Twist, CMD_TOPIC, self.velocity_received, 1)
        node.create_subscription(LaserScan, LIDAR_TOPIC, self.scan_received, qos_profile_sensor_data)
        node.create_subscription(Odometry, ODOM_TOPIC, self.odom_received, qos_profile_sensor_data)
        node.create_subscription(Path, '/plan', self.path_received, 5)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        for name in ('global', 'local'):
            node.create_subscription(OccupancyGrid, f'/{name}_costmap/costmap',
                                     partial(self.costmap_received, name), qos)
            if mission:
                self.footprint_publishers[name] = node.create_publisher(Polygon, f'/{name}_costmap/footprint', 1)
                node.create_subscription(PolygonStamped, f'/{name}_costmap/published_footprint',
                                         partial(self.footprint_received, name), qos_profile_sensor_data)

    def footprint_received(self, name, message):
        points = message.polygon.points
        if len(points) == 4:
            self.footprints[name] = sorted(
                math.hypot(a.x-b.x, a.y-b.y)
                for a, b in ((points[0], points[1]), (points[1], points[2]))
            )

    def update_footprint(self):
        loaded = self.node.require_load
        if not self.footprint_publishers or self.loaded_footprint == loaded:
            return
        rear, front, side = LOADED_FOOTPRINT if loaded else EMPTY_FOOTPRINT
        shape = Polygon(points=[Point32(x=x, y=y) for x, y in
                                ((rear, -side), (front, -side), (front, side), (rear, side))])
        expected = (2*(side + FOOTPRINT_PADDING), front-rear + 2*FOOTPRINT_PADDING)
        self.footprints.clear()
        deadline = time.monotonic() + 10.
        next_publish = 0.
        while time.monotonic() < deadline:
            if all(name in self.footprints and all(abs(a-b) < .025 for a, b in
                   zip(self.footprints[name], expected)) for name in self.footprint_publishers):
                self.loaded_footprint = loaded
                print(f'NAV2 FOOTPRINT | {"Loaded" if loaded else "Unloaded"} footprint active on both costmaps.',
                      flush=True)
                return
            now = time.monotonic()
            if now >= next_publish:
                for publisher in self.footprint_publishers.values():
                    publisher.publish(shape)
                next_publish = now + .5
            self.tick()
        raise RuntimeError('Nav2 costmaps did not confirm the changed forklift footprint. The forklift has stopped.')

    def velocity_received(self, message):
        linear, angular = message.linear.x, message.angular.z
        if math.isfinite(linear) and math.isfinite(angular):
            self.command = linear, angular
            self.last_command = time.monotonic()

    def scan_received(self, message):
        if message.header.frame_id == LIDAR_FRAME and message.ranges and message.angle_increment > 0.:
            self.last_scan = time.monotonic()

    def odom_received(self, message):
        self.last_odom = time.monotonic()

    def costmap_received(self, name, message):
        if message.header.frame_id == 'odom' and message.info.width and message.info.height:
            self.costmaps.add(name)
            self.costmap_grids[name] = message
            self.costmap_stamps[name] = time.monotonic()

    def refresh_clearance(self):
        """Wait, stationary, for both costmap publishers to supply fresh grids."""
        self.node.motion = (0., 0.)
        stamp = time.monotonic()
        self.wait_until(
            lambda: all(self.costmap_stamps.get(name, -math.inf) > stamp
                        for name in ('global', 'local'))
            and self.feedback_ready(time.monotonic()),
            15., 'Fresh costmaps unavailable; refusing precision movement.')
        if self.node.require_load:
            self.node.check_load()

    def pickup_goal(self, approach):
        """Choose the approach destination; Nav2 owns the aisle collision checks."""
        self.refresh_clearance()
        global_grid = self.costmap_grids['global']
        def reference_clear(poses):
            return grid_clear(self.map.grid, poses, EMPTY_FOOTPRINT)
        def global_goal_clear(goal):
            return grid_clear(global_grid, [goal], EMPTY_FOOTPRINT)
        goal = choose_pickup_handoff(self.node.base(), approach, reference_clear,
                                    prefer_goal=global_goal_clear)
        if goal is None:
            raise RuntimeError('No pickup staging side fits the reference warehouse layout; '
                               'forklift remains stopped.')
        side = 'south' if goal[1] < approach[1] else 'north'
        self.node.announce(f'PICKUP HANDOFF | {side} approach ({goal[0]:.2f}, {goal[1]:.2f}) '
                           f'heading {math.degrees(goal[2]):+.0f} deg')
        if not global_goal_clear(goal):
            print('PICKUP HANDOFF | Global footprint check not clear at staging pose; '
                  'requesting Nav2 route validation only. Fresh local clearance is required '
                  'before docking.', flush=True)
        return goal

    def reference_path_clear(self, poses):
        footprint = LOADED_FOOTPRINT if self.node.require_load else EMPTY_FOOTPRINT
        return grid_clear(self.map.grid, poses, footprint)

    def path_clear(self, poses):
        """Physical sweep clearance in the layout and current live local map."""
        stamp = self.costmap_stamps.get('local', -math.inf)
        if time.monotonic() - stamp > 8. or 'local' not in self.costmap_grids:
            raise RuntimeError('Live costmap is stale; precision movement is stopped.')
        footprint = LOADED_FOOTPRINT if self.node.require_load else EMPTY_FOOTPRINT
        return (grid_clear(self.map.grid, poses, footprint)
                and grid_clear(self.costmap_grids['local'], poses, footprint))

    def guard_path(self, samples, previous_stamp=None):
        """Recheck a manual motion whenever a fresh live costmap arrives."""
        stamp = self.costmap_stamps.get('local', -math.inf)
        try:
            if time.monotonic() - stamp > 8.:
                raise RuntimeError('Live costmap became stale during precision movement.')
            if stamp != previous_stamp and not self.path_clear(samples):
                raise RuntimeError('Precision movement blocked by current footprint clearance.')
        except RuntimeError:
            self.node.motion = (0., 0.)
            self.node.publish(stop=True)
            raise
        return stamp

    def path_received(self, path):
        if self.enabled and path.poses:
            self.path_count += 1
            self.node.visualizer.path_pub.publish(path)

    def feedback_ready(self, now):
        base_stamp = self.node.stamps.get('warehouse_forklift', -math.inf)
        return self.node.fresh() and now - min(self.last_scan, self.last_odom, base_stamp) < 1.5

    def tick(self):
        for process in self.processes:
            code = process.poll()
            if code is not None:
                raise RuntimeError(f'Nav2 process {process.args[3]} exited with code {code}. See gazebo_trial.log.')
        now = time.monotonic()
        if self.enabled and self.feedback_ready(now) and now - self.last_command < .8:
            linear, angular = self.command
            if self.node.require_load:
                self.node.check_load()
                # Preserve curvature so the executed turn follows Nav2's path.
                scale = min(1., self.loaded_speed / max(abs(linear), self.loaded_speed))
                linear, angular = linear*scale, angular*scale
            if self.fast and abs(angular) > FAST_ANGULAR_SPEED:
                scale = FAST_ANGULAR_SPEED / abs(angular)
                linear, angular = linear*scale, angular*scale
            self.node.motion = linear, angular
        else:
            self.node.motion = (0., 0.)
        self.node.tick(check=False)

    def wait_until(self, predicate, timeout, error):
        deadline = time.monotonic() + timeout
        while not predicate():
            if time.monotonic() >= deadline:
                raise RuntimeError(error)
            self.tick()

    def prepare(self, *, prompt=False):
        self.node.announce('Waiting for Nav2, LiDAR, odometry and both costmaps')
        self.wait_until(
            lambda: len(self.costmaps) == 2 and self.feedback_ready(time.monotonic())
            and self.action.server_is_ready(),
            90., 'Nav2 readiness timed out. See gazebo_trial.log for lifecycle, costmap and odometry details.',
        )
        print('NAV2 READY | LiDAR, odometry and both costmaps active.', flush=True)
        if prompt and sys.stdin.isatty():
            print('Press Enter to start the drive. You can place the test box before or during the drive.',
                  flush=True)
            while not select.select([sys.stdin], [], [], 0.)[0]:
                self.tick()
            sys.stdin.readline()

    def drive_to(self, goal, label):
        self.update_footprint()
        x, y, heading = map(float, goal)
        self.node.visualizer.publish_goal((x, y), heading)
        request = NavigateToPose.Goal()
        request.pose.header.frame_id = 'odom'
        request.pose.header.stamp = self.node.get_clock().now().to_msg()
        request.pose.pose.position.x, request.pose.pose.position.y = x, y
        request.pose.pose.orientation.z = math.sin(heading/2)
        request.pose.pose.orientation.w = math.cos(heading/2)
        start_x, start_y, _ = self.node.base()
        dx, dy = x-start_x, y-start_y
        length = math.hypot(dx, dy)
        detour = 0.
        initial_paths = self.path_count
        goal_handle = None
        result = None
        self.node.announce(f'Nav2 aisle drive to {label} ({x:.2f}, {y:.2f})')
        try:
            sent = self.action.send_goal_async(request)
            self.wait_until(sent.done, 15., 'Nav2 did not acknowledge the aisle goal.')
            goal_handle = sent.result()
            if not goal_handle.accepted:
                raise RuntimeError('Nav2 rejected the aisle goal. See gazebo_trial.log.')
            result = goal_handle.get_result_async()
            self.last_command = -math.inf
            self.enabled = True
            deadline = time.monotonic() + 240.
            last_report = 0.
            progress_pose = self.node.base()
            progress_time = self.node.sim_time
            while not result.done() and time.monotonic() < deadline:
                self.tick()
                bx, by, yaw = self.node.base()
                if math.hypot(bx-progress_pose[0], by-progress_pose[1]) >= .12 or abs(
                        math.remainder(yaw-progress_pose[2], math.tau)) >= .18:
                    progress_pose = (bx, by, yaw)
                    progress_time = self.node.sim_time
                elif self.node.sim_time - progress_time > 16.:
                    raise RuntimeError(f'Nav2 stalled on the aisle leg to {label}. '
                                       'The forklift is stopped. Check the costmap for blocked clearance.')
                if length > .05:
                    cross_track = abs(dx*(by-start_y) - dy*(bx-start_x)) / length
                    detour = max(detour, cross_track)
                    self.peak_detour = max(self.peak_detour, detour)
                now = time.monotonic()
                if now - last_report >= 4.:
                    print(f'NAV2 | Base ({bx:.2f}, {by:.2f}) | planned paths {self.path_count} '
                          f'| yaw {math.degrees(yaw):+.1f} deg | turn cmd {self.command[1]:+.2f} rad/s '
                          f'| max leg deviation {detour:.2f} m', flush=True)
                    last_report = now
            if not result.done():
                raise RuntimeError(f'Nav2 timed out on the aisle leg to {label}. The forklift has stopped.')
            outcome = result.result()
            if outcome.status != GoalStatus.STATUS_SUCCEEDED:
                error = getattr(outcome.result, 'error_code', 'unavailable')
                raise RuntimeError(f'Nav2 did not reach the goal (status {outcome.status}, error {error}).')
        finally:
            self.enabled = False
            self.node.motion = (0., 0.)
            self.node.publish(stop=True)
            if goal_handle is not None and result is not None and not result.done() and self.node.context.ok():
                goal_handle.cancel_goal_async()

        self.node.brake()
        bx, by, yaw = self.node.base()
        error = math.hypot(x-bx, y-by)
        if error > .3:
            raise RuntimeError(f'Nav2 reported success but stopped {error:.2f} m from the goal.')
        yaw_error = math.atan2(math.sin(heading-yaw), math.cos(heading-yaw))
        if abs(yaw_error) > .3:
            raise RuntimeError(f'Nav2 stopped with {math.degrees(yaw_error):+.1f} degrees of heading error.')
        self.legs.append(dict(goal=label, loaded=self.node.require_load,
                              position_error_m=error, paths=self.path_count-initial_paths,
                              deviation_m=detour))
        self.node.announce(f'NAV2 PASS | {label} reached and stopped | max leg deviation {detour:.2f} m')
