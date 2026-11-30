"""Offline checks for the V2 obstacle arena and navigation integration."""
from pathlib import Path
from types import SimpleNamespace as NS
from unittest import TestCase, main
from unittest.mock import patch
import json
import math
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET

import warehouse_map
from warehouse_docking import grid_clear, turn_samples, travel_samples
from warehouse_sensors import LIDAR_FRAME, CAMERA_FRAME, DRIVING_CAMERA_FRAME
from build_forklift_v2_nav_test import (
    ROOT, V2_LIDAR_POSITION, V2_START, V2_GOAL, V2_RETURN_WAYPOINTS, V2_SELF_VISIBILITY,
    FLOOR_SIZE, build, mast_retracted,
)


def grid_message():
    return NS(header=NS(frame_id=''),
              info=NS(resolution=0., width=0, height=0,
                      origin=NS(position=NS(x=0., y=0., z=0.),
                                orientation=NS(x=0., y=0., z=0., w=1.))),
              data=[])


class V2NavigationTests(TestCase):
    def test_arena_and_robot_preserve_the_working_topic_contract(self):
        with tempfile.TemporaryDirectory() as d:
            world = ET.parse(build(Path(d)/'arena.sdf')).find('world')
        self.assertEqual(world.get('name'), 'loading_dock_warehouse')
        self.assertEqual(tuple(map(float, world.findtext(
            "model[@name='floor']/link/collision/geometry/box/size").split())), FLOOR_SIZE)
        robot = world.find("model[@name='warehouse_forklift']")
        self.assertEqual(len(robot.findall("joint[@type='prismatic']")), 2)
        self.assertFalse(robot.findall("plugin[@filename='gz-sim-pose-publisher-system']"))
        controllers = {p.findtext('joint_name'): p.findtext('topic') for p in
                       robot.findall("plugin[@filename='gz-sim-joint-position-controller-system']")}
        self.assertEqual(controllers, {'mast_extension_joint':'/forklift/mast_cmd',
                                       'fork_carriage_joint':'/forklift/lift_cmd'})
        drive = robot.find("plugin[@filename='gz-sim-diff-drive-system']")
        self.assertEqual(drive.findtext('topic'), '/forklift/cmd_vel')
        self.assertEqual(drive.findtext('odom_topic'), '/forklift/odom')
        self.assertEqual(robot.find("plugin[@filename='gz-sim-joint-state-publisher-system']").findtext('topic'),
                         '/forklift/joint_states')
        sensors = {s.get('name'): s for s in robot.findall('link/sensor')}
        self.assertEqual(set(sensors), {LIDAR_FRAME, CAMERA_FRAME, DRIVING_CAMERA_FRAME})
        self.assertEqual(tuple(map(float, sensors[LIDAR_FRAME].findtext('pose').split()[:3])),
                         V2_LIDAR_POSITION)
        self.assertEqual(sensors[LIDAR_FRAME].findtext('topic'), '/scan')
        self.assertEqual(sensors[CAMERA_FRAME].get('type'), 'rgbd_camera')
        self.assertEqual(sensors[DRIVING_CAMERA_FRAME].get('type'), 'camera')
        mask = int(sensors[LIDAR_FRAME].findtext('lidar/visibility_mask'))
        for visual in robot.findall('link/visual'):
            self.assertEqual(int(visual.findtext('visibility_flags')), V2_SELF_VISIBILITY)
            self.assertEqual(mask & int(visual.findtext('visibility_flags')), 0)
        for item in world.findall('model'):
            if item.get('name') != 'warehouse_forklift':
                for visual in item.findall('link/visual'):
                    self.assertNotEqual(mask & int(visual.findtext('visibility_flags', '4294967295')), 0)
        self.assertTrue(world.find("model[@name='central_obstacle']/link/collision") is not None)

    def test_static_map_blocks_direct_route_and_leaves_a_detour(self):
        with tempfile.TemporaryDirectory() as d:
            path = build(Path(d)/'arena.sdf')
            with patch.object(warehouse_map, 'OccupancyGrid', grid_message, create=True):
                grid = warehouse_map.build_navigation_occupancy_grid(path)
        footprint = (-.65, 1.60, .55)
        self.assertTrue(grid_clear(grid, [V2_START, V2_GOAL], footprint))
        self.assertFalse(grid_clear(grid, [(3.8, 0., 0.)], footprint))
        self.assertTrue(grid_clear(grid, [(x, 2.5, 0.) for x in (1., 3., 4., 5.)], footprint))
        # Validate a conservative swept turn/straight reference route
        # through the return waypoints, not just individual goal cells.
        poses = (V2_GOAL, *V2_RETURN_WAYPOINTS)
        for a, b in zip(poses, poses[1:]):
            heading = math.atan2(b[1]-a[1], b[0]-a[0])
            for sweep in (turn_samples(a, heading), travel_samples(a, b, heading),
                          turn_samples((b[0], b[1], heading), b[2])):
                self.assertTrue(grid_clear(grid, sweep, footprint), (a, b))

    def test_mast_retraction_interlock(self):
        self.assertTrue(mast_retracted(0., 0.))
        self.assertTrue(mast_retracted(.01, .12))
        for mast, carriage in ((None, 0.), (.10, 0.), (0., .16), (.025, .15),
                                (math.nan, 0.), (0., math.inf)):
            self.assertFalse(mast_retracted(mast, carriage))

    def test_cli_is_opt_in_and_full_v2_warehouse_uses_approved_profile(self):
        launcher = str(ROOT/'auto_pick_and_place.py')
        def run(*args):
            return subprocess.run([sys.executable, launcher, *args, '--plan-only'],
                                  capture_output=True, text=True)
        plan = json.loads(run('--forklift', 'v2', '--nav2-test').stdout)
        self.assertEqual(plan['goal_pose'], list(V2_GOAL))
        self.assertEqual(plan['return_pose'], list(V2_START))
        self.assertEqual(plan['return_waypoints'], [list(pose) for pose in V2_RETURN_WAYPOINTS])
        self.assertEqual(plan['speed_profile'], 'standard')
        turbo = json.loads(run('--forklift','v2','--nav2-test','--fast','--boost','--turbo').stdout)
        self.assertEqual(turbo['speed_profile'], 'turbo')
        original = json.loads(run('--nav2-test').stdout)
        self.assertEqual(original, {'mode':'nav2_test', 'goal_pose':[.30, 2.50, 0.]})
        web = json.loads(run('--forklift','v2','--web').stdout)
        self.assertEqual(web['environment'], 'full_warehouse')
        self.assertEqual(web['speed_profile'], 'standard')
        self.assertEqual(web['baseline']['shelf_insert_mps'], .13)
        compact = json.loads(run('--forklift','v2','--web','--camera-quality','compact').stdout)
        self.assertEqual(compact['baseline'], web['baseline'])
        self.assertEqual(compact['camera_quality'], 'compact')
        self.assertEqual(compact['performance'], 'gazebo_viewer_map_rviz')
        headless = json.loads(run('--forklift','v2','--web','--camera-quality','compact','--performance').stdout)
        self.assertEqual(headless['performance'], 'headless_gazebo_map_rviz')
        self.assertEqual(headless['baseline'], web['baseline'])
        fast = json.loads(run('--forklift','v2','--web','--v2-fast-cruise','--camera-quality','compact').stdout)
        self.assertEqual(fast['speed_profile'], 'v2_fast_cruise')
        self.assertEqual(fast['baseline'], compact['baseline'])
        self.assertEqual(fast['active_speed_settings'], dict(compact['baseline'], nav2_empty_cruise_mps=.88,
                                                            nav2_loaded_cruise_mps=.60))
        self.assertNotEqual(run('--web','--v2-fast-cruise').returncode, 0)
        self.assertNotEqual(run('--forklift','v2','--nav2-test','--v2-fast-cruise').returncode, 0)
        self.assertNotEqual(run('--forklift','v2','--web','--v2-fast-cruise','--fast').returncode, 0)
        self.assertNotIn('forklift', json.loads(run('--web').stdout))
        self.assertNotEqual(run('--forklift','v2','--web','--fast').returncode, 0)
        self.assertNotEqual(run('--forklift','v2','--web','--legacy-handling').returncode, 0)
        self.assertNotEqual(run('--forklift','v2').returncode, 0)


if __name__ == '__main__':
    main()
