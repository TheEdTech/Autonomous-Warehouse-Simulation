"""Offline checks for the V2 lift stage, independent of ROS and Gazebo."""
import math
import json
from pathlib import Path
import subprocess
import sys
import tempfile
from unittest import TestCase, main
import xml.etree.ElementTree as ET

from build_forklift_v2_lift_test import (
    ROOT, MAST_JOINT, CARRIAGE_JOINT, MAST_LIMIT, CARRIAGE_LIMIT, PREFIX, make_robot,
    PALLET_NAME, BOX_NAME, PALLET_UNDERSIDE_M, build, RETRIEVAL_WORLD_NAME,
    RETRIEVAL_HOME_X, RETRIEVAL_PALLET_X, RETRIEVAL_DISPATCH_X, SHELF_SURFACES,
)
from run_forklift_v2_lift_test import (
    FORK_TOP_AT_REST, MAX_TRAVEL, TARGET_HEIGHTS, LOADED_TARGET_HEIGHTS,
    UP_RATE, DOWN_RATE, LOADED_UP_RATE, LOADED_DOWN_RATE, lift_rates, split_lift_target, step_toward,
    placement_plan, pallet_on_shelf, RACK_CENTER_X, RACK_HALF_DEPTH,
    LOADED_APPROACH_SPEED, SHELF_INSERT_SPEED, EMPTY_WITHDRAW_SPEED,
    EMPTY_REPOSITION_SPEED, MAX_RAISED_PRECISION_SPEED,
    retrieval_plan, pallet_on_dispatch,
)


class V2LiftTests(TestCase):
    def test_serial_joint_graph_and_controller_topics(self):
        robot = make_robot()
        joints = {j.get('name'): j for j in robot.findall('joint')}
        self.assertEqual(joints[MAST_JOINT].findtext('parent'), 'mast_link')
        self.assertEqual(joints[MAST_JOINT].findtext('child'), 'mast_extension')
        self.assertEqual(joints[CARRIAGE_JOINT].findtext('parent'), 'mast_extension')
        self.assertEqual(joints[CARRIAGE_JOINT].findtext('child'), 'fork_carriage')
        self.assertEqual(float(joints[MAST_JOINT].findtext('axis/limit/upper')), MAST_LIMIT)
        self.assertEqual(float(joints[CARRIAGE_JOINT].findtext('axis/limit/upper')), CARRIAGE_LIMIT)
        controllers = {p.findtext('joint_name'): p.findtext('topic') for p in
                       robot.findall("plugin[@filename='gz-sim-joint-position-controller-system']")}
        self.assertEqual(controllers, {MAST_JOINT: PREFIX+'/mast_cmd', CARRIAGE_JOINT: PREFIX+'/carriage_cmd'})

    def test_wheels_and_original_fork_collisions_unchanged(self):
        v1 = ET.parse(ROOT/'robot_assets.sdf').find("model[@name='warehouse_forklift']")
        v2 = make_robot()
        for old in v1.findall('joint'):
            if old.get('name').endswith('_wheel_joint'):
                self.assertEqual(ET.tostring(old), ET.tostring(v2.find(f"joint[@name='{old.get('name')}']")))
        old = v1.find("link[@name='fork_carriage']")
        new = v2.find("link[@name='fork_carriage']")
        self.assertEqual([ET.tostring(c) for c in old.findall('collision')],
                         [ET.tostring(c) for c in new.findall('collision')])
        self.assertEqual(v1.findtext("joint[@name='fork_carriage_joint']/axis/limit/upper"), '1.35')

    def test_target_height_split_and_limits(self):
        for height in TARGET_HEIGHTS:
            mast, carriage = split_lift_target(height-FORK_TOP_AT_REST)
            self.assertAlmostEqual(FORK_TOP_AT_REST+mast+carriage, height)
            self.assertLessEqual(mast, MAST_LIMIT)
            self.assertLessEqual(carriage, CARRIAGE_LIMIT)
        self.assertEqual(split_lift_target(0.), (0., 0.))
        self.assertEqual(split_lift_target(CARRIAGE_LIMIT), (0., CARRIAGE_LIMIT))
        self.assertAlmostEqual(sum(split_lift_target(MAX_TRAVEL)), MAX_TRAVEL)
        for invalid in (-.1, MAX_TRAVEL+.1, math.nan, math.inf):
            with self.assertRaises(ValueError):
                split_lift_target(invalid)

    def test_ramp_never_overshoots(self):
        self.assertEqual(step_toward(0., .5, 0.), 0.)
        self.assertLessEqual(step_toward(0., .5, 100.), .18*.15)
        self.assertAlmostEqual(step_toward(.499, .5, 1.), .5)
        self.assertAlmostEqual(step_toward(.001, 0., 1.), 0.)

    def test_loaded_profile_rates_and_shelf_clearances(self):
        self.assertEqual((UP_RATE, DOWN_RATE), (.18, .25))
        self.assertEqual(lift_rates(), (.18, .25))
        self.assertEqual(lift_rates(True, True), (.18, .25))
        self.assertEqual(lift_rates(True), (.20, .27))
        self.assertLess(max(LOADED_UP_RATE, LOADED_DOWN_RATE), .3)
        self.assertAlmostEqual(step_toward(0., .5, .1, lift_rates(True)), .02)
        self.assertAlmostEqual(step_toward(.5, 0., .1, lift_rates(True)), .473)
        self.assertEqual(lift_rates(True, fast_lift=True), (.25, .30))
        self.assertAlmostEqual(step_toward(0., .5, .1, lift_rates(True, fast_lift=True)), .025)
        self.assertAlmostEqual(step_toward(.5, 0., .1, lift_rates(True, fast_lift=True)), .47)
        robot = make_robot()
        for name in (MAST_JOINT, CARRIAGE_JOINT):
            limit = float(robot.findtext(f"joint[@name='{name}']/axis/limit/velocity"))
            self.assertLessEqual(max(lift_rates(True, fast_lift=True)), limit)
        for invalid in (dict(fast_lift=True), dict(loaded=True, same_rate=True, fast_lift=True)):
            with self.assertRaises(ValueError):
                lift_rates(**invalid)
        for target, shelf in zip(LOADED_TARGET_HEIGHTS, (.50, 1.20, 1.90, 2.60)):
            self.assertGreater(target-PALLET_UNDERSIDE_M, shelf+.05)
            self.assertLessEqual(target-FORK_TOP_AT_REST, MAX_TRAVEL)
        self.assertEqual(LOADED_TARGET_HEIGHTS[-1], FORK_TOP_AT_REST)

    def test_loaded_models_are_dynamic_and_forks_fit_initial_pallet_openings(self):
        world = ET.parse(build(loaded=True)).find('world')
        pallet = world.find(f"model[@name='{PALLET_NAME}']")
        box = world.find(f"model[@name='{BOX_NAME}']")
        for load, mass in ((pallet, 6.), (box, 1.)):
            self.assertNotEqual(load.findtext('static'), 'true')
            self.assertEqual(float(load.findtext('link/inertial/mass')), mass)
            self.assertTrue(load.findall('link/collision'))
            self.assertFalse(load.findall('joint'))
        # The tines are under the top deck but clear of all three runners.
        self.assertGreater(FORK_TOP_AT_REST-.035, .002+.025)
        self.assertLess(FORK_TOP_AT_REST, .002+PALLET_UNDERSIDE_M)
        for tine_y in (-.13, .13):
            for runner_y in (-.255, 0., .255):
                self.assertGreater(abs(tine_y-runner_y), .09)

    def test_placement_plan_geometry_for_all_levels(self):
        for level in range(1, 5):
            plan = placement_plan(level)
            h = plan['shelf_height']
            self.assertLess(plan['approach_x']+1.18+.4, RACK_CENTER_X-RACK_HALF_DEPTH-.10)
            self.assertGreater(plan['raise_height']-PALLET_UNDERSIDE_M, h+.05)
            self.assertLessEqual(plan['raise_height']-FORK_TOP_AT_REST, MAX_TRAVEL)
            self.assertGreater(plan['release_height']-.035, h+.025)
            self.assertLess(plan['release_height'], h+PALLET_UNDERSIDE_M)
            self.assertAlmostEqual(plan['insert_x']+1.18, plan['pallet_x'])
            self.assertTrue(pallet_on_shelf((plan['pallet_x'], 0, h, 0, 0), h))
            self.assertFalse(pallet_on_shelf((plan['pallet_x'], 0, h+.10, 0, 0), h))
            self.assertFalse(pallet_on_shelf((2.5, 0, h, 0, 0), h))
            self.assertFalse(pallet_on_shelf((plan['pallet_x'], 0, h, 0, .3), h))
            if level < 4:
                # Loaded carton and backrest clear the underside above.
                self.assertLess(plan['raise_height']-PALLET_UNDERSIDE_M+.54, h+.65)
                self.assertLess(plan['raise_height']+.4325, h+.65)
        with self.assertRaises(ValueError):
            placement_plan(5)

    def test_precision_speed_increase_preserves_loaded_travel_limit(self):
        self.assertEqual(LOADED_APPROACH_SPEED, .20)
        self.assertEqual(EMPTY_REPOSITION_SPEED, .26)
        self.assertEqual(SHELF_INSERT_SPEED, .13)
        self.assertEqual(EMPTY_WITHDRAW_SPEED, .13)
        self.assertEqual(MAX_RAISED_PRECISION_SPEED, .13)
        self.assertLessEqual(SHELF_INSERT_SPEED, MAX_RAISED_PRECISION_SPEED)
        self.assertLessEqual(EMPTY_WITHDRAW_SPEED, MAX_RAISED_PRECISION_SPEED)

    def test_retrieval_world_uses_dynamic_shelf_loads_at_all_four_levels(self):
        with tempfile.TemporaryDirectory() as d:
            for level, height in enumerate(SHELF_SURFACES, 1):
                path = build(retrieve_level=level, destination=Path(d)/f'retrieve{level}.sdf')
                world = ET.parse(path).find('world')
                self.assertEqual(world.get('name'), RETRIEVAL_WORLD_NAME)
                robot = world.find("model[@name='warehouse_forklift_v2']")
                self.assertAlmostEqual(float(robot.findtext('pose').split()[0]), RETRIEVAL_HOME_X)
                for name, offset in ((PALLET_NAME, .002), (BOX_NAME, .343)):
                    item = world.find(f"model[@name='{name}']")
                    self.assertNotEqual(item.findtext('static'), 'true')
                    self.assertFalse(item.findall('joint'))
                    self.assertTrue(item.findall('link/collision'))
                    x, y, z = map(float, item.findtext('pose').split()[:3])
                    self.assertAlmostEqual(x, RETRIEVAL_PALLET_X)
                    self.assertEqual(y, 0.)
                    self.assertAlmostEqual(z, height+offset)
                floor = world.find("model[@name='preview_floor']/link")
                self.assertIsNotNone(floor.find("visual[@name='dispatch_zone']"))
                self.assertIsNotNone(floor.find("visual[@name='home_zone']"))
                self.assertIsNone(floor.find("collision[@name='dispatch_zone_collision']"))

    def test_retrieval_plan_fork_clearance_and_dispatch(self):
        for level, height in enumerate(SHELF_SURFACES, 1):
            p = retrieval_plan(level)
            self.assertAlmostEqual(p['pickup_height'], height+.075)
            self.assertGreater(p['pickup_height']-.035, height+.025)
            self.assertLess(p['pickup_height'], height+PALLET_UNDERSIDE_M)
            self.assertGreater(p['raise_height']-PALLET_UNDERSIDE_M, height+.05)
            self.assertLessEqual(p['raise_height']-FORK_TOP_AT_REST, MAX_TRAVEL)
            self.assertAlmostEqual(p['insert_x']+1.18, RETRIEVAL_PALLET_X)
            self.assertLess(p['approach_x']+1.18+.4, RACK_CENTER_X-RACK_HALF_DEPTH-.035)
            self.assertAlmostEqual(p['dispatch_base_x']+1.18, RETRIEVAL_DISPATCH_X)
            self.assertLess(p['dispatch_base_x']-1.25+1.52, p['dispatch_x']-.4)
            self.assertLess(p['home_x'], p['dispatch_base_x']-1.25)
            self.assertTrue(pallet_on_dispatch((p['dispatch_x'], 0., 0., 0., 0.)))
            self.assertFalse(pallet_on_dispatch((p['dispatch_x'], 0., .10, 0., 0.)))
            self.assertFalse(pallet_on_dispatch((p['dispatch_x']+.12, 0., 0., 0., 0.)))

    def test_retrieval_cli_plan_without_ros(self):
        cmd = [sys.executable, str(ROOT/'run_forklift_v2_lift_test.py'), '--retrieve-level', '4', '--plan-only']
        completed = subprocess.run(cmd, capture_output=True, text=True, check=True)
        self.assertEqual(json.loads(completed.stdout), retrieval_plan(4))


if __name__ == '__main__':
    main()
