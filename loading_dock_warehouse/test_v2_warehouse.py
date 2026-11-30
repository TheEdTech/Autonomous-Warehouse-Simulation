"""Offline integration checks; no ROS installation or live Gazebo required."""
import json
import math
from pathlib import Path
import tempfile
from unittest import TestCase, main
import xml.etree.ElementTree as ET

from build_forklift_v2_nav_test import ROOT, build_warehouse, V2_LIDAR_POSITION
from build_forklift_v2_lift_test import make_robot
from warehouse_v2_integration import (
    baseline, v2_layout, shelf_targets, motion_allowed, split_lift_target,
    LOADED_TRAVEL_HEIGHT, MAX_LIFT_TRAVEL,
)
from warehouse_web import Dashboard
from warehouse_video import PROFILES, camera_render_settings
from warehouse_speed import V2_FAST_CRUISE


class V2WarehouseTests(TestCase):
    def test_front_rack_order_matches_physical_warehouse(self):
        layout=json.loads((ROOT/'world_layout.json').read_text(encoding='utf-8'))
        for scene in (layout,v2_layout(layout)):
            dashboard=Dashboard(scene)
            front=sorted((r for r in dashboard.state()['racks'] if r['row']=='front'),key=lambda r:r['number'])
            self.assertEqual([(r['number'],r['id'],r['position']) for r in front],
                             [(1,'inner_rack_8',8),(2,'inner_rack_m3',-3),
                              (3,'inner_rack_m6',-6),(4,'inner_rack_m9',-9)])
            self.assertEqual([r['display_position'] for r in front],[-8,3,6,9])
            self.assertEqual(dashboard.bays['inner_rack_8',1,2][2],[11.5,8])
            back=sorted((r for r in dashboard.state()['racks'] if r['row']=='back'),key=lambda r:r['number'])
            self.assertEqual([r['display_position'] for r in back],[-9,-6,-3,0,3,6,9])
            self.assertEqual(back[3]['id'],'wall_rack_0')

    def test_compact_stream_matches_isolated_v2_camera_workload(self):
        self.assertEqual(camera_render_settings('compact'), (320, 180, 20, 15))
        for reduced in (False, True):
            self.assertEqual(camera_render_settings('compact', reduced_graphics=reduced),
                             camera_render_settings('economy', reduced_graphics=reduced))
        self.assertTrue(PROFILES['compact']['stream'])
        self.assertFalse(PROFILES['economy']['stream'])
        self.assertEqual(camera_render_settings('balanced'), (854, 480, 30, 30))
        self.assertEqual(camera_render_settings('hd'), (1280, 720, 30, 30))
        self.assertEqual(camera_render_settings('hd60'), (1280, 720, 60, 60))

    def test_world_copy_preserves_racks_loads_and_spawn(self):
        path = ROOT/'warehouse_world.sdf'
        raw = path.read_bytes()
        original = ET.fromstring(raw).find('world')
        with tempfile.TemporaryDirectory() as folder:
            copied = ET.parse(build_warehouse(Path(folder)/'warehouse.sdf')).find('world')
        self.assertEqual(path.read_bytes(), raw)
        def models(world):
            return {m.get('name'): m for m in world.findall('model')}
        expected, actual = models(original), models(copied)
        self.assertEqual(set(expected), set(actual))
        # The existing warehouse and all of its model geometry remain the same.
        for name in expected.keys() - {'warehouse_forklift'}:
            for key in ('pose', 'static'):
                self.assertEqual(expected[name].findtext(key), actual[name].findtext(key), name)
            self.assertEqual(len(expected[name].findall('.//collision')),
                             len(actual[name].findall('.//collision')), name)
        robot = actual['warehouse_forklift']
        self.assertEqual(robot.findtext('pose'), expected['warehouse_forklift'].findtext('pose'))
        self.assertEqual(len(robot.findall("joint[@type='prismatic']")), 2)
        self.assertEqual(len(copied.findall("plugin[@name='gz::sim::systems::Sensors']")), 1)
        self.assertEqual(tuple(map(float, robot.findtext(
            "link[@name='base_link']/sensor[@type='gpu_lidar']/pose").split()[:3])), V2_LIDAR_POSITION)
        # Match the compact LiDAR appearance in the earlier V2 lift tests,
        # while preserving the operational sensor pose and self-scan mask.
        base = robot.find("link[@name='base_link']")
        reference = make_robot().find("link[@name='base_link']")
        for name in ('sensor_mount_placeholder', 'lidar_placeholder', 'lidar_blue_band'):
            visual = base.find(f"visual[@name='{name}']")
            original_visual = reference.find(f"visual[@name='{name}']")
            self.assertIsNotNone(visual)
            for field in ('pose', 'geometry', 'material'):
                self.assertEqual(
                    [(element.tag, (element.text or '').strip()) for element in visual.find(field).iter()],
                    [(element.tag, (element.text or '').strip()) for element in original_visual.find(field).iter()])
        self.assertIsNone(base.find("visual[@name='rear_lidar_mount']"))
        self.assertIsNone(base.find("visual[@name='rear_lidar_head']"))
        for uri in copied.findall('.//geometry/mesh/uri'):
            self.assertTrue('://' in uri.text or Path(uri.text).is_absolute())

    def test_v2_dashboard_enables_all_free_levels_without_mutating_original(self):
        layout = json.loads((ROOT/'world_layout.json').read_text(encoding='utf-8'))
        v1, v2 = Dashboard(layout), Dashboard(v2_layout(layout))
        self.assertEqual(v1.occupied, v2.occupied)
        self.assertEqual(v1.stations, v2.stations)
        self.assertEqual(v1.racks, v2.racks)
        self.assertEqual(set(v1.bays), set(v2.bays))
        self.assertTrue(all(b[0] for b in v2.bays.values()))
        self.assertFalse(v1.bays['wall_rack_0', 3, 2][0])
        self.assertNotIn(('wall_rack_0', 1, 2), v2.occupied)
        self.assertEqual(v2.box_numbers[3], 3)

    def test_baseline_speeds_and_shelf_targets(self):
        self.assertEqual(baseline(), dict(
            nav2_empty_cruise_mps=.55, nav2_loaded_cruise_mps=.40, turn_radps=.48,
            loaded_approach_mps=.20, empty_reposition_mps=.26,
            shelf_insert_mps=.13, shelf_withdraw_mps=.13,
            loaded_lift_mps=[.25, .30], empty_lift_mps=[.18, .25]))
        for height in (.50, 1.20, 1.90, 2.60):
            up, down = shelf_targets(height)
            self.assertAlmostEqual(up+.075, height+.18)
            self.assertAlmostEqual(down+.075, height+.075)
            self.assertLessEqual(up, MAX_LIFT_TRAVEL)
            self.assertAlmostEqual(sum(split_lift_target(up)), up)
        with self.assertRaises(ValueError):
            shelf_targets(3.30)

    def test_motion_interlock(self):
        self.assertTrue(motion_allowed(0., 0., .55, .48, 0.))
        self.assertTrue(motion_allowed(0., LOADED_TRAVEL_HEIGHT, .4, .48,
                                       LOADED_TRAVEL_HEIGHT, loaded=True))
        self.assertFalse(motion_allowed(0., LOADED_TRAVEL_HEIGHT, .4, .48, 0.))
        self.assertFalse(motion_allowed(0., 0., .56, 0., 0.))
        self.assertFalse(motion_allowed(0., 0., 0., .49, 0.))
        self.assertFalse(motion_allowed(None, 0., .20, 0., 0.))
        self.assertFalse(motion_allowed(math.nan, 0., .20, 0., 0.))
        for height in (.50, 1.20, 1.90, 2.60):
            for target, velocity in zip(shelf_targets(height), (.13, -.13)):
                mast, carriage = split_lift_target(target)
                self.assertFalse(motion_allowed(mast, carriage, velocity, 0., target))
                self.assertTrue(motion_allowed(mast, carriage, velocity, .12, target, precision=True))
                self.assertFalse(motion_allowed(mast, carriage, .14, 0., target, precision=True))
                self.assertFalse(motion_allowed(mast, carriage, 0., .10, target, precision=True))
                self.assertFalse(motion_allowed(mast, carriage, velocity, 0., target+.04, precision=True))

    def test_experimental_cruise_allows_faster_low_height_aisles_only(self):
        self.assertEqual(baseline(V2_FAST_CRUISE), dict(baseline(), nav2_empty_cruise_mps=.88,
                                                      nav2_loaded_cruise_mps=.60))
        self.assertFalse(motion_allowed(0., 0., .88, 0., 0.))
        self.assertTrue(motion_allowed(0., 0., .88, .48, 0., fast_cruise=True))
        self.assertFalse(motion_allowed(0., 0., .89, 0., 0., fast_cruise=True))
        self.assertFalse(motion_allowed(0., LOADED_TRAVEL_HEIGHT, .88, 0., LOADED_TRAVEL_HEIGHT,
                                        loaded=True, fast_cruise=True))
        self.assertTrue(motion_allowed(0., LOADED_TRAVEL_HEIGHT, .60, 0., LOADED_TRAVEL_HEIGHT,
                                       loaded=True, fast_cruise=True))
        self.assertFalse(motion_allowed(0., LOADED_TRAVEL_HEIGHT, .60, 0., LOADED_TRAVEL_HEIGHT,
                                        loaded=True))
        self.assertFalse(motion_allowed(0., LOADED_TRAVEL_HEIGHT, .61, 0., LOADED_TRAVEL_HEIGHT,
                                        loaded=True, fast_cruise=True))
        self.assertFalse(motion_allowed(.2, 1.35, .60, 0., 1.55, loaded=True, fast_cruise=True))
        self.assertFalse(motion_allowed(.2, 1.35, .88, 0., 1.55, fast_cruise=True))
        self.assertFalse(motion_allowed(.2, 1.35, .88, 0., 1.55, precision=True, fast_cruise=True))


if __name__ == '__main__':
    main()
