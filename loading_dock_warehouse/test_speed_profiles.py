"""Offline regression checks for the simulation-only Turbo speed profile."""
from pathlib import Path
import tempfile
from unittest import TestCase, main

from warehouse_speed import V2_FAST_CRUISE, nav_speed_profile, limit_cruise, write_mission_costmap_overrides


class SpeedProfileTests(TestCase):
    def test_original_profiles_and_turbo(self):
        self.assertEqual(nav_speed_profile(), ('standard', .55, .40))
        self.assertEqual(nav_speed_profile(fast=True), ('fast', .88, .60))
        self.assertEqual(nav_speed_profile(fast=True, boost=True), ('boost', 1.10, .72))
        self.assertEqual(nav_speed_profile(fast=True, boost=True, turbo=True), ('turbo', 1.30, .85))
        for args in (dict(turbo=True), dict(fast=True, turbo=True), dict(boost=True, turbo=True)):
            with self.assertRaises(ValueError):
                nav_speed_profile(**args)

    def test_turbo_override_changes_only_cruise(self):
        with tempfile.TemporaryDirectory() as temp:
            directory = Path(temp)
            boost = write_mission_costmap_overrides(directory, fast=True, boost=True).read_text()
            turbo = write_mission_costmap_overrides(directory, fast=True, boost=True, turbo=True).read_text()
            self.assertEqual(turbo, boost.replace('desired_linear_vel: 1.10', 'desired_linear_vel: 1.30'))

    def test_caps_preserve_turn_curvature(self):
        for linear, angular, limit in ((1.8, .3, 1.30), (1.3, -.2, .85), (-1.3, .4, .85)):
            v, w = limit_cruise(linear, angular, limit)
            self.assertAlmostEqual(abs(v), limit)
            self.assertAlmostEqual(w / v, angular / linear)
        self.assertEqual(limit_cruise(.2, .3, .85), (.2, .3))
        self.assertEqual(limit_cruise(0., .3, .85), (0., .3))

    def test_v2_fast_cruise_changes_only_nav2_cruise_limits(self):
        self.assertEqual(V2_FAST_CRUISE, ('v2_fast_cruise', .88, .60))
        with tempfile.TemporaryDirectory() as temp:
            directory = Path(temp)
            standard = write_mission_costmap_overrides(directory).read_text()
            faster = write_mission_costmap_overrides(directory, v2_fast_cruise=True).read_text()
            self.assertEqual(faster, standard + '      desired_linear_vel: 0.88\n')
            with self.assertRaises(ValueError):
                write_mission_costmap_overrides(directory, fast=True, v2_fast_cruise=True)


if __name__ == '__main__':
    main()
