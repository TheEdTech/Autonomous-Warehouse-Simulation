"""Offline invariants for the opt-in lightweight warehouse and 2 ms physics."""
import json
from pathlib import Path
import subprocess
import sys
import tempfile
from types import SimpleNamespace as NS
from unittest import TestCase, main
from unittest.mock import patch
import xml.etree.ElementTree as ET

import warehouse_map
from build_forklift_v2_lift_test import build
from build_forklift_v2_nav_test import ROOT, build_warehouse
from warehouse_retrieval import retrieval_layout, shelf_models
from warehouse_v2_integration import v2_layout
from warehouse_performance import set_physics_step


def grid_message():
    return NS(header=NS(frame_id=''), info=NS(resolution=0.,width=0,height=0,
              origin=NS(position=NS(x=0.,y=0.,z=0.),
                        orientation=NS(x=0.,y=0.,z=0.,w=1.))),data=[])


def collision_signature(world):
    def signature(element):
        return (element.tag, tuple(sorted(element.attrib.items())),
                (element.text or '').strip(), tuple(signature(child) for child in element))
    return {m.get('name'): [signature(c) for c in m.findall('.//collision')]
            for m in world.findall('model') if m.findall('.//collision')}


class V2PerformanceTests(TestCase):
    def test_lightweight_world_keeps_entire_robot_and_physical_map(self):
        original=(ROOT/'warehouse_world.sdf').read_bytes()
        layout=v2_layout(json.loads((ROOT/'world_layout.json').read_text(encoding='utf8')))
        for retrieval in (None,retrieval_layout(layout)):
            with self.subTest(retrieval=bool(retrieval)), tempfile.TemporaryDirectory() as folder:
                p=Path(folder)
                normal=build_warehouse(p/'normal.sdf',retrieval)
                fast=build_warehouse(p/'fast.sdf',retrieval,performance=True)
                a,b=(ET.parse(f).find('world') for f in (normal,fast))
                self.assertEqual(a.findtext('physics/max_step_size'),'0.001')
                self.assertEqual(b.findtext('physics/max_step_size'),'0.002')
                for name in ('warehouse_forklift','pallet','test_box','floor_lane_markings'):
                    self.assertEqual(ET.tostring(a.find(f"model[@name='{name}']")),
                                     ET.tostring(b.find(f"model[@name='{name}']")))
                if retrieval:
                    name='dispatch_bay_markings'
                    self.assertEqual(ET.tostring(a.find(f"model[@name='{name}']")),
                                     ET.tostring(b.find(f"model[@name='{name}']")))
                    load=retrieval['shelf_stock'][0]
                    parked=b.find(f"model[@name='{load['pallet_model']}']")
                    self.assertEqual(len(parked.findall('link/visual')),2)
                    assets=ET.parse(ROOT/'robot_assets.sdf').getroot()
                    self.assertEqual(sum(len(m.findall('link/visual')) for m in shelf_models(load,assets,parked=False)),6)
                self.assertEqual(collision_signature(a),collision_signature(b))
                self.assertEqual([ET.tostring(l) for l in a.findall('light')],[ET.tostring(l) for l in b.findall('light')])
                self.assertLess(len(b.findall('.//visual')),len(a.findall('.//visual'))*.65)
                with patch.object(warehouse_map,'OccupancyGrid',grid_message,create=True):
                    self.assertEqual(warehouse_map.build_navigation_occupancy_grid(normal).data,
                                     warehouse_map.build_navigation_occupancy_grid(fast).data)
        self.assertEqual((ROOT/'warehouse_world.sdf').read_bytes(),original)

    def test_isolated_step_changes_only_physics_and_preserves_model(self):
        with tempfile.TemporaryDirectory() as d:
            a=ET.parse(build(loaded=True,destination=Path(d)/'a.sdf')).find('world')
            b=ET.parse(build(loaded=True,destination=Path(d)/'b.sdf',physics_step_ms=2)).find('world')
            self.assertEqual(float(a.findtext('physics/max_step_size')),.001)
            self.assertEqual(float(b.findtext('physics/max_step_size')),.002)
            b.find('physics/max_step_size').text=a.findtext('physics/max_step_size')
            self.assertEqual(ET.tostring(a),ET.tostring(b))
            with self.assertRaises(ValueError):
                set_physics_step(a,4)

    def test_opt_in_cli_preserves_approved_motion_and_camera_profile(self):
        command=[sys.executable,str(ROOT/'auto_pick_and_place.py'),'--plan-only','--forklift','v2','--web',
                 '--v2-fast-cruise','--camera-quality','compact']
        original=json.loads(subprocess.check_output(command,text=True))
        faster=json.loads(subprocess.check_output(command+['--v2-performance'],text=True))
        self.assertEqual(faster['active_speed_settings'],original['active_speed_settings'])
        self.assertEqual(faster['camera_quality'],original['camera_quality'])
        self.assertEqual(faster['performance'],original['performance'])
        self.assertEqual(faster['physics_step_ms'],2)
        self.assertEqual(faster['warehouse_visuals'],'simplified_decor')
        visual_only=json.loads(subprocess.check_output(command+['--v2-performance','--physics-step-ms','1'],text=True))
        self.assertEqual(visual_only['physics_step_ms'],1)
        self.assertEqual(visual_only['active_speed_settings'],original['active_speed_settings'])
        self.assertNotIn('physics_step_ms',original)
        invalid=subprocess.run([sys.executable,str(ROOT/'auto_pick_and_place.py'),'--web','--v2-performance','--plan-only'],capture_output=True)
        self.assertNotEqual(invalid.returncode,0)


if __name__=='__main__':
    main()
