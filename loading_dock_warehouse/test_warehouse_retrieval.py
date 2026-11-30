"""Offline integration tests for the approved Store/Retrieve dispatch pilot."""
from pathlib import Path
import json
import math
import subprocess
import sys
import tempfile
from types import SimpleNamespace as NS
from unittest import TestCase, main
from unittest.mock import patch
import xml.etree.ElementTree as ET

import warehouse_map
from warehouse_docking import grid_clear, turn_samples, travel_samples
from build_forklift_v2_nav_test import ROOT, build_warehouse
from warehouse_retrieval import retrieval_layout, dispatch_supported, write_activation_models, activate_stock
from warehouse_v2_integration import v2_layout
from warehouse_web import Dashboard


def grid_message():
    return NS(header=NS(frame_id=''), info=NS(resolution=0., width=0, height=0,
              origin=NS(position=NS(x=0.,y=0.,z=0.),orientation=NS(x=0.,y=0.,z=0.,w=1.))),data=[])


class RetrievalTests(TestCase):
    def setUp(self):
        self.base = json.loads((ROOT/'world_layout.json').read_text(encoding='utf-8'))
        self.layout = retrieval_layout(v2_layout(self.base))

    def test_48_stock_slots_are_parked_collidable_and_have_no_old_cartons(self):
        original = ET.parse(ROOT/'warehouse_world.sdf').find('world')
        with tempfile.TemporaryDirectory() as d:
            generated = ET.parse(build_warehouse(Path(d)/'retrieval.sdf',self.layout)).find('world')
        stock = self.layout['shelf_stock']
        self.assertEqual(len(stock),48)
        self.assertEqual(len({load['pallet_model'] for load in stock}),48)
        self.assertEqual(len({load['box_model'] for load in stock}),48)
        for load in stock:
            x,y=load['position_xy_m'];h=load['height']
            item=generated.find(f"model[@name='{load['pallet_model']}']")
            self.assertEqual(item.findtext('static'),'true')
            self.assertEqual(len(item.findall('link/collision')),1)
            self.assertFalse(item.findall('joint'))
            self.assertFalse(item.findall('plugin'))
            self.assertIsNone(generated.find(f"model[@name='{load['box_model']}']"))
            self.assertTrue(item.findall("link/visual[@name='carton_cardboard']"))
            a,b,c=map(float,item.findtext('pose').split()[:3])
            self.assertAlmostEqual(a,x-.025)
            self.assertAlmostEqual(b,y)
            self.assertAlmostEqual(c,h+.002)
        for name in {load['rack'] for load in stock}:
            old=original.find(f"model[@name='{name}']/link")
            new=generated.find(f"model[@name='{name}']/link")
            count=sum(load['rack']==name for load in stock)
            self.assertEqual(len(old.findall('collision'))-len(new.findall('collision')),count)
            self.assertEqual(len(new.findall('collision')),8)
            self.assertEqual(len(old.findall('visual'))-len(new.findall('visual')),3*count)
        marking=generated.find("model[@name='dispatch_bay_markings']")
        self.assertIsNotNone(marking)
        self.assertFalse(marking.findall('.//collision'))
        self.assertEqual(len(self.layout['pickup_stations']),6)
        self.assertNotIn('dispatch_bays',self.base)

    def test_activation_uses_same_geometry_and_pose_without_duplicate_models(self):
        load=self.layout['shelf_stock'][0]
        names=[load['pallet_model'],load['box_model']]
        with tempfile.TemporaryDirectory() as d:
            directory=Path(d)
            world=ET.parse(build_warehouse(directory/'retrieval.sdf',self.layout)).find('world')
            paths=write_activation_models(load,ROOT/'robot_assets.sdf',directory)
            self.assertEqual(list(paths),names)
            parked=world.find(f"model[@name='{names[0]}']")
            active_models=[]
            for name,path in paths.items():
                active=ET.parse(path).find('model')
                active_models.append(active)
                self.assertEqual(active.get('name'),name)
                self.assertEqual(active.findtext('static'),'false')
                self.assertEqual(active.findtext('plugin/topic'),'/trial/'+name+'/pose')
            self.assertEqual(active_models[0].findtext('pose'),parked.findtext('pose'))
            self.assertEqual(sum(len(m.findall('link/collision')) for m in active_models),6)
            self.assertEqual(len(parked.findall('link/visual')),sum(len(m.findall('link/visual')) for m in active_models))
            for index,active in enumerate(active_models):
                origin=list(map(float,active.findtext('pose').split()[:3]))
                parked_origin=list(map(float,parked.findtext('pose').split()[:3]))
                for visual in active.findall('link/visual'):
                    name=('carton_' if index else '')+visual.get('name')
                    preview=parked.find(f"link/visual[@name='{name}']")
                    a=list(map(float,visual.findtext('pose').split()[:3]))
                    b=list(map(float,preview.findtext('pose').split()[:3]))
                    for p,q in zip((x+y for x,y in zip(origin,a)),(x+y for x,y in zip(parked_origin,b))):
                        self.assertAlmostEqual(p,q)
            calls=[]
            activate_stock(load,ROOT/'robot_assets.sdf',directory,lambda dt:calls.append(('advance',dt)),
                           service=lambda op,typ,req:calls.append((op,typ,req)))
            self.assertEqual([x[0] for x in calls],['remove','advance','create','create','advance'])
            self.assertIn(names[0],calls[0][2]);self.assertIn(names[1],calls[3][2])
            self.assertIn('allow_renaming: false',calls[2][2])
            def failed(op,typ,req):
                raise RuntimeError('Service failed')
            with self.assertRaisesRegex(RuntimeError,'Service failed'):
                activate_stock(load,ROOT/'robot_assets.sdf',directory,lambda dt:self.fail('Unexpected activation'),service=failed)

    def test_inventory_store_retrieve_and_dispatch_reservations(self):
        dash=Dashboard(self.layout)
        dash.update('ready','Ready')
        job=dict(mode='retrieve',rack='wall_rack_0',level=1,slot=1,dispatch='D1')
        def slot(level,index):
            return next(s for s in dash.state()['slots'] if s['rack']=='wall_rack_0' and s['level']==level and s['slot']==index)
        self.assertTrue(slot(1,1)['retrievable'])
        self.assertFalse(slot(1,2)['retrievable'])
        with self.assertRaises(ValueError):
            dash.submit(dict(job,slot=2))
        dash.submit(job)
        with self.assertRaises(RuntimeError):
            dash.submit(job)
        self.assertEqual(dash.take_job(),job)
        self.assertTrue(slot(1,1)['occupied'])
        dash.mark_dispatched(job)
        dash.update('complete','Parked')
        self.assertTrue(slot(1,1)['available'])
        self.assertFalse(slot(1,1)['retrievable'])
        self.assertFalse(dash.state()['dispatch_bays'][0]['available'])
        with self.assertRaises(ValueError):
            dash.submit(dict(job,level=3))
        store=dict(station=3,rack='wall_rack_0',level=1,slot=1)
        dash.submit(store);dash.take_job();dash.mark_placed(store);dash.update('complete','Parked')
        self.assertTrue(slot(1,1)['retrievable'])
        self.assertEqual(dash.stored_loads['wall_rack_0',1,1]['pallet_model'],dash.stations[3]['pallet_model'])
        dash.submit(dict(job,dispatch='D2'));dash.take_job();dash.mark_dispatched(dict(job,dispatch='D2'))
        self.assertFalse(dash.state()['dispatch_bays'][1]['available'])
        self.assertFalse(next(s for s in dash.state()['stations'] if s['id']==3)['available'])

    def test_dispatch_clearance_and_relocated_load_blocks_new_position(self):
        with tempfile.TemporaryDirectory() as d:
            path=build_warehouse(Path(d)/'retrieval.sdf',self.layout)
            with patch.object(warehouse_map,'OccupancyGrid',grid_message,create=True):
                grid=warehouse_map.build_navigation_occupancy_grid(path)
                footprint=(-.68,1.88,.64)
                for bay in self.layout['dispatch_bays']:
                    x,y=bay['position_xy_m']; approach=(x-2.5,y,0.)
                    self.assertTrue(grid_clear(grid,turn_samples((*approach[:2],math.pi/2),0),footprint))
                    self.assertTrue(grid_clear(grid,travel_samples(approach,(x-1.18,y),0.),footprint))
                load=self.layout['shelf_stock'][0]
                p,b=load['pallet_model'],load['box_model']
                nx,ny=self.layout['dispatch_bays'][0]['position_xy_m']
                updated=warehouse_map.build_navigation_occupancy_grid(path,relocated_models={p:(nx,ny,.002,0.),b:(nx,ny,.343,0.)})
                self.assertTrue(grid_clear(grid,[(nx,ny,0.)],(-.40,.40,.30)))
                self.assertFalse(grid_clear(updated,[(nx,ny,0.)],(-.40,.40,.30)))
                self.assertTrue(grid_clear(updated,[(nx-2.5,ny,0.)],(-.65,1.60,.55)))

    def test_original_dashboard_and_cli_remain_opt_in(self):
        old=Dashboard(v2_layout(self.base))
        old.update('ready','Ready')
        self.assertFalse(old.state()['retrieval_enabled'])
        with self.assertRaises(ValueError):
            old.submit(dict(mode='retrieve',rack='wall_rack_0',level=1,slot=1,dispatch='D1'))
        cmd=[sys.executable,str(ROOT/'auto_pick_and_place.py'),'--plan-only']
        self.assertNotEqual(subprocess.run(cmd+['--web','--retrieval'],capture_output=True).returncode,0)
        plan=json.loads(subprocess.run(cmd+['--forklift','v2','--web','--retrieval','--v2-fast-cruise'],capture_output=True,text=True,check=True).stdout)
        self.assertEqual(plan['shelf_load_count'],48)
        self.assertEqual(plan['shelf_physics'],'on_demand')
        self.assertEqual(plan['parked_stock_geometry'],'single_static_envelope')
        self.assertEqual(plan['active_speed_settings']['nav2_empty_cruise_mps'],.88)
        self.assertEqual(plan['active_speed_settings']['nav2_loaded_cruise_mps'],.60)

    def test_dispatch_requires_floor_support_and_centered_load(self):
        q=(0.,0.,0.,1.); p=(-8.,-8.,.07,q); b=(-8.,-8.,.34,q)
        ext=lambda q, size: tuple(v/2 for v in size)
        supported=lambda p,b: abs(b[0]-p[0]) < .1 and abs(b[1]-p[1])<.1
        self.assertTrue(dispatch_supported(p,b,(-8.,-8.),ext,supported))
        self.assertFalse(dispatch_supported((-8.,-8.,.20,q),b,(-8.,-8.),ext,supported))
        self.assertFalse(dispatch_supported((-7.8,-8.,.07,q),b,(-8.,-8.),ext,supported))


if __name__ == '__main__':
    main()
