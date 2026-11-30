"""V2 retrieval scene and inventory definitions (simulation only)."""
from copy import deepcopy
import math
import json
import re
import subprocess
from pathlib import Path
import xml.etree.ElementTree as ET

from build_forklift_v2_preview import box, model, BLUE

DISPATCH_BAYS = tuple({'id': f'D{i}', 'position_xy_m': [x, -8.], 'size_m': [2., 1.65]}
                      for i, x in enumerate((-8., -3., 2.), 1))


def shelf_stock(layout):
    """Stable identity for each initially occupied slot; all use tested load geometry."""
    stock = []
    for bay in layout['rack_bays']:
        level = layout['rack_levels_m'].index(bay['surface_height_m'])+1
        for slot in bay['occupied_slots']:
            suffix = f'{bay["rack"]}_l{level}_s{slot+1}'
            stock.append(dict(rack=bay['rack'], level=level, slot=slot+1,
                              height=bay['surface_height_m'], position_xy_m=bay['slot_centres_xy_m'][slot],
                              pallet_model='pallet_shelf_'+suffix, box_model='test_box_shelf_'+suffix,
                              initial_stock=True))
    return stock


def retrieval_layout(layout):
    result = deepcopy(layout)
    result['shelf_stock'] = shelf_stock(result)
    result['dispatch_bays'] = deepcopy(list(DISPATCH_BAYS))
    return result


def _remove_decorative_carton(rack, x, y, height):
    """Remove exactly the old carton and its tape/label; never rack structure."""
    link = rack.find('link')
    rx, ry = map(float, rack.findtext('pose').split()[:2])
    visuals = link.findall('visual')
    matches = []
    for i, v in enumerate(visuals):
        pose = list(map(float, v.findtext('pose').split()[:3]))
        if (v.findtext('geometry/box/size') == '0.65 0.62 0.5'
                and math.isclose(pose[0], x-rx, abs_tol=1e-6)
                and math.isclose(pose[1], y-ry, abs_tol=1e-6)
                and math.isclose(pose[2], height+.25, abs_tol=1e-6)):
            matches.append(i)
    if len(matches) != 1:
        raise ValueError(f'Expected one decorative carton at {rack.get("name")} {x,y,height}.')
    i = matches[0]
    carton, tape, label = visuals[i:i+3]
    if tuple(float(f) for f in tape.findtext('geometry/box/size').split()) != (.055, .622, .002) or tuple(float(f) for f in label.findtext('geometry/box/size').split()) != (.12, .002, .075):
        raise ValueError('Unexpected decorative carton trim geometry.')
    collision = link.find(f"collision[@name='{carton.get('name')}_collision']")
    if collision is None:
        raise ValueError('Missing corresponding decorative carton collision.')
    link.remove(collision)
    for visual in (carton, tape, label):
        link.remove(visual)


def shelf_models(load, assets, *, parked):
    """Same geometry/pose in both states; only the selected pair becomes dynamic."""
    x,y=load['position_xy_m']; h=load['height']
    for template,key,z in (('pallet','pallet_model',.002),('test_box','box_model',.343)):
        item=deepcopy(assets.find(f"model[@name='{template}']"))
        item.set('name',load[key])
        item.find('pose').text=f'{x-.025} {y} {h+z} 0 0 0'
        static=item.find('static')
        if static is None:
            static=ET.SubElement(item,'static')
        static.text='true' if parked else 'false'
        if not parked:
            from build_forklift_v2_lift_test import add_pose_publisher
            add_pose_publisher(item,'/trial/'+load[key]+'/pose')
        yield item


def parked_stock_model(load, assets):
    """One collidable static assembly per stored load, with unchanged visuals.

    The pallet model name is the logical stock identity used by the map.
    A single conservative collision envelope replaces the six separate
    pallet/carton collisions only while the stock is parked. The full
    collision geometry is restored when the pair is activated.
    """
    pallet, carton = shelf_models(load, assets, parked=True)
    link = pallet.find('link')
    # Keep the actual tested pallet appearance, and add the identical
    # carton visuals at their original model-relative height.
    z_offset = float(carton.findtext('pose').split()[2])-float(pallet.findtext('pose').split()[2])
    for visual in carton.findall('link/visual'):
        item = deepcopy(visual)
        item.set('name','carton_'+item.get('name'))
        pose = item.find('pose')
        values = list(map(float,pose.text.split()))
        values[2] += z_offset
        pose.text = ' '.join(map(str,values))
        link.append(item)
    for collision in link.findall('collision'):
        link.remove(collision)
    height = z_offset+.20  # carton top relative to pallet origin
    collision = ET.SubElement(link,'collision',name='parked_stock_envelope')
    ET.SubElement(collision,'pose').text=f'0 0 {height/2} 0 0 0'
    geometry = ET.SubElement(collision,'geometry')
    ET.SubElement(ET.SubElement(geometry,'box'),'size').text=f'0.8 0.6 {height}'
    return pallet


def write_activation_models(load, assets_path, directory):
    assets=ET.parse(assets_path).getroot()
    paths={}
    for item in shelf_models(load,assets,parked=False):
        sdf=ET.Element('sdf',version=assets.get('version','1.9'))
        sdf.append(item)
        path=Path(directory)/f'{item.get("name")}_active.sdf'
        ET.ElementTree(sdf).write(path,encoding='utf-8',xml_declaration=True)
        paths[item.get('name')]=path
    return paths


def world_service(operation, request_type, request):
    """Request an entity change in the local simulation, and fail closed on error."""
    cmd=['gz','service','-s','/world/loading_dock_warehouse/'+operation,
         '--reqtype',request_type,'--reptype','gz.msgs.Boolean','--timeout','5000','--req',request]
    try:
        result=subprocess.run(cmd,capture_output=True,text=True,timeout=9,check=False)
    except (OSError,subprocess.TimeoutExpired) as exc:
        raise RuntimeError(f'Gazebo {operation} service unavailable; shelf activation stopped.') from exc
    if result.returncode or not re.search(r'\bdata:\s*true\b',result.stdout):
        raise RuntimeError(f'Gazebo {operation} rejected shelf activation; inspect the simulation. {result.stderr.strip()}')


def activate_stock(load, assets_path, directory, advance, *, service=world_service):
    """Swap one parked assembly for its original two dynamic models.

    The old assembly must be removed before either dynamic one is created.
    The caller holds the robot stopped and validates fresh dynamic pose
    feedback and support before attempting retrieval. Never run during travel.
    """
    if not load.get('initial_stock'):
        raise ValueError('Only original parked shelf stock needs activation.')
    paths=write_activation_models(load,assets_path,directory)
    service('remove','gz.msgs.Entity',f'name: {json.dumps(load["pallet_model"])} type: MODEL')
    advance(.10)
    for name,path in paths.items():
        service('create','gz.msgs.EntityFactory',
                f'sdf_filename: {json.dumps(str(path))} name: {json.dumps(name)} allow_renaming: false')
    advance(.50)


def install_retrieval_scene(world, layout, assets_path):
    assets = ET.parse(assets_path).getroot()
    for load in layout['shelf_stock']:
        x, y = load['position_xy_m']
        h = load['height']
        rack = world.find(f"model[@name='{load['rack']}']")
        _remove_decorative_carton(rack, x, y, h)
        world.append(parked_stock_model(load,assets))
    markings = model(world, 'dispatch_bay_markings')
    for bay in layout['dispatch_bays']:
        x, y = bay['position_xy_m']
        w, h = bay['size_m']
        name = bay['id']
        for suffix, px, py, sx, sy in (('north',x,y+h/2,w,.055), ('south',x,y-h/2,w,.055),
                                       ('east',x+w/2,y,.055,h), ('west',x-w/2,y,.055,h)):
            box(markings, name+'_'+suffix, (px,py,.007), (sx,sy,.005), BLUE)
        # Floor-painted D and number, no mesh dependencies or collisions.
        glyphs = {'D': ('110','101','101','101','110'), '1': ('010','110','010','010','111'),
                  '2': ('110','001','010','100','111'), '3': ('110','001','010','001','110')}
        for col, letter in enumerate(name):
            for row, cells in enumerate(glyphs[letter]):
                for bit, filled in enumerate(cells):
                    if filled == '1':
                        box(markings, f'{name}_label_{col}_{row}_{bit}',
                            (x-.85+(4-row)*.075,y-.25+(col*4+bit)*.075,.008),(.071,.071,.005),BLUE)


def dispatch_supported(pallet, carton, point, half_extents, box_on_pallet):
    x, y, z, q = pallet
    hx, hy, hz = half_extents(q, (.8,.6,.14))
    return (abs(x-point[0]) <= .10 and abs(y-point[1]) <= .08
            and abs(z-hz) < .025 and hx < .46 and hy < .36
            and box_on_pallet(pallet, carton))
