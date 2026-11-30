"""Generate a static, visual-only Gazebo Harmonic preview of Forklift V2.

Does not replace the working warehouse world or any operational robot assets.
The two poses are independent display models, not a validated lift mechanism.
"""
from copy import deepcopy
from pathlib import Path
import math
import xml.etree.ElementTree as ET


ROOT = Path(__file__).resolve().parent
OUTPUT = ROOT / 'forklift_v2_preview.sdf'
YELLOW = (.98, .63, .045)
SLATE = (.20, .27, .36)
CHARCOAL = (.105, .12, .14)
BLACK = (.055, .06, .065)
STEEL = (.26, .29, .32)
SILVER = (.48, .52, .55)
WOOD = (.58, .38, .19)
CARTON = (.70, .48, .27)
GREEN = (.22, .44, .26)
WHITE = (.88, .94, 1.)
BLUE = (.04, .55, .92)


def vec(values):
    return ' '.join(f'{v:.5g}' for v in values)


def text(parent, name, value):
    entry = ET.SubElement(parent, name)
    entry.text = str(value)
    return entry


def model(world, name, pose=(0, 0, 0, 0, 0, 0)):
    item = ET.SubElement(world, 'model', name=name)
    text(item, 'static', 'true')
    text(item, 'pose', vec(pose))
    return ET.SubElement(item, 'link', name='display')


def shape(link, name, pose, color, kind, dimensions, *, glow=False):
    visual = ET.SubElement(link, 'visual', name=name)
    text(visual, 'pose', vec(pose))
    geometry = ET.SubElement(ET.SubElement(visual, 'geometry'), kind)
    for key, value in dimensions.items():
        text(geometry, key, vec(value) if isinstance(value, tuple) else value)
    material = ET.SubElement(visual, 'material')
    rgba = vec((*color, 1))
    text(material, 'ambient', rgba)
    text(material, 'diffuse', rgba)
    text(material, 'specular', '.12 .12 .12 1')
    if glow:
        text(material, 'emissive', vec((*color, 1)))
    return visual


def box(link, name, xyz, size, color, *, rotation=(0, 0, 0), glow=False):
    return shape(link, name, (*xyz, *rotation), color, 'box', {'size': size}, glow=glow)


def cylinder(link, name, xyz, radius, length, color, *, rotation=(0, 0, 0), glow=False):
    return shape(link, name, (*xyz, *rotation), color, 'cylinder',
                 {'radius': radius, 'length': length}, glow=glow)


def forklift(world, name, x, y, yaw, fork_top, extension):
    link = model(world, name, (x, y, 0, 0, 0, yaw))
    # Low-poly industrial styling: no texture assets or renderer-specific meshes.
    box(link, 'lower_chassis', (-.04, 0, .38), (1.23, .82, .36), SLATE)
    box(link, 'underbody', (-.04, 0, .24), (1.06, .65, .14), CHARCOAL)
    box(link, 'rear_counterweight', (-.55, 0, .59), (.31, .88, .47), CHARCOAL)
    box(link, 'yellow_motor_housing', (-.18, 0, .75), (.91, .84, .31), YELLOW)
    box(link, 'sloped_front_cover', (.24, 0, .82), (.35, .80, .18), YELLOW,
        rotation=(0, .25, 0))
    box(link, 'upper_housing', (-.26, 0, .94), (.52, .72, .11), YELLOW)
    box(link, 'lidar_mount', (-.30, 0, 1.04), (.27, .28, .08), CHARCOAL)
    cylinder(link, 'rear_lidar_body', (-.30, 0, 1.13), .10, .12, BLACK)
    cylinder(link, 'rear_lidar_scan_band', (-.30, 0, 1.16), .103, .025, BLUE, glow=True)
    cylinder(link, 'rear_lidar_cap', (-.30, 0, 1.20), .09, .025, CHARCOAL)
    for side, sy in (('left', -1), ('right', 1)):
        box(link, f'{side}_side_access_panel', (-.05, sy*.42, .50), (.63, .026, .24), SLATE)
        box(link, f'{side}_yellow_trim', (-.10, sy*.434, .67), (.63, .022, .075), YELLOW)
        box(link, f'{side}_front_lamp', (.46, sy*.33, .56), (.035, .16, .055), WHITE, glow=True)
        box(link, f'{side}_rear_lamp', (-.713, sy*.30, .78), (.02, .18, .05), (.9, .12, .05), glow=True)
        for end, wx in (('front', .43), ('rear', -.43)):
            wheel_y = sy*.44
            cylinder(link, f'{end}_{side}_tire', (wx, wheel_y, .235), .235, .16, BLACK,
                     rotation=(math.pi/2, 0, 0))
            cylinder(link, f'{end}_{side}_hub', (wx, wheel_y+sy*.086, .235), .13, .025, STEEL,
                     rotation=(math.pi/2, 0, 0))
            cylinder(link, f'{end}_{side}_axle_cap', (wx, wheel_y+sy*.101, .235), .055, .015, SILVER,
                     rotation=(math.pi/2, 0, 0))

    # Three overlapping visual rail stages. These deliberately have no joints
    # or controllers: the render compares two static configurations.
    for side, sy in (('left', -1), ('right', 1)):
        box(link, f'fixed_{side}_rail', (.52, sy*.29, 1.18), (.10, .10, 1.72), CHARCOAL)
        box(link, f'middle_{side}_rail', (.59, sy*.235, 1.15+extension*.52),
            (.075, .075, 1.55), STEEL)
        box(link, f'inner_{side}_rail', (.66, sy*.18, 1.15+extension),
            (.06, .06, 1.50), SILVER)
        box(link, f'{side}_fork_back', (.76, sy*.20, fork_top+.19), (.08, .10, .42), CHARCOAL)
        box(link, f'{side}_fork_tine', (1.22, sy*.20, fork_top-.025), (1.02, .10, .05), STEEL)
        box(link, f'{side}_fork_tip', (1.70, sy*.20, fork_top-.024), (.08, .10, .048), YELLOW)
    box(link, 'fixed_mast_top', (.52, 0, 1.99), (.13, .70, .12), CHARCOAL)
    box(link, 'fixed_mast_bottom', (.52, 0, .37), (.13, .70, .12), CHARCOAL)
    box(link, 'middle_crossbar', (.59, 0, 1.90+extension*.52), (.09, .55, .10), STEEL)
    box(link, 'inner_crossbar', (.66, 0, 1.88+extension), (.08, .42, .09), SILVER)
    box(link, 'moving_carriage', (.73, 0, fork_top+.31), (.12, .72, .20), CHARCOAL)
    box(link, 'load_backrest_top', (.75, 0, fork_top+.56), (.07, .72, .07), CHARCOAL)
    for i, by in enumerate((-.31, -.15, 0., .15, .31)):
        box(link, f'backrest_bar_{i}', (.75, by, fork_top+.43), (.055, .045, .25), CHARCOAL)
    box(link, 'driving_camera', (.61, -.34, 1.84), (.11, .10, .075), BLACK)
    cylinder(link, 'driving_camera_lens', (.67, -.34, 1.84), .028, .025, BLUE,
             rotation=(0, math.pi/2, 0))
    box(link, 'moving_fork_camera', (.81, 0, fork_top+.25), (.09, .12, .08), BLACK)
    cylinder(link, 'fork_camera_lens', (.865, 0, fork_top+.25), .025, .025, BLUE,
             rotation=(0, math.pi/2, 0))
    return link


def pallet(link, prefix, x, y, z, *, load=True):
    for i, dy in enumerate((-.235, 0., .235)):
        box(link, f'{prefix}_skid_{i}', (x, y+dy, z+.035), (.78, .085, .07), WOOD)
    for i, dx in enumerate((-.32, -.16, 0, .16, .32)):
        box(link, f'{prefix}_deck_{i}', (x+dx, y, z+.085), (.13, .58, .03), WOOD)
    if load:
        box(link, f'{prefix}_carton', (x, y, z+.31), (.63, .49, .41), CARTON)
        box(link, f'{prefix}_tape', (x, y, z+.517), (.63, .065, .004), (.73, .64, .43))


def rack(world, x, y):
    link = model(world, 'four_level_display_rack', (x, y, 0, 0, 0, 0))
    for i, xx in enumerate((-.44, .44)):
        for j, yy in enumerate((-1.15, 1.15)):
            box(link, f'post_{i}_{j}', (xx, yy, 1.55), (.065, .065, 3.10), SLATE)
    for i, level in enumerate((.50, 1.20, 1.90, 2.60), 1):
        box(link, f'level_{i}_deck', (0, 0, level-.025), (.95, 2.40, .05), GREEN)
        for j, yy in enumerate((-.78, .78)):
            pallet(link, f'level_{i}_stock_{j}', 0, yy, level)


def build():
    sdf = ET.Element('sdf', version='1.9')
    world = ET.SubElement(sdf, 'world', name='forklift_v2_preview')
    text(world, 'gravity', '0 0 -9.81')
    for file, name in (
        ('gz-sim-physics-system', 'gz::sim::systems::Physics'),
        ('gz-sim-user-commands-system', 'gz::sim::systems::UserCommands'),
        ('gz-sim-scene-broadcaster-system', 'gz::sim::systems::SceneBroadcaster'),
    ):
        ET.SubElement(world, 'plugin', filename=file, name=name)
    scene = ET.SubElement(world, 'scene')
    text(scene, 'ambient', '.63 .65 .68 1')
    text(scene, 'background', '.69 .75 .81 1')
    text(scene, 'shadows', 'true')
    light = ET.SubElement(world, 'light', name='preview_sun', type='directional')
    text(light, 'pose', '-5 -6 8 0 0 0')
    text(light, 'direction', '.45 .55 -1')
    text(light, 'diffuse', '.8 .79 .74 1')
    text(light, 'specular', '.2 .2 .2 1')
    text(light, 'cast_shadows', 'true')

    floor = model(world, 'preview_floor')
    box(floor, 'concrete', (0, 0, -.10), (13, 11, .20), (.48, .50, .52))
    for i, x in enumerate((-3.0, -2., -1., 0., 1., 2., 3.)):
        box(floor, f'grid_x_{i}', (x, 0, .003), (.016, 8, .005), (.55, .57, .59))
    for i, y in enumerate((-4., -3., -2., -1., 0., 1., 2., 3., 4.)):
        box(floor, f'grid_y_{i}', (0, y, .003), (8, .016, .005), (.55, .57, .59))
    for y in (-3.0, .1, 3.2):
        box(floor, f'lane_marking_{str(y).replace(".", "_").replace("-", "m")}',
            (-.25, y, .008), (5.5, .055, .012), YELLOW)

    forklift(world, 'v2_travel_configuration', -.60, -1.45, -.65, .12, 0.)
    raised = forklift(world, 'v2_level_4_configuration', .0, 1.75, 0., 2.66, 1.35)
    # The pallet rests on the fork top just above the 2.60 m shelf deck.
    pallet(raised, 'retrieval_preview', 1.40, 0, 2.66)
    rack(world, 1.90, 1.75)

    original_gui = ET.parse(ROOT / 'warehouse_world.sdf').find('world/gui')
    gui = ET.SubElement(world, 'gui', fullscreen='false')
    for name in ('MinimalScene', 'GzSceneManager', 'InteractiveViewControl', 'CameraTracking',
                 'EntityContextMenuPlugin', 'EntityTree', 'ComponentInspector', 'Screenshot'):
        source = original_gui.find(f"plugin[@filename='{name}']")
        if source is not None:
            plugin = deepcopy(source)
            if name == 'MinimalScene':
                plugin.find('camera_pose').text = '5.3 -7.2 3.8 0 .285 2.17'
                plugin.find('ambient_light').text = '.63 .65 .68'
                plugin.find('background_color').text = '.69 .75 .81'
            elif name == 'Screenshot':
                anchors = plugin.find('gz-gui/anchors')
                if anchors is not None:
                    anchors.set('target', '3D View')
                    for line in anchors.findall('line'):
                        line.set('target', line.get('own'))
            gui.append(plugin)

    ET.indent(sdf, space='  ')
    ET.ElementTree(sdf).write(OUTPUT, encoding='utf-8', xml_declaration=True)
    print(f'Created {OUTPUT.name} (static Gazebo visual preview)')


if __name__ == '__main__':
    build()
