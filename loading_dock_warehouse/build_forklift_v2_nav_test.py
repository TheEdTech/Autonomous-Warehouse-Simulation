"""Build the isolated V2 sensor/navigation arena, not the production warehouse."""
from pathlib import Path
import math
import xml.etree.ElementTree as ET

from build_forklift_v2_preview import box, model, text, SLATE, YELLOW, GREEN
from build_forklift_v2_lift_test import make_robot, collision_from_visual
from warehouse_sensors import add_forklift_sensors, LIDAR_FRAME


ROOT = Path(__file__).resolve().parent
NAV_WORLD = ROOT / 'forklift_v2_nav_test.sdf'
V2_LIDAR_POSITION = (-.30, 0., 1.02)
V2_START = (0., 0., 0.)
V2_GOAL = (7.5, 0., 0.)
# Broad southern corridor for the return, avoiding the shortcut that
# previously stalled beside the central obstruction.
V2_RETURN_WAYPOINTS = ((8.2, -2.5, math.pi), (.9, -2.5, math.pi), V2_START)
V2_SELF_VISIBILITY = 0x100
FLOOR_SIZE = (22., 14., .20)


def mast_retracted(mast, carriage):
    """Only allow aisle travel with fresh, effectively retracted mast joints."""
    return (mast is not None and carriage is not None
            and math.isfinite(mast) and math.isfinite(carriage)
            and -.035 <= mast <= .025 and -.035 <= carriage <= .15
            and mast+carriage <= .15)


def build(destination=NAV_WORLD):
    sdf = ET.parse(ROOT/'forklift_v2_preview.sdf')
    world = sdf.find('world')
    # The established launcher uses this world name for its clock/bridge.
    # Each run still gets its own Gazebo partition and ROS domain.
    world.set('name', 'loading_dock_warehouse')
    for item in world.findall('model'):
        world.remove(item)
    physics = ET.Element('physics', name='default', type='ignored')
    text(physics, 'max_step_size', '.001')
    text(physics, 'real_time_factor', '1')
    world.insert(0, physics)
    floor = model(world, 'floor')
    collision_from_visual(floor, box(floor, 'concrete', (0, 0, -.10),
                                    FLOOR_SIZE, (.48, .50, .52)))
    for i, x in enumerate(range(-10, 11)):
        box(floor, f'grid_x_{i}', (x, 0, .003), (.014, 13., .005), (.55, .56, .58))
    for i, y in enumerate(range(-6, 7)):
        box(floor, f'grid_y_{i}', (0, y, .003), (21., .014, .005), (.55, .56, .58))
    for name, x, color in (('start', V2_START[0], GREEN), ('goal', V2_GOAL[0], YELLOW)):
        box(floor, name+'_zone', (x, 0., .008), (1.4, 1.2, .012), color)
    # Closed rectangular room plus a central blocking obstacle and two
    # offset reference obstructions, leaving broad alternative aisles.
    obstacles = (
        ('west_wall', -10.8, 0., (.22, 13.6, 2.2)),
        ('east_wall', 10.8, 0., (.22, 13.6, 2.2)),
        ('south_wall', 0., -6.8, (21.6, .22, 2.2)),
        ('north_wall', 0., 6.8, (21.6, .22, 2.2)),
        ('central_obstacle', 3.8, 0., (.95, 1.30, 1.30)),
        ('north_reference_obstacle', -.8, 4.0, (1.2, 1.2, 1.30)),
        ('south_reference_obstacle', 6.0, -4.5, (1.3, 1.0, 1.30)),
    )
    for name, x, y, size in obstacles:
        link = model(world, name, (x, y, 0., 0., 0., 0.))
        collision_from_visual(link, box(link, 'solid', (0, 0, size[2]/2),
                                        size, SLATE if 'wall' in name else YELLOW))

    install_v2_robot(world)
    world.find("gui/plugin[@filename='MinimalScene']/camera_pose").text = '9 -12 9 0 .46 2.04'
    ET.indent(sdf, space='  ')
    sdf.write(destination, encoding='utf-8', xml_declaration=True)
    return destination


def install_v2_robot(world):
    """Install the tested V2 robot with the warehouse topic contract."""
    original = world.find("model[@name='warehouse_forklift']")
    initial_pose = original.findtext('pose', '0 0 0 0 0 0') if original is not None else '0 0 0 0 0 0'
    if original is not None:
        world.remove(original)
    for renderer in world.findall("plugin[@name='gz::sim::systems::Sensors']"):
        world.remove(renderer)
    robot = make_robot()
    robot.set('name', 'warehouse_forklift')
    text(robot, 'pose', initial_pose)
    for plugin in robot.findall('plugin'):
        if plugin.get('filename') == 'gz-sim-pose-publisher-system':
            # prepare_world() installs the normal /trial pose feedback.
            robot.remove(plugin)
            continue
        for entry in plugin.iter():
            if entry.text and entry.text.startswith('/forklift_v2/'):
                entry.text = entry.text.replace('/forklift_v2/', '/forklift/', 1)
        topic = plugin.find('topic')
        if topic is not None and topic.text == '/forklift/carriage_cmd':
            topic.text = '/forklift/lift_cmd'
    base = robot.find("link[@name='base_link']")
    world.append(robot)
    add_forklift_sensors(world)
    # Retain V2's compact charcoal housing and cyan ring from the mechanical
    # tests. Remove only the V1-style pedestal visuals added by the shared
    # sensor installer; the real GPU LiDAR and its calibrated TF stay intact.
    for name in ('rear_lidar_mount', 'rear_lidar_head'):
        base.remove(base.find(f"visual[@name='{name}']"))
    lidar = base.find(f"sensor[@name='{LIDAR_FRAME}']")
    lidar.find('pose').text = ' '.join(map(str, (*V2_LIDAR_POSITION, 0., 0., 0.)))
    # GPU LiDAR should see the environment rather than V2's own mast,
    # carriage and sensor housings. The mask affects LiDAR only; camera
    # visibility (default all bits), physical collisions and every
    # environmental obstacle remain unchanged.
    for visual in robot.findall('link/visual'):
        flag = visual.find('visibility_flags')
        if flag is None:
            flag = ET.SubElement(visual, 'visibility_flags')
        flag.text = str(V2_SELF_VISIBILITY)
    mask = lidar.find('lidar/visibility_mask')
    if mask is None:
        mask = ET.SubElement(lidar.find('lidar'), 'visibility_mask')
    mask.text = str(0xFFFFFFFF & ~V2_SELF_VISIBILITY)
    return robot


def build_warehouse(destination, retrieval=None, performance=False, physics_step_ms=2):
    """Create an independent V2 copy of the existing full warehouse."""
    sdf = ET.parse(ROOT/'warehouse_world.sdf')
    world = sdf.find('world')
    install_v2_robot(world)
    if retrieval is not None:
        from warehouse_retrieval import install_retrieval_scene
        install_retrieval_scene(world, retrieval, ROOT/'robot_assets.sdf')
    if performance:
        from warehouse_performance import set_physics_step, simplify_warehouse_visuals
        set_physics_step(world, physics_step_ms)
        stats = simplify_warehouse_visuals(world)
        print(f'V2 PERFORMANCE | Visuals {stats["visuals_before"]} -> {stats["visuals_after"]}; '
              f'{stats["collision_shapes"]} collision shapes unchanged; {physics_step_ms} ms physics step.', flush=True)
    # The runtime copy lives in a temporary directory; resolve the original
    # warehouse label mesh before prepare_world() processes it.
    for uri in world.findall('.//geometry/mesh/uri'):
        if uri.text and '://' not in uri.text and not Path(uri.text).is_absolute():
            uri.text = str((ROOT/uri.text).resolve())
    ET.indent(sdf, space='  ')
    sdf.write(destination, encoding='utf-8', xml_declaration=True)
    return destination


if __name__ == '__main__':
    print('Created', build())
