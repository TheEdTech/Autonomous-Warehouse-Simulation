"""Build a separate, functional but unvalidated V2 mechanical lift test world."""
from copy import deepcopy
from pathlib import Path
import math
import xml.etree.ElementTree as ET

from build_forklift_v2_preview import (
    box, cylinder, model, text, YELLOW, SLATE, CHARCOAL, STEEL, SILVER, GREEN, BLUE, BLACK,
)

ROOT = Path(__file__).resolve().parent
WORLD = ROOT / 'forklift_v2_lift_test.sdf'
MODEL_NAME = 'warehouse_forklift_v2'
WORLD_NAME = 'forklift_v2_lift_test'
LOADED_WORLD_NAME = 'forklift_v2_loaded_test'
LOADED_WORLD = ROOT / (LOADED_WORLD_NAME + '.sdf')
RETRIEVAL_WORLD_NAME = 'forklift_v2_retrieval_test'
RETRIEVAL_WORLD = ROOT / (RETRIEVAL_WORLD_NAME + '.sdf')
RETRIEVAL_HOME_X = -2.80
RETRIEVAL_PALLET_X = 2.975
RETRIEVAL_DISPATCH_X = .38
SHELF_SURFACES = (.50, 1.20, 1.90, 2.60)
PALLET_NAME = 'v2_test_pallet'
BOX_NAME = 'v2_test_box'
PALLET_UNDERSIDE_M = .115  # V1 top-deck underside from its model origin.
PREFIX = '/forklift_v2'
MAST_JOINT = 'mast_extension_joint'
CARRIAGE_JOINT = 'fork_carriage_joint'
MAST_LIMIT = 1.40
CARRIAGE_LIMIT = 1.35
FORK_TOP_AT_REST = .075  # V1 carriage origin (.0575 m) + half the 0.035 m tine thickness.


def color(visual, rgb):
    rgba = ' '.join(str(v) for v in (*rgb, 1))
    for name in ('ambient', 'diffuse'):
        visual.find(f'material/{name}').text = rgba


def collision_from_visual(link, visual):
    collision = ET.SubElement(link, 'collision', name=visual.get('name') + '_collision')
    collision.append(deepcopy(visual.find('pose')))
    collision.append(deepcopy(visual.find('geometry')))


def add_pose_publisher(item, topic):
    pose = ET.SubElement(item, 'plugin', filename='gz-sim-pose-publisher-system',
                         name='gz::sim::systems::PosePublisher')
    for key, value in {
        'publish_model_pose': 'true', 'publish_link_pose': 'false',
        'publish_nested_model_pose': 'false', 'publish_visual_pose': 'false',
        'publish_collision_pose': 'false', 'publish_sensor_pose': 'false',
        'use_pose_vector_msg': 'true', 'static_publisher': 'false',
        'update_frequency': '30', 'topic': topic,
    }.items():
        text(pose, key, value)


def make_robot():
    # Reuse the tested drive, wheels, mass/inertia, fork dimensions, and
    # controller structure. This model is separate from robot_assets.sdf.
    robot = deepcopy(ET.parse(ROOT / 'robot_assets.sdf').find("model[@name='warehouse_forklift']"))
    robot.set('name', MODEL_NAME)
    base = robot.find("link[@name='base_link']")
    color(base.find("visual[@name='chassis']"), SLATE)
    color(base.find("visual[@name='top_cover']"), YELLOW)
    color(base.find("visual[@name='counterweight']"), CHARCOAL)
    housing = box(base, 'v2_motor_housing', (-.08, 0, .65), (.76, .65, .28), YELLOW)
    collision_from_visual(base, housing)
    box(base, 'v2_rear_trim', (-.50, 0, .72), (.17, .66, .12), CHARCOAL)
    box(base, 'sensor_mount_placeholder', (-.30, 0, .835), (.22, .22, .055), CHARCOAL)
    cylinder(base, 'lidar_placeholder', (-.30, 0, .92), .09, .12, BLACK)
    cylinder(base, 'lidar_blue_band', (-.30, 0, .95), .092, .02, BLUE, glow=True)
    for link in robot.findall('link'):
        if link.get('name').endswith('_wheel'):
            side = 1 if 'left' in link.get('name') else -1
            cylinder(link, 'v2_wheel_hub', (0, side*.055, 0), .09, .018, STEEL,
                     rotation=(math.pi/2, 0, 0))
    mast = robot.find("link[@name='mast_link']")
    for visual in mast.findall('visual'):
        color(visual, CHARCOAL)

    # A physically simulated moving mast stage, nested inside the fixed rails.
    extension = ET.SubElement(robot, 'link', name='mast_extension')
    text(extension, 'pose', '.65 0 0 0 0 0')
    inertial = ET.SubElement(extension, 'inertial')
    text(inertial, 'pose', '0 0 .98 0 0 0')
    text(inertial, 'mass', '10')
    inertia = ET.SubElement(inertial, 'inertia')
    for key, value in (('ixx', 2.5), ('iyy', 2.2), ('izz', .6),
                       ('ixy', 0), ('ixz', 0), ('iyz', 0)):
        text(inertia, key, value)
    for name, y in (('left', -.20), ('right', .20)):
        rail = box(extension, name + '_extension_rail', (0, y, .98),
                   (.07, .065, 1.60), SILVER)
        collision_from_visual(extension, rail)
    for name, z in (('lower', .21), ('upper', 1.75)):
        beam = box(extension, name + '_extension_crossbar', (0, 0, z),
                   (.07, .47, .09), STEEL)
        collision_from_visual(extension, beam)

    carriage_joint = robot.find(f"joint[@name='{CARRIAGE_JOINT}']")
    mast_joint = deepcopy(carriage_joint)
    mast_joint.set('name', MAST_JOINT)
    mast_joint.find('parent').text = 'mast_link'
    mast_joint.find('child').text = 'mast_extension'
    mast_joint.find('pose').set('relative_to', 'mast_extension')
    mast_joint.find('axis/limit/upper').text = str(MAST_LIMIT)
    robot.append(mast_joint)
    carriage_joint.find('parent').text = 'mast_extension'
    carriage_joint.find('axis/limit/upper').text = str(CARRIAGE_LIMIT)

    controller = robot.find("plugin[@filename='gz-sim-joint-position-controller-system']")
    controller.find('topic').text = PREFIX + '/carriage_cmd'
    moving_mast_controller = deepcopy(controller)
    moving_mast_controller.find('joint_name').text = MAST_JOINT
    moving_mast_controller.find('topic').text = PREFIX + '/mast_cmd'
    # Initial gravity compensation for the unloaded simulation stage only.
    # Actual tracking and stability must be tested before carrying a load.
    moving_mast_controller.find('cmd_offset').text = str((10 + 18) * 9.81)
    robot.append(moving_mast_controller)
    for plugin in robot.findall('plugin'):
        for element in plugin.iter():
            if element.text and element.text.startswith('/forklift/'):
                element.text = PREFIX + element.text[len('/forklift'):]
    add_pose_publisher(robot, PREFIX + '/pose')
    return robot


def build(loaded=False, retrieve_level=None, destination=None, physics_step_ms=1):
    if retrieve_level is not None and retrieve_level not in range(1, 5):
        raise ValueError('Choose retrieval level 1-4.')
    retrieving = retrieve_level is not None
    loaded = loaded or retrieving
    # Reuse the self-contained visual scene, but remove the static display
    # forklifts and stocked rack. Only the new dynamic prototype is tested.
    sdf = ET.parse(ROOT / 'forklift_v2_preview.sdf')
    world = sdf.getroot().find('world')
    world.set('name', RETRIEVAL_WORLD_NAME if retrieving else LOADED_WORLD_NAME if loaded else WORLD_NAME)
    for item in world.findall('model'):
        if item.get('name') != 'preview_floor':
            world.remove(item)
    physics = ET.Element('physics', name='default', type='ignored')
    text(physics, 'max_step_size', '.001')
    text(physics, 'real_time_factor', '1')
    world.insert(0, physics)
    if physics_step_ms != 1:
        from warehouse_performance import set_physics_step
        set_physics_step(world, physics_step_ms)
    floor = world.find("model[@name='preview_floor']/link")
    collision_from_visual(floor, floor.find("visual[@name='concrete']"))
    robot = make_robot()
    if retrieving:
        pose = robot.find('pose')
        if pose is None:
            pose = ET.Element('pose')
            robot.insert(0, pose)
        pose.text = f'{RETRIEVAL_HOME_X} 0 0 0 0 0'
        # Visual-only floor markers. Preserve continuous floor collision.
        box(floor, 'dispatch_zone', (RETRIEVAL_DISPATCH_X, 0, .006),
            (1.05, .90, .004), BLUE)
        box(floor, 'home_zone', (RETRIEVAL_HOME_X, 0, .006),
            (1.50, 1.15, .004), GREEN)
    world.append(robot)
    if loaded:
        # Pallet and carton are ordinary dynamic V1 models. Start with the
        # forks aligned inside the pallet openings, not attached to it.
        assets = ET.parse(ROOT/'robot_assets.sdf')
        for old, new, height, topic in (
            ('pallet', PALLET_NAME, .002, '/pallet_pose'),
            ('test_box', BOX_NAME, .343, '/box_pose'),
        ):
            item = deepcopy(assets.find(f"model[@name='{old}']"))
            item.set('name', new)
            if retrieving:
                # Physically supported pallet atop the chosen deck. The same
                # V1 dynamic pallet/carton geometry is used throughout.
                shelf = SHELF_SURFACES[retrieve_level-1]
                height += shelf
                x = RETRIEVAL_PALLET_X
            else:
                x = 1.18
            item.find('pose').text = f'{x} 0 {height} 0 0 0'
            add_pose_publisher(item, PREFIX + topic)
            world.append(item)
    rack = model(world, 'empty_reference_rack', (3.0, 0, 0, 0, 0, 0))
    for i, xx in enumerate((-.44, .44)):
        for j, yy in enumerate((-1.15, 1.15)):
            visual = box(rack, f'post_{i}_{j}', (xx, yy, 1.55), (.065, .065, 3.10), SLATE)
            collision_from_visual(rack, visual)
    for i, level in enumerate(SHELF_SURFACES, 1):
        visual = box(rack, f'level_{i}_deck', (0, 0, level-.025), (.95, 2.4, .05), GREEN)
        collision_from_visual(rack, visual)
    world.find("gui/plugin[@filename='MinimalScene']/camera_pose").text = '4.6 -5.8 3.0 0 .24 2.14'
    ET.indent(sdf, space='  ')
    destination = destination or (RETRIEVAL_WORLD if retrieving else LOADED_WORLD if loaded else WORLD)
    sdf.write(destination, encoding='utf-8', xml_declaration=True)
    print(f'Created {destination.name}: {"loaded" if loaded else "unladen"} V2 with two force-controlled mast joints.')
    return destination


if __name__ == '__main__':
    build()
