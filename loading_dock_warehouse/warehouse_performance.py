"""Opt-in warehouse rendering and physics workload reduction for Gazebo only."""

PHYSICS_STEP_MS = 2

# These are existing, stationary warehouse decorations. Their real collision
# bodies have a correspondingly named visual. Keep all physical geometry, and
# retain the coarse visual of every collision body for GPU LiDAR visibility.
DECOR_MODELS = {
    'left_wall_packing_benches', 'stretch_wrap_station',
    'central_static_staging_loads', 'empty_pallet_stacks', 'recycling_bins',
    'maintenance_trolley', 'parked_pallet_jack', 'stored_traffic_cones',
}
VISUAL_ONLY_MODELS = {'roof_beams_and_services', 'wall_clock_notices_and_fire_equipment'}


def set_physics_step(world, step_ms=PHYSICS_STEP_MS):
    if step_ms not in (1, 2):
        raise ValueError('Physics timestep must be 1 or 2 ms.')
    physics = world.find('physics')
    if physics is None or physics.find('max_step_size') is None:
        raise ValueError('World is missing its explicit physics timestep.')
    # Keep the physics backend, gravity, real-time target and all other
    # physical properties unchanged. No time or velocity compensation.
    physics.find('max_step_size').text = f'{step_ms/1000:.3f}'


def simplify_warehouse_visuals(world):
    """Remove only known nonessential visual details, never collisions.

    The robot, movable loads, sensors, walls, dock signage, parking/aisle
    markings, and dispatch markers remain untouched. Simplify only parked
    shelf pallet visuals; their detailed dynamic form returns on selection.
    Retain the lighting.
    """
    before = len(world.findall('.//visual'))
    collisions_before = len(world.findall('.//collision'))
    for model in world.findall('model'):
        name = model.get('name', '')
        if name in VISUAL_ONLY_MODELS:
            # Guard against any future addition of a physical or active object.
            if not any(model.findall('.//'+tag) for tag in ('collision', 'sensor', 'plugin', 'joint')):
                world.remove(model)
            continue
        if name.startswith('pallet_shelf_') and model.findtext('static') == 'true':
            link = model.find('link')
            if link is not None and link.find("collision[@name='parked_stock_envelope']") is not None:
                # Replace the five parked wooden pieces with one solid
                # pallet silhouette. Carton appearance and collision envelope
                # remain as before. The active models come from robot_assets.
                pieces = [link.find(f"visual[@name='{n}']") for n in
                          ('top_deck','bottom_deck','runner_0','runner_1','runner_2')]
                if all(v is not None for v in pieces):
                    top = pieces[0]
                    top.find('pose').text = '0 0 0.07 0 0 0'
                    top.find('geometry/box/size').text = '0.8 0.6 0.14'
                    for piece in pieces[1:]:
                        link.remove(piece)
            continue
        if name in DECOR_MODELS or name.startswith(('inner_rack_', 'wall_rack_')):
            for link in model.findall('link'):
                visuals = link.findall('visual')
                physical = {c.get('name', '').removesuffix('_collision') for c in link.findall('collision')}
                # Only apply this reduction to links whose collision-bearing
                # forms already have matching visible geometry.
                if not physical or not physical <= {v.get('name') for v in visuals}:
                    continue
                for visual in visuals:
                    if visual.get('name') not in physical:
                        link.remove(visual)
        elif name.startswith('loading_dock_'):
            # Retain doors, bollards, number plates and all major geometry.
            # A thin visual strip repeated 20 times over each closed door
            # can be reduced to five horizontal lines without changing collision.
            for link in model.findall('link'):
                physical = {c.get('name', '').removesuffix('_collision') for c in link.findall('collision')}
                slats = [v for v in link.findall('visual')
                         if v.get('name') not in physical
                         and v.findtext('geometry/box/size') == '4.34 0.035 0.025']
                for i, slat in enumerate(slats):
                    if i % 4:
                        link.remove(slat)
    after = len(world.findall('.//visual'))
    if len(world.findall('.//collision')) != collisions_before:
        raise RuntimeError('Performance profile unexpectedly modified collision count.')
    return {'visuals_before': before, 'visuals_after': after,
            'visuals_removed': before-after, 'collision_shapes': collisions_before}
