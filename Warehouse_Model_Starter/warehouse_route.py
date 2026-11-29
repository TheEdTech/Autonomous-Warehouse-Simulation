"""Known-layout route and feedback control; no ROS imports or scene mutations."""
import math

EMPTY_TRAVEL_SPEED = 8.0 / 3.6
LOADED_TRAVEL_SPEED = 6.0 / 3.6
DOCKING_CROSS_LIMIT = .045
DOCKING_HEADING_LIMIT = .12

# Staging is feedback-controlled to an absolute insertion target, so a
# harmless longitudinal offset need not trigger an extra pivot and travel.
DOCK_HANDOFF_BACK = .35
DOCK_HANDOFF_FORWARD = .10
DOCK_HANDOFF_CROSS = .038
DOCK_HANDOFF_HEADING = .025


def dock_handoff_ready(pose, target, *, heading_limit=DOCK_HANDOFF_HEADING):
    """Accept a safe, fork-facing staging pose without extra translation."""
    x, y, heading = pose
    dx = x - target[0]
    return (-DOCK_HANDOFF_BACK <= dx <= DOCK_HANDOFF_FORWARD
            and abs(y - target[1]) < DOCK_HANDOFF_CROSS
            and abs(wrap(heading)) <= heading_limit)


def pickup_handoff_pose(approach):
    """Finish facing the pallet, on the actual entry centerline."""
    return (float(approach[0]), float(approach[1]), 0.)


def shelf_handoff_pose(approach, row=None, shelf_center_y=None):
    """Finish facing the slot, with extra clearance for a carried pallet."""
    return (float(approach[0]) - .25, float(approach[1]), 0.)


def aligned_staging_clear(grid, goal, footprint, padding=.04):
    """Conservatively check the aligned staging envelope on the layout map.

    Include the docking goal tolerance and turn tolerance; actual travel
    and temporary obstacles remain checked by Nav2's live costmaps.
    """
    x, y, heading = goal
    if abs(wrap(heading)) > 1e-6:
        return False
    rear, front, side = footprint
    margin = padding + .035
    heading_margin = math.sin(.08)
    length = max(abs(rear), abs(front))
    x_min = x + rear - margin - side * heading_margin
    x_max = x + front + margin + side * heading_margin
    y_min = y - side - margin - length * heading_margin
    y_max = y + side + margin + length * heading_margin
    info = grid.info
    if info.resolution <= 0:
        return False
    origin = info.origin.position
    left = math.floor((x_min - origin.x) / info.resolution)
    right = math.floor((x_max - origin.x) / info.resolution)
    bottom = math.floor((y_min - origin.y) / info.resolution)
    top = math.floor((y_max - origin.y) / info.resolution)
    if left < 0 or bottom < 0 or right >= info.width or top >= info.height:
        return False
    return all(0 <= grid.data[row * info.width + col] < 100
               for row in range(bottom, top + 1)
               for col in range(left, right + 1))


def turn_command(error, rate, loaded=False, boost=0.):
    """Overcome skid-steer stiction, then brake onto the heading."""
    if abs(error) < .025:
        return 0.
    cap = .50 if loaded else .65
    minimum = (.28 if loaded else .30) + boost
    min_effort = minimum * min(1.0, abs(error) / 0.12)
    effort = max(min_effort, abs(1.10*error-.30*rate))
    return math.copysign(min(cap, effort), error)


def ramp_travel_speed(current, requested, dt, loaded):
    """Use simulation time for gradual acceleration and braking of the load."""
    acceleration = .70 if loaded else 1.20
    braking = .85 if loaded else 1.10
    rate = acceleration if requested > current else braking
    change = rate * clamp(dt, 0., .10)
    return current + clamp(requested-current, -change, change)


def clamp(value, low, high):
    return max(low, min(high, value))


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def pickup_bay_numbers(stations):
    """Number the dock and opposite sides in pairs from the near end to the racks."""
    numbers = {}
    for first_number, side in ((1, 'loading_dock_side'), (2, 'opposite_side')):
        row = sorted((station for station in stations if station['side'] == side),
                     key=lambda station: station['position_xy_m'][0])
        for index, station in enumerate(row):
            numbers[station['id']] = first_number + 2 * index
    return numbers


def make_plan(layout, pickup_id=6, row='back', level=2):
    station = next(s for s in layout['pickup_stations'] if s['id'] == pickup_id)
    height = (.50, 1.20)[level - 1]
    rack = 'wall_rack_0' if row == 'back' else 'inner_rack_m3'
    bay = next(b for b in layout['rack_bays']
               if b['rack'] == rack and abs(b['surface_height_m'] - height) < .001)
    if 1 not in bay['empty_slots']:
        raise ValueError('Selected centre shelf space is occupied; choose another row or level.')
    px, py = station['position_xy_m']
    sx, sy = bay['slot_centres_xy_m'][1]
    return dict(pickup=station, rack=rack, row=row, height=height, shelf_xy=[sx, sy],
                pickup_approach=[px - 2.7, py], pickup_insert=[px - 1.19, py],
                # All turning happens outside pallet entry and outside the rack.
                empty_route=[[px - 2.7, 2.5], [px - 2.7, py]],
                # The back-row destination lies directly behind the middle
                # opening: do not detour to Y=2.5 and then come back to Y=0.
                carry_route=([[px - 2.7, sy], [13.5, sy]] if row == 'back'
                             else [[px - 2.7, 2.5], [8.5, 2.5], [8.5, sy]]),
                shelf_approach=[sx - 2.7, sy])


def make_two_box_plan(layout, pickup_ids=(6, 5), row='back', level=2):
    """Generate coordinated plan for two boxes, back shelf slots 1 and 0, plus return-to-park."""
    station1 = next(s for s in layout['pickup_stations'] if s['id'] == pickup_ids[0])
    station2 = next(s for s in layout['pickup_stations'] if s['id'] == pickup_ids[1])
    height = (.50, 1.20)[level - 1]
    rack = 'wall_rack_0' if row == 'back' else 'inner_rack_m3'
    bay = next(b for b in layout['rack_bays']
               if b['rack'] == rack and abs(b['surface_height_m'] - height) < .001)

    p1x, p1y = station1['position_xy_m']
    p2x, p2y = station2['position_xy_m']
    s1x, s1y = bay['slot_centres_xy_m'][1]
    s0x, s0y = bay['slot_centres_xy_m'][0]

    box1 = dict(
        pickup=station1,
        rack=rack,
        row=row,
        height=height,
        shelf_xy=[s1x, s1y],
        pickup_approach=[p1x - 2.7, p1y],
        pickup_insert=[p1x - 1.19, p1y],
        empty_route=[[p1x - 2.7, 2.5], [p1x - 2.7, p1y]],
        carry_route=[[p1x - 2.7, s1y], [13.5, s1y]],
        shelf_approach=[s1x - 2.7, s1y]
    )

    # Transition from Box 1 withdrawal [13.5, s1y] to Box 2 pickup approach
    transition_route = [[p2x - 2.7, s1y], [p2x - 2.7, p2y]]

    box2 = dict(
        pickup=station2,
        rack=rack,
        row=row,
        height=height,
        shelf_xy=[s0x, s0y],
        pickup_approach=[p2x - 2.7, p2y],
        pickup_insert=[p2x - 1.19, p2y],
        carry_route=[[p2x - 2.7, s0y], [13.5, s0y]],
        shelf_approach=[s0x - 2.7, s0y]
    )

    # Return from Box 2 withdrawal [13.5, s0y] to start position [-8.0, 2.5]
    return_route = [[0.3, s0y], [0.3, 2.5], [-8.0, 2.5]]
    park_pose = [-8.0, 2.5, 0.0]

    return dict(
        mode='two_boxes',
        rack=rack,
        row=row,
        height=height,
        box1=box1,
        transition_route=transition_route,
        box2=box2,
        return_route=return_route,
        park_pose=park_pose,
        # Backward-compatible top-level fields for logging/snapshots
        pickup=station1,
        shelf_xy=[s1x, s1y],
        pickup_approach=[p1x - 2.7, p1y],
        pickup_insert=[p1x - 1.19, p1y],
        empty_route=[[p1x - 2.7, 2.5], [p1x - 2.7, p1y]],
        carry_route=[[p1x - 2.7, s1y], [13.5, s1y]],
        shelf_approach=[s1x - 2.7, s1y]
    )


def point_command(pose, target, speed, braking=.60):
    dx, dy = target[0] - pose[0], target[1] - pose[1]
    distance = math.hypot(dx, dy)
    if distance < .022:
        return 0., 0., True
    error = wrap(math.atan2(dy, dx) - pose[2])
    angular = clamp(.35 * error, -.10, .10)
    # Brake from stopping distance instead of an exponential crawl over the
    # entire last few metres. A small terminal speed avoids a near-zero tail.
    approach = max(.10, math.sqrt(2*braking*max(0., distance-.04)))
    linear = min(speed, approach) * max(0., math.cos(error)) ** 2
    if abs(error) > .35:
        linear = 0.
    return linear, angular, False


def line_command(pose, target, direction, speed, *, braking=None):
    """Fixed-heading docking/withdrawal, with steering feedback in both directions."""
    along = direction * (target[0] - pose[0])
    cross = target[1] - pose[1]
    if along <= .007:
        return 0., 0., True
    heading = wrap(pose[2])
    # Correct early, then taper the steering angle so the forks finish parallel.
    desired = direction * clamp(math.atan2(cross, .30), -.05, .05) * min(1., along / .15)
    error = wrap(desired - heading)
    alignment = max(abs(cross) / DOCKING_CROSS_LIMIT, abs(heading) / DOCKING_HEADING_LIMIT)
    speed_scale = clamp(1.25 - alignment, .25, 1.)
    approach_speed = .65 * along
    if braking is not None:
        # Leave room to brake while avoiding a prolonged crawl at the endpoint.
        approach_speed = max(.035, math.sqrt(2 * braking * max(0., along - .020)))
    linear = direction * min(speed * speed_scale, approach_speed) * max(0., math.cos(error))
    if abs(error) > .22:
        linear = 0.
    # Small steering commands can fall below skid-steer friction while rolling.
    angular = math.copysign(clamp(1.2 * abs(error), .095, .12), error) if abs(error) > .009 else 0.
    return linear, angular, False


def pallet_supported(pallet, box, shelf_xy, height, half_extents, box_on_pallet):
    px, py, pz, q = pallet
    hx, hy, hz = half_extents(q, (.8, .6, .14))
    return (abs(px - shelf_xy[0]) + hx < .465
            and abs(py - shelf_xy[1]) + hy < 1.16
            and abs(pz - hz - height) < .018
            and box_on_pallet(pallet, box))
