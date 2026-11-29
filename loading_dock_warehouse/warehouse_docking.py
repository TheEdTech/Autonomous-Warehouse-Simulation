"""Geometry-only helpers for collision-checked, measured staging in Gazebo."""
import math

from warehouse_route import wrap


def frame_xy(point, heading):
    c, s = math.cos(heading), math.sin(heading)
    return c * point[0] + s * point[1], -s * point[0] + c * point[1]


def frame_pose(pose, heading):
    return (*frame_xy(pose, heading), wrap(pose[2] - heading))


def turn_samples(pose, heading):
    delta = wrap(heading - pose[2])
    count = max(1, math.ceil(abs(delta) / .055))
    return [(pose[0], pose[1], wrap(pose[2] + delta*i/count)) for i in range(count+1)]


def travel_samples(pose, target, heading):
    dx, dy = target[0] - pose[0], target[1] - pose[1]
    count = max(1, math.ceil(math.hypot(dx, dy) / .065))
    return [(pose[0]+dx*i/count, pose[1]+dy*i/count, heading) for i in range(count+1)]


def grid_clear(grid, poses, footprint, padding=.09):
    """Check the swept padded rectangular footprint against lethal/unknown cells.

    The grid is a ROS OccupancyGrid on the level odom plane. Inflated costs
    remain the responsibility of Nav2; lethal cells are physical blockers.
    """
    info = grid.info
    resolution = info.resolution
    if resolution <= 0. or not info.width or not info.height or len(grid.data) != info.width*info.height:
        return False
    origin = info.origin
    if abs(origin.orientation.z) > 1e-6 or abs(origin.orientation.x) > 1e-6 or abs(origin.orientation.y) > 1e-6:
        return False
    rear, front, side = footprint
    center = (rear + front) / 2
    half_length = (front - rear) / 2 + padding
    half_width = side + padding
    half_cell = resolution / 2
    for x, y, yaw in poses:
        c, s = math.cos(yaw), math.sin(yaw)
        cx, cy = x + center*c, y + center*s
        rx = abs(c)*half_length + abs(s)*half_width
        ry = abs(s)*half_length + abs(c)*half_width
        left = math.floor((cx-rx-origin.position.x)/resolution)
        right = math.floor((cx+rx-origin.position.x)/resolution)
        bottom = math.floor((cy-ry-origin.position.y)/resolution)
        top = math.floor((cy+ry-origin.position.y)/resolution)
        if left < 0 or bottom < 0 or right >= info.width or top >= info.height:
            return False
        cell_projection = half_cell * (abs(c)+abs(s))
        for row in range(bottom, top+1):
            for col in range(left, right+1):
                value = grid.data[row*info.width+col]
                if 0 <= value < 100:
                    continue
                dx = origin.position.x + (col+.5)*resolution - cx
                dy = origin.position.y + (row+.5)*resolution - cy
                # Two robot axes and two grid axes form a separating-axis test.
                if (abs(dx) <= rx+half_cell and abs(dy) <= ry+half_cell
                        and abs(c*dx+s*dy) <= half_length+cell_projection
                        and abs(-s*dx+c*dy) <= half_width+cell_projection):
                    return False
    return True


def staging_ready(pose, target, loaded, *, heading_limit=.025, cross_limit=.038):
    """The pallet can be approached from a safe longitudinal interval."""
    dx = pose[0]-target[0]
    return (-.70 <= dx <= (.05 if loaded else .45)
            and abs(pose[1]-target[1]) < cross_limit
            and abs(wrap(pose[2])) <= heading_limit)


def choose_staging_plan(pose, target, loaded, clear):
    """Select one clear straight segment followed by a final fork-facing turn.

    Preserving the measured X position avoids turning diagonally to a nominal
    point just to turn back. Other centreline points are considered only if
    they fit the safe staging interval and their whole swept path is clear.
    """
    x, y, yaw = pose
    tx, ty = target
    if staging_ready(pose, target, loaded, heading_limit=math.pi, cross_limit=.018):
        samples = turn_samples(pose, 0.)
        if x < tx:
            samples += travel_samples((x,y,0.), (tx,y), 0.)
        if clear(samples):
            return (None, 0.)
    lower, upper = tx-.64, tx+(.015 if loaded else .38)
    projected = max(lower, min(upper, x))
    # Prefer the current X, then a bounded set of known safe staging points.
    xs = [projected, tx, *[lower+(upper-lower)*i/10 for i in range(11)]]
    candidates = []
    for px in dict.fromkeys(xs):
        goal = (px, ty)
        distance = math.hypot(px-x, ty-y)
        if not .025 <= distance <= 2.0:
            continue
        heading = math.atan2(ty-y, px-x)
        first = abs(wrap(heading-yaw))
        final = abs(wrap(heading))
        # Prefer one purposeful turn over several position-chasing pivots.
        cost = first+final+.40*distance+.45*(first>.06)+.45*(final>.06)
        if abs(px-x)<.005:
            cost -= .15
        candidates.append((cost, goal, heading))
    for _, goal, heading in sorted(candidates):
        samples = (turn_samples(pose, heading)
                   + travel_samples(pose, goal, heading)
                   + turn_samples((*goal, heading), 0.))
        # When staging farther back, check the straight lead-in to the
        # nominal approach as well (not intentional pallet/rack insertion).
        if goal[0] < tx:
            samples += travel_samples((*goal, 0.), target, 0.)
        if clear(samples):
            return (goal, heading)
    return None


def choose_pickup_handoff(pose, target, clear, prefer_goal=None):
    """Find a feasible reference staging pose, nearest arrival side first.

    The reference layout must permit the entire nominal docking sweep.
    A global costmap goal-pose check can prefer an alternate side, but
    is not a substitute for Nav2 planning or the fresh local swept check
    at the measured arrival pose. Do not demand a verified future docking
    sweep from a remote costmap before the robot has travelled there.
    """
    x, y = target
    north = (x + .20, y + .65, -math.pi/2)
    south = (x + .20, y - .65, math.pi/2)
    # The closer side avoids crossing the pickup centreline just to turn
    # around and cross it again. Keep north as the tie-break for the old route.
    candidates = sorted((north, south), key=lambda q: math.dist(pose[:2], q[:2]))
    fallback = None
    for goal in candidates:
        if not clear([goal]) or choose_staging_plan(goal, target, False, clear) is None:
            continue
        if fallback is None:
            fallback = goal
        if prefer_goal is None or prefer_goal(goal):
            return goal
    # This is only a candidate Nav2 destination, never permission for
    # precision motion. Nav2 must generate and safely follow its path.
    return fallback


def rear_aisle_entry_pose(approach, row):
    """Enter behind the inner racks via the wide middle opening.

    The south rack bank and the far north bank are constrained corridors.
    In the middle bank the existing direct shelf goal is still appropriate.
    """
    x, y = approach
    if row != 'back':
        return None
    if y < -1.5:
        return (x - .30, .65, -math.pi/2)
    if y >= 5.15:
        return (x - .30, 4.60, math.pi/2)
    return None


def rear_aisle_straight_plan(pose, destination_y, clear, *, shelf_target=None):
    """Preserve measured corridor X and check the whole reference sweep."""
    x, y, _ = pose
    dy = destination_y - y
    if shelf_target is not None:
        # Leave margin behind the shelf to turn the full loaded footprint.
        if not -.64 <= x - shelf_target[0] <= .015:
            return None
    heading = math.copysign(math.pi/2, dy)
    goal = (x, destination_y)
    samples = turn_samples(pose, heading) + travel_samples(pose, goal, heading)
    if shelf_target is not None:
        samples += turn_samples((*goal, heading), 0.)
        if x < shelf_target[0]:
            samples += travel_samples((*goal, 0.), shelf_target, 0.)
    return (goal, heading) if clear(samples) else None


def rear_aisle_entry_correction(pose, destination_y, shelf_target, clear):
    """Find a short checked diagonal in the wide opening if Nav2 stopped off-axis."""
    x, y, yaw = pose
    direction = math.copysign(1., destination_y - y)
    room = abs(destination_y - y)
    for offset in (.23, .18, .29):
        cx = shelf_target[0] - offset
        for advance in (.70, .50, .35, .20):
            if advance >= room - .08 or abs(cx - x) < .025:
                continue
            goal = (cx, y + direction * advance)
            heading = math.atan2(goal[1] - y, goal[0] - x)
            samples = turn_samples(pose, heading) + travel_samples(pose, goal, heading)
            if clear(samples) and rear_aisle_straight_plan(
                    (*goal, heading), destination_y, clear, shelf_target=shelf_target):
                return (goal, heading)
    return None


def rolling_travel_samples(pose, goal, heading, horizon):
    """Check the upcoming part of a long straight leg in the rolling local map."""
    distance = math.dist(pose[:2], goal)
    if distance > horizon:
        fraction = horizon / distance
        goal = (pose[0] + fraction * (goal[0] - pose[0]),
                pose[1] + fraction * (goal[1] - pose[1]))
    return [pose] + travel_samples(pose, goal, heading)


def departure_choice(pose, retreat, clear):
    """Forward departure when possible; reverse only for a blocked lead-in."""
    heading = pose[2]
    forward = (pose[0]+.65*math.cos(heading), pose[1]+.65*math.sin(heading))
    if clear(travel_samples(pose, forward, heading)):
        return 'forward'
    if clear(travel_samples(pose, retreat, 0.)):
        return 'reverse'
    return 'blocked'
