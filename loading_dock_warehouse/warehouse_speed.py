"""Simulation-only Nav2 cruise profiles and mission overrides."""
from typing import NamedTuple


class NavSpeed(NamedTuple):
    name: str
    empty: float
    loaded: float


STANDARD = NavSpeed('standard', .55, .40)
V2_FAST_CRUISE = NavSpeed('v2_fast_cruise', .88, .60)
FAST = NavSpeed('fast', .88, .60)
BOOST = NavSpeed('boost', 1.10, .72)
TURBO = NavSpeed('turbo', 1.30, .85)


def nav_speed_profile(*, fast=False, boost=False, turbo=False):
    if turbo and not (fast and boost):
        raise ValueError('Turbo requires Fast and Boost.')
    if boost and not fast:
        raise ValueError('Boost requires Fast.')
    return TURBO if turbo else BOOST if boost else FAST if fast else STANDARD


def limit_cruise(linear, angular, limit):
    """Cap linear motion without changing the requested turning curvature."""
    scale = min(1., limit / max(abs(linear), limit))
    return linear * scale, angular * scale


def write_mission_costmap_overrides(directory, *, fast=False, boost=False, turbo=False,
                                    v2_fast_cruise=False):
    """Keep the existing obstacle/approach settings; select the cruise target."""
    if v2_fast_cruise and (fast or boost or turbo):
        raise ValueError('V2 fast cruise is separate from Fast/Boost/Turbo.')
    profile = V2_FAST_CRUISE if v2_fast_cruise else nav_speed_profile(fast=fast, boost=boost, turbo=turbo)
    path = directory / 'mission_costmaps.yaml'
    parameters = '''global_costmap:
  global_costmap:
    ros__parameters:
      inflation_layer:
        inflation_radius: 1.85
        cost_scaling_factor: 1.6
controller_server:
  ros__parameters:
    FollowPath:
      use_cost_regulated_linear_velocity_scaling: true
      cost_scaling_dist: 0.85
      cost_scaling_gain: 1.0
      inflation_cost_scaling_factor: 3.0
'''
    if v2_fast_cruise:
        # Increase only the desired aisle cruise target. Keep collision,
        # cost, approach, curvature and rotation settings unmodified.
        parameters += f'      desired_linear_vel: {profile.empty:.2f}\n'
    elif fast:
        parameters += f'''      desired_linear_vel: {profile.empty:.2f}
      use_velocity_scaled_lookahead_dist: true
      lookahead_time: 1.5
      min_lookahead_dist: 0.85
      max_lookahead_dist: 1.20
      approach_velocity_scaling_dist: 1.05
      regulated_linear_scaling_min_radius: 1.60
      rotate_to_heading_min_angle: 1.58
'''
    path.write_text(parameters, encoding='utf-8')
    return path
