"""Simulation-only V2 warehouse profile and kinematic command validation."""
from copy import deepcopy
import math

from build_forklift_v2_lift_test import MAST_LIMIT, CARRIAGE_LIMIT
from run_forklift_v2_lift_test import (
    split_lift_target, step_toward, lift_rates,
    LOADED_APPROACH_SPEED, SHELF_INSERT_SPEED, EMPTY_WITHDRAW_SPEED,
    EMPTY_REPOSITION_SPEED,
)
from warehouse_speed import STANDARD, V2_FAST_CRUISE

MAX_LIFT_TRAVEL = MAST_LIMIT+CARRIAGE_LIMIT
LOADED_TRAVEL_HEIGHT = .165  # 0.240 m fork-top height, verified in Stage 3.
MAX_TURN_SPEED = .48
PARKED_LIFT = 0.


def v2_layout(layout):
    result = deepcopy(layout)
    for bay in result['rack_bays']:
        bay['reachable'] = 0. <= bay['surface_height_m'] <= 2.60
    return result


def shelf_targets(height):
    """Use Stage 3 fork-top approach/release heights in joint-travel units."""
    if height not in (.50, 1.20, 1.90, 2.60):
        raise ValueError('Unsupported shelf height.')
    return height+.105, height


def motion_allowed(mast, carriage, linear, angular, goal, *, loaded=False, precision=False,
                   fast_cruise=False):
    if mast is None or carriage is None or not all(
            math.isfinite(v) for v in (mast, carriage, linear, angular, goal)):
        return False
    if not (-.035 <= mast <= MAST_LIMIT+.025 and -.035 <= carriage <= CARRIAGE_LIMIT+.025):
        return False
    if precision:
        # Only the explicit straight shelf insertion/withdrawal operation
        # may move at elevated height; no raised in-place pivots.
        return (abs(linear) <= SHELF_INSERT_SPEED+1e-6 and abs(angular) <= .12+1e-6
                and abs(mast+carriage-goal) < .035
                and (abs(linear) > 1e-6 or abs(angular) < 1e-6))
    cap = LOADED_TRAVEL_HEIGHT+.025 if loaded else .15
    profile = V2_FAST_CRUISE if fast_cruise else STANDARD
    return (-.035 <= mast <= .025 and mast+carriage <= cap and carriage <= cap
            and abs(linear) <= (profile.loaded if loaded else profile.empty)+1e-6
            and abs(angular) <= MAX_TURN_SPEED+1e-6)


def baseline(profile=STANDARD):
    return {
        'nav2_empty_cruise_mps': profile.empty,
        'nav2_loaded_cruise_mps': profile.loaded,
        'turn_radps': MAX_TURN_SPEED,
        'loaded_approach_mps': LOADED_APPROACH_SPEED,
        'empty_reposition_mps': EMPTY_REPOSITION_SPEED,
        'shelf_insert_mps': SHELF_INSERT_SPEED,
        'shelf_withdraw_mps': EMPTY_WITHDRAW_SPEED,
        'loaded_lift_mps': list(lift_rates(True, fast_lift=True)),
        'empty_lift_mps': list(lift_rates()),
    }
