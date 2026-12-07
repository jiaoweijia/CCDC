"""Lightweight checks for the COLREGs kind/duty contract and LCCO rule filtering.

No GUI, no ship model, no NMPC and no full batch: only encounter classification,
the starboard-side convention, and one corridor construction per rule case.
"""
import math
import os
os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
from pathlib import Path
import sys
import traceback
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

import Avoidance as DA
from Avoidance import MovingContact, encounter, starboard_required, STARBOARD_SIDE
from Avoidance import NormalCorridorRoute


def contact(x, y, heading, speed=.05, radius=.06):
    return MovingContact('moving1', (float(x), float(y)), radius, float(speed), float(heading))


def classify(name, x, y, heading, speed=.05, ego_velocity=(.1, 0.), ego_heading=0.):
    rule = encounter(np.zeros(2), np.asarray(ego_velocity, dtype=float), ego_heading,
                     contact(x, y, heading, speed), 0.)
    print(f'{name:20s} kind={rule["kind"]:20s} duty={rule["duty"]:20s} '
          f'risk={rule["risk"]} tcpa={rule["tcpa"]:.2f} dcpa={rule["dcpa"]:.3f} '
          f'starboard={starboard_required(rule)}')
    return rule


def straight_route(height, contact_spec, patch_rule=None):
    phases = np.linspace(0., 2.4, 121)
    base = np.c_[phases, np.full_like(phases, float(height))]
    normals = np.tile([0., 1.], (len(phases), 1))
    nominal = base[:, None, :]
    original = DA.starboard_required
    if patch_rule is not None:
        DA.starboard_required = patch_rule
    try:
        return NormalCorridorRoute(phases, base, normals, nominal, [], closed=False,
                                   dynamic_contacts=[contact_spec], dynamic_now=0.,
                                   arrival_speed=.2, wall_clearance=.005,
                                   maximum_curvature=None, smoothing_solver='bounded_lsq',
                                   cartesian_smoothing=False)
    finally:
        DA.starboard_required = original


def main():
    failures = []

    def check(name, condition, detail=''):
        print(('PASS ' if condition else 'FAIL ') + name + (f'  {detail}' if detail else ''))
        if not condition:
            failures.append(name)

    print('== encounter classification ==')
    head_on = classify('head_on', 1.0, 0.0, math.pi)
    overtaking = classify('overtaking', 1.0, 0.0, 0.0, speed=.03)
    overtaken = classify('overtaken', -1.0, 0.0, 0.0)
    cross_star = classify('crossing_starboard', 1.0, -0.7, math.pi / 2)
    cross_port = classify('crossing_port', 1.0, 0.7, -math.pi / 2)
    emergency = classify('emergency_action', 0.1, 0.2, -math.pi / 2,
                         ego_velocity=(.15, 0.))

    check('head_on kind', head_on['kind'] == 'head_on')
    check('head_on duty is give_way_starboard', head_on['duty'] == 'give_way_starboard')
    check('give_way_starboard is not a kind', 'give_way_starboard' not in
          (head_on['kind'], overtaking['kind'], cross_star['kind']))
    check('overtaking kind/duty', (overtaking['kind'], overtaking['duty']) == ('overtaking', 'give_way'))
    check('overtaken kind/duty', (overtaken['kind'], overtaken['duty']) == ('overtaken', 'stand_on'))
    check('crossing starboard kind/duty', (cross_star['kind'], cross_star['duty']) ==
          ('crossing_starboard', 'give_way'))
    check('crossing port kind/duty', (cross_port['kind'], cross_port['duty']) ==
          ('crossing_port', 'stand_on'))
    check('emergency override', (emergency['kind'], emergency['duty']) ==
          ('crossing_port', 'emergency_action'))

    print('== rule to side mapping ==')
    check('head_on requires starboard', starboard_required(head_on))
    check('crossing_starboard requires starboard', starboard_required(cross_star))
    check('overtaking not restricted', not starboard_required(overtaking))
    check('overtaken not restricted', not starboard_required(overtaken))
    check('crossing_port not restricted', not starboard_required(cross_port))
    check('emergency_action not restricted', not starboard_required(emergency))

    print('== offset sign convention ==')
    tangent = np.array([1., 0.])
    normal = np.array([-tangent[1], tangent[0]])
    cross = float(tangent[0] * normal[1] - tangent[1] * normal[0])
    check('left normal points port', np.isclose(cross, 1.))
    check('positive offset is port', normal[1] > 0.)
    check('STARBOARD_SIDE selects negative offsets',
          STARBOARD_SIDE == -1 and all(STARBOARD_SIDE * np.array([g]) >= 0. for g in (-.1, 0.)))

    print('== LCCO corridor actually uses the rule ==')
    head_spec = contact(0.8, 0.0, math.pi, speed=.04)
    rule = encounter(np.zeros(2), np.array([.2, 0.]), 0., head_spec, 0.)
    check('head-on test contact is risky and head_on',
          rule['risk'] and rule['kind'] == 'head_on' and rule['duty'] == 'give_way_starboard')
    route = straight_route(0.0, head_spec)
    offsets = route.offset(np.linspace(0., 2.4, 241))
    check('head-on corridor stays starboard (<=1mm spline overshoot)',
          float(offsets.max()) <= 1e-3, f'max_offset={offsets.max():.5f}')
    near = route.offset(np.array([0.8]))[0]
    check('head-on corridor offsets to starboard at the contact', near < -0.05,
          f'offset(0.8)={near:.4f}')
    lateral = route.translation(0.8)[1]
    check('starboard translation is negative y for east heading', lateral < -0.05,
          f'translation_y={lateral:.4f}')

    # Same geometry near the south wall: starboard is blocked, port is free.
    # With the rule the corridor must be rejected; with the rule stubbed out a
    # port-side corridor is found, proving the rule removes candidates.
    blocked = contact(0.8, -0.55, math.pi, speed=.04)
    route_near_wall = None
    try:
        straight_route(-0.55, blocked)
        rejected = False
    except ValueError as error:
        rejected = True
        print('expected rejection:', error)
    check('head-on corridor rejected when starboard is blocked', rejected)
    stubbed = straight_route(-0.55, blocked, patch_rule=lambda rule: False)
    port_offsets = stubbed.offset(np.linspace(0., 2.4, 241))
    check('rule stub allows a port-side corridor', float(port_offsets.max()) > 0.1,
          f'max_offset={port_offsets.max():.4f}')

    # Overtaking must not force a side; the corridor should be feasible either way.
    over_spec = contact(0.8, 0.0, 0.0, speed=.03)
    over_rule = encounter(np.zeros(2), np.array([.2, 0.]), 0., over_spec, 0.)
    check('overtaking test contact is risky and overtaking',
          over_rule['risk'] and over_rule['kind'] == 'overtaking')
    over_route = straight_route(0.0, over_spec)
    check('overtaking corridor is accepted without a side rule',
          over_route.optimization_success)

    print()
    if failures:
        print('COLREGS_RULE_LOGIC_FAILED:', ', '.join(failures))
        return 1
    print('COLREGS_RULE_LOGIC_PASS')
    return 0


if __name__ == '__main__':
    try:
        sys.exit(main())
    except Exception:
        traceback.print_exc()
        sys.exit(1)
