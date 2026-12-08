"""Option D: the corner rule drives the start and the first corner, then the network."""
import math

import numpy as np
import pytest
from wro2026_imitation.corner import CornerPolicy, FULL_LEFT, STRAIGHT
from wro2026_imitation.features import K_SCALE, LEFT, N_INPUTS, N_INPUTS_K
from wro2026_imitation.model import MLP
from wro2026_imitation.policy import Driver, model_policy, OK, state_text
from wro2026_imitation.rule_start import NETWORK, RuleStart

BEAMS = 480
INC = 2.0 * math.pi / BEAMS


class ScriptedRule:
    """A stand-in for CornerPolicy: follow, then one corner (turn, settle), then follow."""

    def __init__(self):
        self.corners, self.state, self.events = 0, 'follow', []
        self.odo, self.direction, self.calls, self.resets = 0.0, 'ccw', 0, 0
        self.script = ['follow'] * 3 + ['turn'] * 3 + ['settle'] * 2 + ['follow'] * 5

    def on_odom(self, x, y, yaw, vx=None, wz=None):
        self.odo = x

    def planned_turn(self):
        return 'the rule plan'

    def turn_path(self):
        return 'the rule path'

    def reset(self):
        self.resets += 1

    def __call__(self, ranges, angle_min, angle_increment, side=None):
        state = self.script[min(self.calls, len(self.script) - 1)]
        self.calls += 1
        if state == 'turn' and self.state != 'turn':
            self.corners += 1
        self.state = state
        return (FULL_LEFT if state == 'turn' else STRAIGHT), None


def net_left(x):
    return LEFT, np.array([1.0, 0, 0, 0, 0])


def test_rule_until_the_first_corner_is_done_then_the_network():
    rule = ScriptedRule()
    d = RuleStart(rule, net_left)
    r = np.full(BEAMS, 0.5, np.float32)
    labels = [d(r, 0.0, INC)[0] for _ in range(12)]
    # 3 follow + 3 turn + 2 settle from the rule; back in follow after the corner: handed over
    assert labels[:8] == [STRAIGHT] * 3 + [FULL_LEFT] * 3 + [STRAIGHT] * 2
    assert labels[8] == STRAIGHT              # the scan that ends the corner is still the rule's
    assert labels[9:] == [LEFT] * 3           # then the network
    assert d.handed and d.state == NETWORK and rule.calls == 9
    assert rule.events[-1][1] == 'handed to the network'
    assert d.direction == 'ccw' and d.corners == 1


def test_a_first_corner_left_half_way_by_reset_is_not_the_rules():
    """
    重置 mid-corner: the rule is back in follow without ending the turn (Ray drives it).

    Until 2026-12-05 the network took over on the next scan (code review 2026-12-04);
    now only after a corner the rule turned and settled itself.
    """
    rule = ScriptedRule()
    rule.script = (['follow'] * 2 + ['turn'] * 2 + ['follow'] * 3          # reset mid-turn
                   + ['turn'] * 2 + ['settle'] * 2 + ['follow'] * 3)
    d = RuleStart(rule, net_left)
    r = np.full(BEAMS, 0.5, np.float32)
    labels = [d(r, 0.0, INC)[0] for _ in range(14)]
    assert labels[:11] == ([STRAIGHT] * 2 + [FULL_LEFT] * 2 + [STRAIGHT] * 3
                           + [FULL_LEFT] * 2 + [STRAIGHT] * 2)
    assert labels[11] == STRAIGHT and labels[12:] == [LEFT] * 2   # after the settled one
    assert d.handed and rule.corners == 2


def test_a_curvature_network_gets_the_cars_curvature_after_the_hand_over():
    seen = []

    def net(x):
        seen.append(np.array(x))
        return LEFT, None
    net.unseen, net.curvature = True, True
    d = RuleStart(ScriptedRule(), net)
    d.on_odom(0.0, 0.0, 0.0, 0.1, -0.343)
    r = np.full(BEAMS, 0.5, np.float32)
    for _ in range(10):
        d(r, 0.0, INC)
    assert seen and seen[-1].shape == (1, N_INPUTS_K)
    assert seen[-1][0, -1] == pytest.approx(-3.43 / K_SCALE)


def test_reset_planned_turn_and_turn_path_belong_to_the_rule_until_the_hand_over():
    rule = ScriptedRule()
    d = RuleStart(rule, net_left)
    assert d.planned_turn() == 'the rule plan' and d.turn_path() == 'the rule path'
    d.reset()
    assert rule.resets == 1
    d.handed = True
    assert d.planned_turn() is None and d.turn_path() is None
    d.reset()
    assert rule.resets == 1                   # the network keeps driving after a 重置


def test_phone_text_after_the_hand_over():
    driver = Driver(net_left, 0.1, 0.5)
    text = state_text(OK, driver, NETWORK, 1, 'ccw')
    assert text.startswith('網路駕駛中') and '過了' not in text


def test_with_the_real_rule_and_a_network_in_the_driver():
    """The Driver takes it like the rule: ranges, odometry, the planned turn."""
    net = model_policy(MLP(N_INPUTS, n_out=5, seed=1))
    d = RuleStart(CornerPolicy('ccw', timing='predict'), net)
    driver = Driver(d, 0.1, 0.5, full_turn_radius=0.35, predict=True)
    assert driver.needs_odom
    r = np.full(BEAMS, np.inf, np.float32)
    left = [k for k in range(BEAMS) if 60.0 <= k * 0.75 <= 120.0]
    r[left] = 0.25                            # the island beside the car, on the left
    driver.on_odom(0.0, 0.0, 0.0, 0.0, 0.1, 0.0)
    driver.on_scan(0.0, r, 0.0, INC)
    vx, wz, decision, reason = driver.command(0.05)
    assert reason == OK and not d.handed      # the rule drives the start
