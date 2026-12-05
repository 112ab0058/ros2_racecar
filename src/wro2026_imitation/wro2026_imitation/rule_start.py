"""
Start with the corner rule, then drive with the network (option D, 2026-11-30). No ROS.

Why: at the start the island right beside the car is not seen yet (black wall closer than
~0.47 m, scan memory still empty). On the 11-28 field the network took that for the island
ending at a corner and went to full lock before moving (clockwise right, counter-clockwise
left) into the wall. Training changes did not fix it in closed loop: removing the memory
points in training fixed the start views but made the first counter-clockwise corner about
8 cm late in the 2-D sim, removing them only beside the car did not fix the start views
(LOGBOOK 11-29/30). The rule knows the start is on a straight and only turns once it sees
where the island ends; in the 2-D sim, rule start + the 11-28 network: 24/24 both ways
(network alone 19/24 and 22/24). On the field the counter-clockwise corners are only a few
mm wider than the car's left full lock, so the network's later corners will still stop now
and then: this only takes the start away from it.

RuleStart(rule, net) is a policy for policy.Driver: the rule (corner.CornerPolicy) decides
until it has finished its first corner (turned and settled, back in state follow), then net
(policy.model_policy) decides every scan. The hand-over is logged in the rule's events.
A corner left half way by 重置 (the rule back in follow, Ray drives it by hand) is not one
the rule finished: until 2026-12-05 the network took over on the next scan (code review).
"""
from .corner import FOLLOW, SETTLE
from .features import curvature_of, scan_features, with_curvature

NETWORK = 'network'      # state after the hand-over (policy.CORNER_TEXT)


class RuleStart:
    """Corner rule until the first corner is done, then the network."""

    takes_ranges = True
    takes_side = True

    def __init__(self, rule, net):
        """rule: a CornerPolicy; net: decide(features) from policy.model_policy."""
        self.rule = rule
        self.net = net
        self.unseen = getattr(net, 'unseen', False)
        self.curvature = getattr(net, 'curvature', False)   # the net takes it (2026-12-04)
        self.k_now = 0.0            # the car's curvature (1/m), as Driver.on_odom
        self.handed = False
        self.settled = False        # the rule ended a turn itself (state settle)

    @property
    def events(self):
        """Return the rule's (driven distance, state) log, with the hand-over."""
        return self.rule.events

    @property
    def corners(self):
        """Return how many corners the rule turned (no counting after the hand-over)."""
        return self.rule.corners

    @property
    def direction(self):
        """Return which way the rule turns: 'ccw', 'cw' or None until auto decided."""
        return self.rule.direction

    @property
    def state(self):
        """Return the rule's state, or NETWORK after the hand-over."""
        return NETWORK if self.handed else self.rule.state

    def on_odom(self, x, y, yaw, vx=None, wz=None):
        """Pass the pose on to the rule; keep the curvature for the network."""
        self.rule.on_odom(x, y, yaw, vx, wz)
        self.k_now = curvature_of(vx, wz, self.k_now)

    def planned_turn(self):
        """Return the rule's turn in progress (Driver's predicted stop), none after."""
        return None if self.handed else self.rule.planned_turn()

    def turn_path(self):
        """Return the rule's predicted rest of the turn (Driver's predicted stop), none after."""
        return None if self.handed else self.rule.turn_path()

    def reset(self):
        """Restart the rule in follow after the phone's 重置 (not after the hand-over)."""
        if not self.handed:
            self.rule.reset()

    def __call__(self, ranges, angle_min, angle_increment, side=None):
        """Decide from one filled scan: (label, probabilities or None); side: see corner."""
        if self.handed:
            x = scan_features(ranges, unseen=self.unseen)
            return self.net(with_curvature(x, self.k_now) if self.curvature else x)
        label, probs = self.rule(ranges, angle_min, angle_increment, side)
        if self.rule.state == SETTLE:
            self.settled = True
        if self.settled and self.rule.corners >= 1 and self.rule.state == FOLLOW:
            self.handed = True
            self.rule.events.append((round(self.rule.odo, 3), 'handed to the network'))
        return label, probs
