"""
Drive from /scan with the imitation network, or with the keep-centred baseline.

    ros2 run wro2026_imitation bc_node --ros-args -p model:=$HOME/r550_map/model.npz
    ros2 run wro2026_imitation bc_node --ros-args -p policy:=center
    ros2 run wro2026_imitation bc_node --ros-args -p policy:=corner -p direction:=ccw \
        -r scan:=scan_filled                      (orin_auto.sh; needs scan_memory_node)

By default (publish_cmd false) it only shows what it WOULD do on bc/decision and
never publishes /cmd_vel: safe next to sensors.launch.py, the motors cannot turn.

With publish_cmd true it also publishes /cmd_vel at a fixed rate from a timer
(like teleop_node). It never touches the serial port: only base_node with
enable_commands:=true moves the car, and base_node's limits and 0.3 s timeout
still apply. policy.Driver's rules come first (too close -> latched stop, no or
bad scan -> stop). Ctrl+C, kill -INT and kill -TERM publish a few zeros, then exit.

Speed and turn radius default to the ones of the recordings (stored in the model
by bc_train), so left / right drive the curves the network learned from. Not quite
for every model: straight_trim (on by default since 2026-12-04) sends straight as a
small right curvature, which models recorded before (wz 0) never saw, and models
without a left full lock radius get 0.315 m, though they were recorded at 0.35 m.

policy corner (corner.py, Ray's corner technique) also uses full lock
(full_turn_radius) and odometry (odom_topic, the EKF); without fresh odometry
it stops. It needs the filled scan (scan_memory_node), so remap scan:=scan_filled.
policy model with rule_start (default, 2026-11-30): the corner rule (direction, timing,
corner_ahead, entry_offset, turn_deg) drives the start and the first corner, then the network
(rule_start.py: at the start the island beside the car is not seen yet, and the network
took that for a corner on the 11-28 field). It then needs odometry and the filled scan too.
cmd_topic:=bc/cmd_vel publishes the commands there instead of cmd_vel: then only
the phone page's 自動 hold button passes them on (web_teleop_node auto_topic).

Publishes:
  bc/decision  std_msgs/Int8               -1 stop, 0 left, 1 straight, 2 right,
                                           3 full left, 4 full right
  bc/state     std_msgs/String             one Chinese line for the phone: what it does
                                           and why (too close: where), nearest point;
                                           first the self-check if it failed (lidar
                                           returns inside the car on the first scans,
                                           policy.BodyCheck; log line SELFCHECK)
  bc/probs     std_msgs/Float32MultiArray  network output for each scan (policy model)
  cmd_vel      geometry_msgs/Twist         only with publish_cmd true (topic cmd_topic)
Subscribes (besides scan and odometry):
  bc/reset     std_msgs/Empty              the phone page's 重置 (web_teleop_node): unlatch a
                                           too_close stop if the newest scan is clear
                                           (policy.Driver.reset); corner then starts again
                                           in follow
"""
import collections
import math
import signal
import sys
import time

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Empty, Float32MultiArray, Int8, String

from .corner import CornerPolicy, driven_for, FULL_LEFT, FULL_RIGHT, straight_trim_start
from .features import LABELS
from .model import MLP
from .policy import (BodyCheck, center_policy, check_model, Driver, model_policy, OK,
                     state_text, STOP, stop_kind)
from .rule_start import RuleStart
from .turn_predict import FULL_LOCK_LEFT, FULL_LOCK_RIGHT

# name, default, description
PARAMETERS = [
    ('policy', 'model', "'model' = network from bc_train, 'center' = keep-centred baseline, "
                        "'corner' = Ray's corner technique (corner.py)"),
    ('model', '', 'model file from bc_train (policy model); it also gives speed and radii'),
    ('rule_start', True, 'model: the corner rule (direction, timing, ...) drives the start and '
                         'the first corner, then the network (rule_start.py, 2026-11-30); '
                         'needs odometry and the filled scan'),
    ('publish_cmd', False, 'false = only bc/decision, no /cmd_vel; true = drive'),
    ('speed', 0.0, 'm/s; 0.0 = speed of the recordings (model) or 0.1 (center)'),
    ('turn_radius', 0.0, 'm; small turns. 0.0 = radius of the recordings (model), 0.75 '
                         '(corner, 2026-12-04: smoother straights than 0.5) or 0.5 (center)'),
    ('straight_trim', True, 'straight drives straight: sent as a small right curvature that '
                            'learns the left drift on the way (Driver straight_trim, '
                            '2026-12-04); false = wz 0 (drifts ~1 deg left)'),
    ('max_speed', 0.15, 'refuse to start above this speed (m/s)'),
    ('min_turn_radius', FULL_LOCK_LEFT, 'refuse to start below this commanded radius (m); the '
                                        'firmware of 2026-12-01: left full lock 0.315 m '
                                        '(0.362 m driven), right 0.35 m (0.292 m driven)'),
    ('min_turn_radius_right', FULL_LOCK_RIGHT, 'refuse to start with a right full lock below '
                                               'this (m): the firmware rejects right turns '
                                               'under 0.35 m'),
    ('executed_topic', '/cmd_vel_out', 'what base_node executed: the straight trim learns '
                                       'only while that is the straight of this node; empty = '
                                       'always (dry runs and key driving then teach it too)'),
    ('stop_margin', 0.04, 'stop (latched until the phone 重置 finds a clear scan) when a '
                          'lidar point is this close to the car (m)'),
    ('memory_marks', False, 'true = the scan is scan_memory_node output: intensity 1 or 2 marks '
                            'remembered points, which use memory_margin instead'),
    ('memory_margin', 0.0, 'stop margin for remembered points (m); they are up to ~1.7 cm '
                           'off, 0.0 = only inside the car outline itself'),
    ('predict_stop', False, 'true = the margins apply along the path ahead (the rest of a '
                            'corner turn, else predict_horizon m), not where the car is now: '
                            'stop only when the car will touch (Driver, 2026-11-26)'),
    ('predict_horizon', 0.05, 'predict_stop: path ahead outside corner turns (m)'),
    ('scan_timeout', 0.3, 'stop when the newest scan is older than this (s)'),
    ('rate', 20.0, 'bc/decision and cmd_vel messages per second'),
    ('front_dist', 0.5, 'center: turn to the open side when the front is closer (m)'),
    ('side_margin', 0.05, 'center: steer when one side is this much closer (m)'),
    ('direction', 'ccw', "corner: 'ccw' turns left at corners, 'cw' right, 'auto' = the "
                         'side whose wall ends first at the first corner'),
    ('timing', 'predict', "corner: when to go full lock: 'predict' = predicted turn "
                          "(turn_predict.py; the field since 2026-11-26), 'ahead' = "
                          'corner_ahead (the field runs until 2026-11-20; replays only)'),
    ('corner_ahead', 0.11, "corner, timing 'ahead': full lock when the inner wall ends this "
                           'far ahead (m)'),
    ('laps', 0, 'corner: after this many laps (360 deg of heading each) stop at the start '
                'for good; 0 = never'),
    ('entry_offset', 0.05, 'corner: before a corner aim this far towards the outer wall (m)'),
    ('turn_deg', 90.0, 'corner: heading a turn ends with, from the walls before it (deg)'),
    ('full_turn_radius', FULL_LOCK_RIGHT, 'radius of right full lock (m), >= '
                                          'min_turn_radius_right; policy model uses the radius '
                                          'of the recordings when the model has it'),
    ('full_turn_radius_left', FULL_LOCK_LEFT, 'radius of left full lock (m), >= min_turn_radius; '
                                              '0.0 = full_turn_radius. 2026-12-02 floor: 0.315 m '
                                              'commanded drives 0.362 m (0.35 m drove 0.399 m)'),
    ('odom_topic', '/odometry/filtered', 'corner: odometry (EKF, gyro heading)'),
    ('cmd_topic', 'cmd_vel', "where publish_cmd goes; 'bc/cmd_vel' = only via the phone"),
]


class BcNode(Node):
    """See the module docstring."""

    def __init__(self):
        super().__init__('bc_node')
        p = {name: self.declare_parameter(name, default).value
             for name, default, _ in PARAMETERS}
        speed, radius = p['speed'], p['turn_radius']
        full_radius = p['full_turn_radius']
        model_left = None
        about = ''
        if p['policy'] == 'model':
            if not p['model']:
                raise ValueError('policy model needs model:=<file from bc_train>')
            model, meta = MLP.load(p['model'])
            check_model(model, meta)
            decide = model_policy(model)
            speed = speed or meta.get('speed') or 0.0
            radius = radius or meta.get('turn_radius') or 0.0
            # full lock: the recordings' radius, as speed and turn radius (2026-11-25);
            # right and left apart since 2026-12-04 (models before: one, both sides 0.35)
            full_radius = meta.get('full_turn_radius') or full_radius
            model_left = meta.get('full_turn_radius_left')
            about = (' (%s, %d labels, trained %s from %s, %s samples, validation %.0f %%%s)'
                     % (p['model'], len(meta.get('labels', ())), meta.get('trained', '?'),
                        meta.get('source', 'hand'), meta.get('samples', '?'),
                        100.0 * meta.get('val_accuracy', float('nan')),
                        ', curvature input' if decide.curvature else ''))
        elif p['policy'] == 'center':
            decide = center_policy(p['front_dist'], p['side_margin'])
            speed, radius = speed or 0.1, radius or 0.5
        elif p['policy'] == 'corner':
            speed, radius = speed or 0.1, radius or 0.75
            decide = None                      # the rule: below, once the radii are known
        else:
            raise ValueError("policy must be 'model', 'center' or 'corner', not %r"
                             % p['policy'])
        if not 0.0 < speed <= p['max_speed']:
            raise ValueError('speed %.3f m/s is not in (0, max_speed %.2f]; set speed:='
                             % (speed, p['max_speed']))
        full_left = p['full_turn_radius_left'] or full_radius
        if p['policy'] == 'model' and model_left:
            full_left = model_left
        # 1 mm tolerance: a recorded full lock is 0.1 / 0.2857 = 0.35 m give or take rounding
        if min(radius, full_radius, full_left) < p['min_turn_radius'] - 1e-3:
            raise ValueError('turn radius %.2f / %.2f / %.3f m is below min_turn_radius %.3f'
                             % (radius, full_radius, full_left, p['min_turn_radius']))
        if full_radius < p['min_turn_radius_right'] - 1e-3:
            raise ValueError('right full lock %.3f m is below min_turn_radius_right %.3f (a '
                             'model trained on recordings with left full locks only?)'
                             % (full_radius, p['min_turn_radius_right']))
        full_radius = max(full_radius, p['min_turn_radius'])
        full_left = max(full_left, p['min_turn_radius'])
        # what the car drives for each label at these radii (measured table, corner.py),
        # for the rule's predictions and the predicted stop alike
        driven = driven_for(radius, full_radius, full_left, trimmed=bool(p['straight_trim']))

        def rule(**kw):
            return CornerPolicy(p['direction'], corner_ahead=p['corner_ahead'],
                                turn_deg=p['turn_deg'], entry_offset=p['entry_offset'],
                                timing=p['timing'], speed=speed, driven=driven, **kw)
        if p['policy'] == 'corner':
            decide = rule(stop_after_laps=int(p['laps']))
        elif p['policy'] == 'model' and p['rule_start']:
            decide = RuleStart(rule(), decide)
            about += ('; the corner rule (%s, timing %s) drives the start and the first '
                      'corner' % (p['direction'], p['timing']))
        self.driver = Driver(decide, speed, radius, p['stop_margin'], p['scan_timeout'],
                             full_radius, p['memory_margin'],
                             predict=bool(p['predict_stop']),
                             horizon=p['predict_horizon'],
                             full_turn_radius_left=full_left, driven=driven,
                             straight_trim=straight_trim_start() if p['straight_trim'] else None,
                             trim_executed=bool(p['executed_topic']))
        self.memory_marks = bool(p['memory_marks'])
        self.policy = decide
        self.events_seen = 0
        self.publish_cmd = bool(p['publish_cmd'])
        self.counts = collections.Counter()
        self.last_reason = None
        # self-check of the first scans: lidar returns inside the car (policy.BodyCheck)
        self.body = BodyCheck()
        self.odo, self.last_xy = 0.0, None   # metres driven (odometry), for it

        self.decision_pub = self.create_publisher(Int8, 'bc/decision', 10)
        self.probs_pub = self.create_publisher(Float32MultiArray, 'bc/probs', 10)
        self.state_pub = self.create_publisher(String, 'bc/state', 10)
        # why the car stands, one code ('' while driving) for the phone page (policy.stop_kind)
        self.stop_pub = self.create_publisher(String, 'bc/stop', 10)
        self.cmd_pub = (self.create_publisher(Twist, p['cmd_topic'], 10)
                        if self.publish_cmd else None)
        self.create_subscription(LaserScan, 'scan', self._on_scan, qos_profile_sensor_data)
        if self.driver.needs_odom:
            self.create_subscription(Odometry, p['odom_topic'], self._on_odom, 20)
        if self.driver.trim is not None and p['executed_topic']:
            self.create_subscription(Twist, p['executed_topic'], self._on_executed, 20)
        self.create_subscription(Empty, 'bc/reset', self._on_reset, 10)
        self.create_timer(1.0 / p['rate'], self._tick)
        mode = ('PUBLISHING %s (base_node with enable_commands moves the car)' % p['cmd_topic']
                if self.publish_cmd else 'DRY RUN: bc/decision only, no /cmd_vel')
        policy = p['policy'] + about
        if p['policy'] == 'corner':
            policy += ' (%s, timing %s%s, %s)' % (
                p['direction'], p['timing'],
                ', corner_ahead %.3f m' % p['corner_ahead'] if p['timing'] == 'ahead' else '',
                'stop after %d laps' % p['laps'] if p['laps'] else 'no lap limit')
        stop = ('when the path ahead (corner turn or %.2f m) touches' % p['predict_horizon']
                if p['predict_stop'] else 'by the outline where the car is')
        self.get_logger().warn('%s; policy %s, speed %.3f m/s, turn radius %.2f m, full lock '
                               '%.3f m left / %.2f m right; too_close %s, margins %.3f m '
                               'measured / %.3f m remembered; %s' % (
                                   mode, policy, speed, radius,
                                   full_left, full_radius,
                                   stop, p['stop_margin'], p['memory_margin'],
                                   'straight trim from %+.3f 1/m' % self.driver.trim
                                   if self.driver.trim is not None else 'no straight trim'))
        self.trim_logged = self.driver.trim

    def _on_odom(self, msg):
        q = msg.pose.pose.orientation
        xy = (msg.pose.pose.position.x, msg.pose.pose.position.y)
        if self.last_xy is not None:
            self.odo += math.hypot(xy[0] - self.last_xy[0], xy[1] - self.last_xy[1])
        self.last_xy = xy
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.driver.on_odom(time.monotonic(), msg.pose.pose.position.x,
                            msg.pose.pose.position.y, yaw, msg.twist.twist.linear.x,
                            msg.twist.twist.angular.z)

    def _on_executed(self, msg):
        self.driver.on_executed(time.monotonic(), msg.linear.x, msg.angular.z)

    def _on_scan(self, msg):
        remembered = side = None
        if self.memory_marks and len(msg.intensities) == len(msg.ranges):
            remembered = [v >= 1.0 for v in msg.intensities]
            # scan_memory_node: 3 = the camera's side points (only fill gaps, read the wall
            # ~4 cm short): the corner rule sees them, the stop and room checks do not
            side = [v >= 3.0 for v in msg.intensities]
        self.driver.on_scan(time.monotonic(), msg.ranges, msg.angle_min, msg.angle_increment,
                            remembered, side)
        started = self.body.started
        if self.body.on_scan(msg.ranges, msg.angle_min, msg.angle_increment, remembered,
                             self.odo):  # orin_auto.sh and the launcher page show this line
            self.get_logger().warn('SELFCHECK FAILED: %s' % self.body.text())
        elif self.body.started and not started and not self.body.failed:
            self.get_logger().info('SELFCHECK ok: no lidar return inside the car outline '
                                   'on the first %d scans (checked all run)' % self.body.seen)
        if self.driver.probs is not None:
            self.probs_pub.publish(Float32MultiArray(data=[float(v) for v in self.driver.probs]))

    def _on_reset(self, msg):
        done, why = self.driver.reset(time.monotonic())
        if done and hasattr(self.policy, 'reset'):
            self.policy.reset()
        self.get_logger().warn('reset from the phone: %s' % why)

    def _tick(self):
        vx, wz, decision, reason = self.driver.command(time.monotonic())
        self.decision_pub.publish(Int8(data=decision))
        events = getattr(self.policy, 'events', [])
        for odo, state in events[self.events_seen:]:
            self.get_logger().info('corner policy: %s at %.2f m (corners %d)'
                                   % (state, odo, self.policy.corners))
        self.events_seen = len(events)
        direction = ((self.policy.direction or 'auto')
                     if hasattr(self.policy, 'direction') else None)
        policy_state = getattr(self.policy, 'state', None)
        text = state_text(reason, self.driver, policy_state,
                          getattr(self.policy, 'corners', 0), direction)
        if self.body.failed:             # failed: say so first, for the rest of the run
            text = self.body.text() + '｜' + text
        self.state_pub.publish(String(data=text))
        self.stop_pub.publish(String(data=stop_kind(reason, policy_state)))
        if self.publish_cmd:
            self.publish(vx, wz)
        self.counts[decision] += 1
        trim = self.driver.trim
        if trim is not None and abs(trim - self.trim_logged) >= 0.02:
            self.get_logger().info('straight trim %+.3f 1/m (learnt on the straights)' % trim)
            self.trim_logged = trim
        if reason != self.last_reason:     # rclpy: one severity per logging call site
            if reason == OK:
                self.get_logger().info('state: ok')
            else:
                self.get_logger().warn('state: %s (%s)' % (reason, text))
            self.last_reason = reason

    def publish(self, vx, wz):
        """Publish one /cmd_vel (zeros if a value is not finite)."""
        if not (math.isfinite(vx) and math.isfinite(wz)):
            vx = wz = 0.0
        msg = Twist()
        msg.linear.x = float(vx)
        msg.angular.z = float(wz)
        self.cmd_pub.publish(msg)

    def finish(self):
        """Publish a few zeros (if driving) and print how often each decision was made."""
        if self.publish_cmd and rclpy.ok():
            for _ in range(5):
                self.publish(0.0, 0.0)
                time.sleep(0.05)
        total = max(sum(self.counts.values()), 1)
        names = {**dict(enumerate(LABELS)), FULL_LEFT: 'full left', FULL_RIGHT: 'full right',
                 STOP: 'stop'}
        print('bc_node decisions: ' + ', '.join(
            '%s %.0f %%' % (names[k], 100.0 * self.counts[k] / total)
            for k in (0, 1, 2, FULL_LEFT, FULL_RIGHT, STOP)) + ' (%d ticks)' % total
            + ('; straight trim %+.3f 1/m' % self.driver.trim
               if self.driver.trim is not None else ''), flush=True)


def _interrupt(signum, frame):
    raise KeyboardInterrupt


def main(args=None):
    """Entry point."""
    # Our own SIGINT / SIGTERM handling, so the final zeros can still be published.
    # Installed explicitly: a program started in the background by a script inherits
    # "ignore SIGINT", and then Ctrl+C / kill -INT did nothing (WSL, 2026-11-10).
    # The 20 Hz timer wakes spin(), so the handler runs within 0.05 s.
    signal.signal(signal.SIGINT, _interrupt)
    signal.signal(signal.SIGTERM, _interrupt)
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    try:
        node = BcNode()
    except Exception as e:  # missing or wrong model, bad parameter: nothing was published
        print('bc_node: %s' % e, file=sys.stderr, flush=True)
        rclpy.try_shutdown()
        return 1
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.finish()
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
