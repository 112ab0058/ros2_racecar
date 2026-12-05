"""
/scan + odometry -> /scan_filled: the lidar's near blind beams filled from memory.

READ ONLY: subscribes and publishes topics, never touches hardware. See scan_memory.py
for the rules. Measured beams have intensity 0.0, beams filled from lidar memory 1.0,
from camera memory 2.0 and from the camera's side points 3.0 (beyond camera_bearing_deg:
they keep the walls whole for the corner rule; bc_node leaves them out of the stop and the
room checks), so a viewer or a policy can tell memory from measurement.

Camera: camera/wall_scan (wro2026_camera_c70 wall_node) wall points go into the same
memory, placed with the odometry pose at the frame's time stamp. Without the camera
node the subscription just stays silent.

Odometry: /odometry/filtered (EKF, heading from the gyro) by default. On the 2026-11-11
field recordings the wheel-only /odom heading smeared the remembered walls in turns;
the EKF heading kept them straight.
"""
import math
import time

from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan

from .scan_memory import PoseHistory, ScanMemory

PARAMETERS = [
    ('scan_in', 'scan', 'raw scan topic'),
    ('scan_out', 'scan_filled', 'output topic'),
    ('odom_topic', '/odometry/filtered', 'odometry (EKF) topic; /odom if no EKF runs'),
    ('camera_topic', 'camera/wall_scan', "camera wall points (wro2026_camera_c70); '' = none"),
    ('camera_max_gap', 0.2, 's; drop a camera frame whose stamp is this far outside the '
     'odometry poses kept (2 s)'),
    ('laser_x', 0.13, 'm; lidar in front of base_link (urdf laser_link)'),
    ('remember_range', 1.2, 'm; returns closer than this are remembered'),
    ('fill_range', 0.6, 'm; only remembered points closer than this fill a beam'),
    ('keep_time', 30.0, 's; forget points older than this (walls do not move; 8 s lost them '
     'while the car waited)'),
    ('keep_dist', 1.0, 'm; forget points stored more than this many metres of driving ago'),
    ('clear_margin', 0.05, 'm; a return this far behind a remembered point clears it'),
    ('camera_clear', 0.01, 'm; the camera seeing the floor this far beyond a remembered '
     'point clears it; < 0.0 (e.g. -1.0) = off'),
    ('camera_bearing_deg', 25.0, 'deg; camera wall points beyond this from straight ahead '
     '(the sides read 4 cm short) only fill gaps, marked intensity 3 so the stop and the '
     'room checks leave them out; < 0.0 (e.g. -1.0) = all count'),
]


class ScanMemoryNode(Node):
    """ROS wiring around ScanMemory."""

    def __init__(self):
        """Declare parameters, create the memory, subscribe and publish."""
        super().__init__('scan_memory')
        self.p = {n: self.declare_parameter(n, d).value for n, d, _ in PARAMETERS}
        keys = ('laser_x', 'remember_range', 'fill_range', 'keep_time', 'keep_dist',
                'clear_margin')
        cam = {k: (None if self.p[k] < 0 else float(self.p[k]))
               for k in ('camera_clear', 'camera_bearing_deg')}
        self.mem = ScanMemory(**{k: float(self.p[k]) for k in keys}, **cam)
        self.history = PoseHistory()
        self.pub = self.create_publisher(LaserScan, self.p['scan_out'], 10)
        self.create_subscription(Odometry, self.p['odom_topic'], self._odom, 20)
        self.create_subscription(LaserScan, self.p['scan_in'], self._scan, 10)
        if self.p['camera_topic']:
            self.create_subscription(LaserScan, self.p['camera_topic'], self._camera, 10)
        self.warned = False
        self.camera_frames = self.camera_dropped = 0
        self.cleared = 0                 # mem.camera_cleared at the last report
        self.spun = 0                    # mem.spin_cleared at the last report
        self.create_timer(10.0, self._report)
        self.get_logger().info('%s + %s + %s -> %s (READ ONLY)' % (
            self.p['scan_in'], self.p['camera_topic'] or '(no camera)', self.p['odom_topic'],
            self.p['scan_out']))

    def _odom(self, msg):
        q = msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        x, y = msg.pose.pose.position.x, msg.pose.pose.position.y
        t = _seconds(msg.header.stamp)
        self.mem.on_odom(x, y, yaw, msg.twist.twist.linear.x, msg.twist.twist.angular.z, t)
        self.history.add(t, x, y, yaw)

    def _camera(self, msg):
        pose = self.history.at(_seconds(msg.header.stamp), self.p['camera_max_gap'])
        if pose is None:
            self.camera_dropped += 1
            return
        self.camera_frames += 1
        self.mem.add_camera(time.monotonic(), msg.ranges, msg.angle_min, msg.angle_increment,
                            pose)

    def _report(self):
        if self.p['camera_topic'] and (self.camera_frames or self.camera_dropped):
            self.get_logger().info('camera frames in the last 10 s: %d used, %d dropped (no '
                                   'odometry at their time); %d remembered points cleared '
                                   'by the camera' % (self.camera_frames, self.camera_dropped,
                                                      self.mem.camera_cleared - self.cleared))
            self.cleared = self.mem.camera_cleared
        self.camera_frames = self.camera_dropped = 0
        if self.mem.spin_cleared > self.spun or self.mem.spinning:
            self.get_logger().warn(
                'odometry turned more than the wheels can (heading not to be trusted: gyro '
                'zero? turned by hand?): memory dropped (%d points in the last 10 s)%s'
                % (self.mem.spin_cleared - self.spun,
                   ', still turning: nothing stored' if self.mem.spinning else ''))
            self.spun = self.mem.spin_cleared

    def _scan(self, msg):
        if self.mem.pose is None and not self.warned:
            self.warned = True
            self.get_logger().warn('no odometry on %s yet: passing scans through unchanged'
                                   % self.p['odom_topic'])
        ranges, mask = self.mem.on_scan(time.monotonic(), msg.ranges, msg.angle_min,
                                        msg.angle_increment)
        out = LaserScan()
        out.header = msg.header
        out.angle_min, out.angle_max = msg.angle_min, msg.angle_max
        out.angle_increment, out.time_increment = msg.angle_increment, msg.time_increment
        out.scan_time, out.range_min, out.range_max = msg.scan_time, msg.range_min, msg.range_max
        out.ranges = [float(r) for r in ranges]
        cam, side = self.mem.filled_by_camera, self.mem.filled_by_side_camera
        out.intensities = [(3.0 if sd else 2.0 if c else 1.0) if m else 0.0
                           for m, c, sd in zip(mask, cam, side)]
        self.pub.publish(out)


def _seconds(stamp):
    return stamp.sec + 1e-9 * stamp.nanosec


def main():
    """Entry point."""
    rclpy.init()
    node = ScanMemoryNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
