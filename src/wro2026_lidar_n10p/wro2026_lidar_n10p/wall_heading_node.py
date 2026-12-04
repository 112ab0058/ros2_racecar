"""
The gyro's scale measured on the field's walls -> an absolute heading for the EKF.

READ ONLY: subscribes and publishes topics, never touches hardware. The method, why and
the checks are in wall_heading.py (FIELD_REVIEW A5, 2026-11-30).

  /odometry/filtered  its first message: the EKF's heading (the frame of the heading)
  /imu/data           gyro z, the EKF's yaw rate, integrated here
  /scan               real lidar returns (not /scan_filled: its remembered points are
                      placed with the EKF's heading, which this corrects)
  -> /wall_heading    geometry_msgs/PoseWithCovarianceStamped, frame odom, yaw only (the
                      EKF fuses it as pose0, config/ekf.yaml of wro2026_bringup): the gyro
                      heading with the day's scale error taken out, from the moment it is
                      known (two straights seen again a lap later) and trusted; nothing
                      otherwise (the EKF then has the gyro alone, as before)
  -> /diagnostics     wall_heading: scale error, scans used and why others were not

Started by wro2026_bringup drive_map.launch.py (wall_heading:=true), so orin_auto.sh runs
have it and the bag records /wall_heading.
"""
import math

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import Imu, LaserScan

from .wall_heading import WallHeading

PARAMETERS = [
    ('scan_topic', 'scan', 'raw lidar scan'),
    ('imu_topic', '/imu/data', 'gyro (the EKF yaw rate input)'),
    ('odom_topic', '/odometry/filtered', 'EKF output: its first heading starts ours'),
    ('out_topic', 'wall_heading', 'absolute heading for the EKF (pose0)'),
    ('frame_id', 'odom', "the EKF's world_frame"),
    ('rate', 10.0, 'Hz; heading messages once the scale error is known'),
    ('yaw_std_deg', 0.5, 'deg; the heading message variance is its square'),
    ('laser_x', 0.13, 'm; lidar in front of base_link (urdf laser_link)'),
    ('near', 0.3, 'm; returns closer than this are not used (black walls: none < 0.3)'),
    ('far', 4.0, 'm; returns farther than this are not used (the WRO field is 3 m)'),
    ('max_rate', 0.1, 'rad/s; scans taken while the car turns faster are not used'),
]


def _seconds(stamp):
    return stamp.sec + 1e-9 * stamp.nanosec


class WallHeadingNode(Node):
    """ROS wiring around WallHeading."""

    def __init__(self):
        """Declare parameters, subscribe and publish."""
        super().__init__('wall_heading')
        self.p = {n: self.declare_parameter(n, d).value for n, d, _ in PARAMETERS}
        self.wh = WallHeading(laser_x=float(self.p['laser_x']), near=float(self.p['near']),
                              far=float(self.p['far']), max_rate=float(self.p['max_rate']))
        self.pub = self.create_publisher(PoseWithCovarianceStamped, self.p['out_topic'], 10)
        self.diag_pub = self.create_publisher(DiagnosticArray, 'diagnostics', 10)
        self.create_subscription(Odometry, self.p['odom_topic'], self._odom, 20)
        self.create_subscription(Imu, self.p['imu_topic'], self._imu, 50)
        self.create_subscription(LaserScan, self.p['scan_topic'], self._scan, 10)
        self.create_timer(1.0 / float(self.p['rate']), self._publish)
        self.create_timer(1.0, self._diagnostics)
        self.k_logged = None
        self.get_logger().info('%s + %s + %s -> %s (READ ONLY)' % (
            self.p['scan_topic'], self.p['imu_topic'], self.p['odom_topic'],
            self.p['out_topic']))

    def _odom(self, msg):
        if self.wh.yaw is None:
            q = msg.pose.pose.orientation
            self.wh.start(math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                                     1.0 - 2.0 * (q.y * q.y + q.z * q.z)))

    def _imu(self, msg):
        self.wh.on_gyro(_seconds(msg.header.stamp), msg.angular_velocity.z)

    def _scan(self, msg):
        # the stamp is when the scan was complete: its middle is half a turn earlier
        t = _seconds(msg.header.stamp) - 0.5 * max(msg.scan_time, 0.0)
        self.wh.on_scan(t, msg.ranges, msg.angle_min, msg.angle_increment)
        if self.wh.k is not None and (self.k_logged is None
                                      or abs(self.wh.k - self.k_logged) > 0.0005):
            self.k_logged = self.wh.k
            self.get_logger().info('gyro scale error from the walls: %+.3f %% (%d scans)'
                                   % (100.0 * self.wh.k, self.wh.counts['used']))

    def _publish(self):
        now = self.get_clock().now()
        yaw = self.wh.heading(now.nanoseconds * 1e-9)
        if yaw is None:
            return
        msg = PoseWithCovarianceStamped()
        msg.header.stamp = now.to_msg()
        msg.header.frame_id = self.p['frame_id']
        msg.pose.pose.orientation.z = math.sin(yaw / 2.0)
        msg.pose.pose.orientation.w = math.cos(yaw / 2.0)
        cov = [0.0] * 36
        for i in range(5):
            cov[7 * i] = 1e6                  # x, y, z, roll, pitch: not measured
        cov[35] = math.radians(float(self.p['yaw_std_deg'])) ** 2
        msg.pose.covariance = cov
        self.pub.publish(msg)

    def _diagnostics(self):
        st = DiagnosticStatus(name='wall_heading', hardware_id='lidar+gyro')
        k = self.wh.k
        st.level = DiagnosticStatus.OK
        st.message = ('scale error %+.3f %%' % (100.0 * k) if k is not None
                      else 'not trusted (fit %+.3f %%, residual %.2f deg): gyro alone' % (
                          100.0 * self.wh.k_fit, math.degrees(self.wh.resid))
                      if self.wh.k_fit is not None
                      else 'measuring (needs two straights seen again a lap later)')
        values = {'scale_error_percent': '' if k is None else '%.4f' % (100.0 * k),
                  'straights': str(len(self.wh.straights)),
                  'fit_residual_deg': '' if self.wh.resid is None
                  else '%.2f' % math.degrees(self.wh.resid)}
        values.update({'scans_' + n: str(v) for n, v in self.wh.counts.items()})
        st.values = [KeyValue(key=a, value=b) for a, b in values.items()]
        arr = DiagnosticArray()
        arr.header.stamp = self.get_clock().now().to_msg()
        arr.status = [st]
        self.diag_pub.publish(arr)


def main():
    """Entry point."""
    rclpy.init()
    node = WallHeadingNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):   # Ctrl+C, or SIGTERM (launch)
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
