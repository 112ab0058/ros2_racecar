"""R550 C30D hardware base node: 20 Hz serial RX/TX, ZUPT + ScanStill, and Safety Gate."""

from __future__ import annotations

import sys
import threading
from typing import Any

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from r550_msgs.msg import SafetyHeartbeat, SafetyStatus
from r550_msgs.srv import ResetEstop
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import BatteryState, Imu, LaserScan
from tf2_ros import TransformBroadcaster

from ._ros_common import (
    apply_safety_param_updates,
    build_safety_gate,
    declare_safety_gate_params,
    make_safety_status_msg,
    node_monotonic_time,
)
from .odom import OdomIntegrator, RateMeter, quaternion_from_yaw
from .protocol import (
    BAUD_RATE,
    DEFAULT_SERIAL_PORT,
    Feedback,
    FeedbackStream,
    encode_command,
    stop_command,
)
from .safety_gate import BLOCK_CMD_TIMEOUT, BLOCK_NONE, BLOCK_NOT_AUTHORIZED, SOURCE_AUTONOMOUS, SOURCE_TELEOP
from .zupt import GyroBias, ScanStill

UNUSED_COVARIANCE = 1.0e6

BASE_PARAMETERS: tuple[tuple[str, Any], ...] = (
    ('port', DEFAULT_SERIAL_PORT),
    ('baud', BAUD_RATE),
    ('odom_frame_id', 'odom'),
    ('base_frame_id', 'base_link'),
    ('imu_frame_id', 'imu_link'),
    ('battery_frame_id', 'base_link'),
    ('publish_tf', True),
    ('odom_max_gap', 0.5),
    ('vx_scale', 1.035),
    ('wz_scale', 1.01),
    ('gyro_scale', 1.0032),
    ('expected_rate', 20.0),
    ('low_battery_warn_voltage', 10.8),
    ('diagnostics_period', 1.0),
    ('odom_pose_covariance_xy', 0.01),
    ('odom_pose_covariance_yaw', 0.05),
    ('odom_twist_covariance_vx', 0.001),
    ('odom_twist_covariance_wz', 0.01),
    ('imu_gyro_covariance', 1.0e-6),
    ('imu_accel_covariance', 1.0e-4),
    ('zupt_enable', True),
    ('zupt_still_time', 1.0),
    ('zupt_time_constant', 5.0),
    ('zupt_max_rate', 0.01),
    ('zupt_scan_topic', '/scan'),
    ('stop_frames_on_exit', 5),
)


class SerialPortWorker:
    """Background serial reader thread over pyserial."""

    def __init__(self, port: str, baud: int, on_frame, on_error, clock_fn) -> None:
        import serial

        self.ser = serial.Serial(port, baud, timeout=0.05)
        self.stream = FeedbackStream()
        self._on_frame = on_frame
        self._on_error = on_error
        self._clock_fn = clock_fn
        self._running = True
        self._thread = threading.Thread(target=self._run, daemon=True)

    def start(self) -> None:
        """Start background serial reading."""
        self._thread.start()

    def _run(self) -> None:
        while self._running:
            try:
                chunk = self.ser.read(self.ser.in_waiting or 1)
            except Exception as exc:
                self._on_error(f'serial read failed: {exc}')
                self._running = False
                return
            if not chunk:
                continue
            now = self._clock_fn()
            for fb in self.stream.feed(chunk):
                self._on_frame(now, fb)

    def write(self, data: bytes) -> None:
        """Write encoded command bytes to serial port."""
        self.ser.write(data)

    def close(self) -> None:
        """Stop reader thread and close serial port."""
        self._running = False
        if self._thread.is_alive():
            self._thread.join(timeout=1.0)
        if self.ser.is_open:
            self.ser.close()


class R550BaseNode(Node):
    """L1 C30D hardware driver enforcing Safety Gate and ZUPT + ScanStill."""

    def __init__(self, node_name: str = 'r550_base', *, parameter_overrides=None) -> None:
        super().__init__(node_name, parameter_overrides=parameter_overrides)
        self._lock = threading.Lock()
        self.p: dict[str, Any] = {
            name: self.declare_parameter(name, default).value
            for name, default in BASE_PARAMETERS
        }
        safety_params = declare_safety_gate_params(self, default_enable_commands=False)
        self.p.update(safety_params)

        if not self.p['port']:
            raise ValueError("parameter 'port' must not be empty")
        if float(self.p['vx_scale']) <= 0.0:
            raise ValueError('vx_scale must be > 0')
        if float(self.p['command_rate']) <= 0.0:
            raise ValueError('command_rate must be > 0')

        self.vx_scale = float(self.p['vx_scale'])
        self.wz_scale = float(self.p['wz_scale'])
        self.gyro_scale = float(self.p['gyro_scale'])

        self.odom = OdomIntegrator(max_gap=float(self.p['odom_max_gap']))
        self.gyro_bias = GyroBias(
            enabled=bool(self.p['zupt_enable']),
            still_time=float(self.p['zupt_still_time']),
            time_constant=float(self.p['zupt_time_constant']),
            max_rate=float(self.p['zupt_max_rate']),
        )
        self.scan_still = ScanStill()
        self.rate = RateMeter(window=2.0)
        self.gate = build_safety_gate(safety_params)

        self._last_frame_time: float | None = None
        self._last_fb: Feedback | None = None
        self._read_error: str | None = None
        self._write_error: str | None = None
        self._frames_sent = 0
        self._ever_commands_enabled = bool(self.gate.enable_commands)
        self._last_block_reason: str | None = None
        self._closed = False

        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.imu_pub = self.create_publisher(Imu, '/imu/data', 10)
        self.imu_raw_pub = self.create_publisher(Imu, '/imu/data_raw', 10)
        self.bat_pub = self.create_publisher(BatteryState, '/battery', 10)
        self.status_pub = self.create_publisher(SafetyStatus, '/safety/status', 10)
        self.diag_pub = self.create_publisher(DiagnosticArray, '/diagnostics', 10)
        self.tf_pub = TransformBroadcaster(self) if bool(self.p['publish_tf']) else None

        scan_topic = str(self.p['zupt_scan_topic'])
        if scan_topic:
            self.create_subscription(LaserScan, scan_topic, self._on_scan, qos_profile_sensor_data)

        self.create_subscription(Twist, '/cmd_vel_teleop', self._on_teleop_cmd, 10)
        self.create_subscription(Twist, '/cmd_vel_nav', self._on_nav_cmd, 10)
        self.create_subscription(SafetyHeartbeat, '/safety/heartbeat', self._on_heartbeat, 10)
        self.create_service(ResetEstop, '/safety/reset_estop', self._on_reset_estop)
        self.add_on_set_parameters_callback(self._on_set_parameters)

        self.serial_worker = SerialPortWorker(
            str(self.p['port']),
            int(self.p['baud']),
            self._on_frame,
            self._on_read_error,
            lambda: node_monotonic_time(self),
        )
        self.serial_worker.start()

        self._cmd_timer = self.create_timer(1.0 / float(self.p['command_rate']), self._command_tick)
        self._diag_timer = self.create_timer(
            float(self.p['diagnostics_period']), self._publish_diagnostics
        )
        self.get_logger().info(
            f"r550_base opened {self.p['port']} @ {self.p['baud']} "
            f"(enable_commands={self.gate.enable_commands})"
        )

    def _on_read_error(self, message: str) -> None:
        self._read_error = message
        try:
            self.get_logger().error(message)
        except Exception:
            print(message, file=sys.stderr, flush=True)

    def _on_scan(self, msg: LaserScan) -> None:
        now = node_monotonic_time(self)
        with self._lock:
            self.scan_still.add(now, msg.ranges)

    def _on_teleop_cmd(self, msg: Twist) -> None:
        with self._lock:
            self.gate.set_cmd(SOURCE_TELEOP, node_monotonic_time(self), msg.linear.x, msg.angular.z)

    def _on_nav_cmd(self, msg: Twist) -> None:
        with self._lock:
            self.gate.set_cmd(
                SOURCE_AUTONOMOUS, node_monotonic_time(self), msg.linear.x, msg.angular.z
            )

    def _on_heartbeat(self, msg: SafetyHeartbeat) -> None:
        with self._lock:
            self.gate.set_heartbeat(
                node_monotonic_time(self),
                msg.mode,
                strict_hold=msg.strict_hold,
                source=msg.source,
            )

    def _on_reset_estop(
        self, req: ResetEstop.Request, resp: ResetEstop.Response
    ) -> ResetEstop.Response:
        with self._lock:
            ok, message = self.gate.reset_estop(req.reason)
        resp.success = ok
        resp.message = message
        return resp

    def _on_set_parameters(self, parameters):
        with self._lock:
            result = apply_safety_param_updates(self.gate, parameters)
            if result.successful and self.gate.enable_commands:
                self._ever_commands_enabled = True
            return result

    def _on_frame(self, now: float, fb: Feedback) -> None:
        with self._lock:
            vx = fb.vx * self.vx_scale
            wz = fb.wz * self.wz_scale
            self.odom.update(now, vx, wz)
            x, y, yaw = self.odom.x, self.odom.y, self.odom.yaw
            gx, gy, gz = self.gyro_bias.update(
                now,
                vx,
                wz,
                fb.gyro_x,
                fb.gyro_y,
                fb.gyro_z,
                scene_still=self.scan_still.still(now),
            )
            gyro = (gx, gy, gz * self.gyro_scale)
            self.gate.set_voltage(now, fb.voltage)
            self.rate.tick(now)
            self._last_frame_time = now
            self._last_fb = fb

        stamp = self.get_clock().now().to_msg()
        try:
            self._publish_odom(stamp, x, y, yaw, vx, wz)
            self._publish_imu(stamp, fb, gyro)
            self._publish_battery(stamp, fb)
        except Exception:
            pass

    def _command_tick(self) -> None:
        now = node_monotonic_time(self)
        with self._lock:
            decision = self.gate.update(now, self._last_frame_time)
            commands_enabled = self.gate.enable_commands
            bias_ready = self.gyro_bias.ready
            bias_z = self.gyro_bias.bias[2]

        if commands_enabled:
            vx_cmd = 0.0 if self._write_error else decision.vx / self.vx_scale
            wz_cmd = 0.0 if self._write_error else decision.wz / self.vx_scale
            frame = encode_command(vx_cmd, wz_cmd)
            try:
                self.serial_worker.write(frame)
                self._frames_sent += 1
            except Exception as exc:
                if not self._write_error:
                    self._write_error = f'serial write failed: {exc}'
                    self.get_logger().error(self._write_error)

        stamp = self.get_clock().now().to_msg()
        self.status_pub.publish(
            make_safety_status_msg(
                stamp, decision, gyro_bias_ready=bias_ready, gyro_bias_z=bias_z
            )
        )
        if decision.block_reason != self._last_block_reason:
            self.get_logger().info(
                f'safety_gate state: mode={decision.mode} source={decision.active_source} '
                f'block={decision.block_reason}'
            )
            self._last_block_reason = decision.block_reason

    def _publish_odom(self, stamp, x: float, y: float, yaw: float, vx: float, wz: float) -> None:
        qx, qy, qz, qw = quaternion_from_yaw(yaw)
        msg = Odometry()
        msg.header.stamp = stamp
        msg.header.frame_id = str(self.p['odom_frame_id'])
        msg.child_frame_id = str(self.p['base_frame_id'])
        msg.pose.pose.position.x = x
        msg.pose.pose.position.y = y
        msg.pose.pose.orientation.x = qx
        msg.pose.pose.orientation.y = qy
        msg.pose.pose.orientation.z = qz
        msg.pose.pose.orientation.w = qw
        msg.twist.twist.linear.x = vx
        msg.twist.twist.angular.z = wz

        pose_cov = [0.0] * 36
        pose_cov[0] = pose_cov[7] = float(self.p['odom_pose_covariance_xy'])
        pose_cov[14] = pose_cov[21] = pose_cov[28] = UNUSED_COVARIANCE
        pose_cov[35] = float(self.p['odom_pose_covariance_yaw'])

        twist_cov = [0.0] * 36
        twist_cov[0] = twist_cov[7] = float(self.p['odom_twist_covariance_vx'])
        twist_cov[14] = twist_cov[21] = twist_cov[28] = UNUSED_COVARIANCE
        twist_cov[35] = float(self.p['odom_twist_covariance_wz'])

        msg.pose.covariance = pose_cov
        msg.twist.covariance = twist_cov
        self.odom_pub.publish(msg)

        if self.tf_pub is not None:
            tf_msg = TransformStamped()
            tf_msg.header.stamp = stamp
            tf_msg.header.frame_id = str(self.p['odom_frame_id'])
            tf_msg.child_frame_id = str(self.p['base_frame_id'])
            tf_msg.transform.translation.x = x
            tf_msg.transform.translation.y = y
            tf_msg.transform.rotation.x = qx
            tf_msg.transform.rotation.y = qy
            tf_msg.transform.rotation.z = qz
            tf_msg.transform.rotation.w = qw
            self.tf_pub.sendTransform(tf_msg)

    def _publish_imu(self, stamp, fb: Feedback, gyro: tuple[float, float, float]) -> None:
        msg = Imu()
        msg.header.stamp = stamp
        msg.header.frame_id = str(self.p['imu_frame_id'])
        msg.orientation_covariance[0] = -1.0
        msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z = gyro
        msg.linear_acceleration.x = fb.accel_x
        msg.linear_acceleration.y = fb.accel_y
        msg.linear_acceleration.z = fb.accel_z
        g_cov = float(self.p['imu_gyro_covariance'])
        a_cov = float(self.p['imu_accel_covariance'])
        msg.angular_velocity_covariance[0] = msg.angular_velocity_covariance[4] = g_cov
        msg.angular_velocity_covariance[8] = g_cov
        msg.linear_acceleration_covariance[0] = msg.linear_acceleration_covariance[4] = a_cov
        msg.linear_acceleration_covariance[8] = a_cov
        self.imu_pub.publish(msg)

        msg.angular_velocity.x = fb.gyro_x
        msg.angular_velocity.y = fb.gyro_y
        msg.angular_velocity.z = fb.gyro_z
        self.imu_raw_pub.publish(msg)

    def _publish_battery(self, stamp, fb: Feedback) -> None:
        msg = BatteryState()
        msg.header.stamp = stamp
        msg.header.frame_id = str(self.p['battery_frame_id'])
        msg.voltage = float(fb.voltage)
        nan = float('nan')
        msg.current = msg.charge = msg.capacity = msg.design_capacity = msg.percentage = nan
        msg.power_supply_status = BatteryState.POWER_SUPPLY_STATUS_UNKNOWN
        msg.power_supply_health = BatteryState.POWER_SUPPLY_HEALTH_UNKNOWN
        msg.power_supply_technology = BatteryState.POWER_SUPPLY_TECHNOLOGY_LION
        msg.present = True
        self.bat_pub.publish(msg)

    def _publish_diagnostics(self) -> None:
        now = node_monotonic_time(self)
        with self._lock:
            last_t, fb = self._last_frame_time, self._last_fb
            rate = self.rate.rate(now)
            gaps = self.odom.gaps
            bias_z = self.gyro_bias.bias[2]
            learning = self.gyro_bias.learning
            rezeros = self.gyro_bias.rezeros
            still = self.scan_still.still(now)
            decision = self.gate.last_decision

        stream = self.serial_worker.stream
        age = None if last_t is None else now - last_t
        level, msgs = DiagnosticStatus.OK, []
        if self._read_error:
            level, msgs = DiagnosticStatus.ERROR, [self._read_error]
        elif self._write_error:
            level, msgs = DiagnosticStatus.ERROR, [self._write_error]
        elif age is None or age > float(self.p['feedback_timeout']):
            level, msgs = DiagnosticStatus.ERROR, ['no valid feedback frame']
        else:
            if rate < float(self.p['expected_rate']) / 2.0:
                level = DiagnosticStatus.WARN
                msgs.append(f'low frame rate {rate:.1f} Hz')
            if fb.voltage < float(self.p['low_battery_warn_voltage']):
                level = DiagnosticStatus.WARN
                msgs.append(f'battery low {fb.voltage:.2f} V')
            if decision.block_reason not in (BLOCK_NONE, BLOCK_NOT_AUTHORIZED, BLOCK_CMD_TIMEOUT):
                level = DiagnosticStatus.WARN
                msgs.append(f'safety_gate: {decision.block_reason}')

        status = DiagnosticStatus()
        status.level = level
        status.name = 'r550_base'
        status.hardware_id = 'wheeltec_r550_c30d'
        status.message = '; '.join(msgs) or 'ok'
        values = {
            'port': str(self.p['port']),
            'enable_commands': str(self.gate.enable_commands).lower(),
            'mode': decision.mode,
            'block_reason': decision.block_reason,
            'frame_rate_hz': f'{rate:.1f}',
            'frames_sent': str(self._frames_sent),
            'bad_frames': str(stream.bad_frames),
            'dropped_bytes': str(stream.dropped_bytes),
            'odom_gaps': str(gaps),
            'gyro_bias_z': f'{bias_z:+.6f}',
            'zupt_learning': str(learning),
            'zupt_rezeros': str(rezeros),
            'lidar_scene_still': str(still),
            'battery_v': 'unknown' if fb is None else f'{fb.voltage:.2f}',
            'flag_stop': 'unknown' if fb is None else str(fb.stop_flag),
        }
        status.values = [KeyValue(key=k, value=v) for k, v in values.items()]
        arr = DiagnosticArray()
        arr.header.stamp = self.get_clock().now().to_msg()
        arr.status = [status]
        self.diag_pub.publish(arr)

    def close(self) -> None:
        """Send stop-frame burst if commands were enabled, then close serial port."""
        if self._closed:
            return
        self._closed = True
        self._cmd_timer.cancel()
        self._diag_timer.cancel()
        if (self.gate.enable_commands or self._ever_commands_enabled) and not self._write_error:
            stop_frame = stop_command()
            for _ in range(int(self.p['stop_frames_on_exit'])):
                try:
                    self.serial_worker.write(stop_frame)
                    self.serial_worker.ser.flush()
                except Exception:
                    break
        self.serial_worker.close()


def main(args=None) -> int:
    """Entry point for R550 C30D hardware base node."""
    rclpy.init(args=args)
    try:
        node = R550BaseNode()
    except Exception as exc:
        print(f'r550_base: {exc}', file=sys.stderr, flush=True)
        rclpy.try_shutdown()
        return 1
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.close()
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
