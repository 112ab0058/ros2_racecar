"""Thin ROS 2 read-only node for LSLIDAR N10P (/scan, /scan_echo2, /diagnostics)."""

from __future__ import annotations

import math
import sys
import threading
import time

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from rcl_interfaces.msg import SetParametersResult
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import LaserScan
import serial

from .protocol import (
    BAUD_RATE,
    DEFAULT_BINS,
    DEFAULT_FOOTPRINT_X_MAX_M,
    DEFAULT_FOOTPRINT_X_MIN_M,
    DEFAULT_FOOTPRINT_Y_MAX_M,
    DEFAULT_LASER_X_M,
    DEFAULT_LASER_Y_M,
    DEFAULT_MASK_SECTORS_DEG,
    DEFAULT_RANGE_MAX_M,
    DEFAULT_RANGE_MIN_M,
    DEFAULT_RANGE_OFFSET_M,
    InteriorObstruction,
    PacketStream,
    ScanAssembler,
    check_footprint_interior,
    mask_ranges,
    parse_sectors,
)

DEFAULT_PORT = '/dev/serial/by-id/usb-WCH.CN_USB_Single_Serial_0001-if00'

# (name, default, description) — defaults must stay aligned with config/n10p.yaml.
PARAMETERS = [
    ('port', DEFAULT_PORT, 'N10P serial device path (read-only)'),
    ('baud', BAUD_RATE, 'serial baud rate (460800 for LSLIDAR N10P)'),
    ('frame_id', 'laser_link', 'LaserScan frame_id'),
    ('bins', DEFAULT_BINS, 'fixed beam count per revolution'),
    ('range_min', DEFAULT_RANGE_MIN_M, 'minimum valid range in meters'),
    ('range_max', DEFAULT_RANGE_MAX_M, 'maximum valid range in meters'),
    ('angle_offset_deg', 0.0, 'angular offset in degrees added to lidar zero'),
    ('range_offset_m', DEFAULT_RANGE_OFFSET_M, 'constant distance bias subtracted before limits'),
    ('scan_timeout', 1.0, 'seconds without scan before /diagnostics reports ERROR'),
    ('echo2_topic', 'scan_echo2', 'second-echo LaserScan topic (empty disables)'),
    ('mask_sectors_deg', DEFAULT_MASK_SECTORS_DEG, 'comma-separated start:end ROS deg sectors'),
    ('footprint_check_enabled', True, 'warn on /diagnostics when unmasked beam hits inside footprint'),
    ('footprint_margin_m', 0.0, 'extra margin (m) around chassis footprint for self-check'),
    ('laser_x_m', DEFAULT_LASER_X_M, 'laser_link x offset from base_link (m)'),
    ('laser_y_m', DEFAULT_LASER_Y_M, 'laser_link y offset from base_link (m)'),
    ('footprint_x_min_m', DEFAULT_FOOTPRINT_X_MIN_M, 'rear footprint x bound in base_link (m)'),
    ('footprint_x_max_m', DEFAULT_FOOTPRINT_X_MAX_M, 'front footprint x bound in base_link (m)'),
    ('footprint_y_max_m', DEFAULT_FOOTPRINT_Y_MAX_M, 'lateral |y| footprint bound in base_link (m)'),
]


def _coerce_overrides(raw_overrides) -> list[Parameter] | None:
    if raw_overrides is None:
        return None
    out: list[Parameter] = []
    for item in raw_overrides:
        if isinstance(item, Parameter):
            out.append(item)
        else:
            name, value = item
            out.append(Parameter(name, value=value))
    return out


class LidarNode(Node):
    """Read-only ROS 2 driver wrapping PacketStream, ScanAssembler, and footprint checks."""

    def __init__(self, parameter_overrides=None) -> None:
        super().__init__('r550_lidar', parameter_overrides=_coerce_overrides(parameter_overrides))
        self.p = {name: self.declare_parameter(name, default).value for name, default, _ in PARAMETERS}
        if not self.p['port']:
            raise ValueError("parameter 'port' must not be empty")

        self.lock = threading.Lock()
        self.stream = PacketStream()
        self.scans = self._make_assembler()
        self.mask = parse_sectors(str(self.p['mask_sectors_deg']))

        self.pub = self.create_publisher(LaserScan, '/scan', 10)
        echo2_topic = str(self.p['echo2_topic']).strip()
        self.pub2 = self.create_publisher(LaserScan, echo2_topic, 10) if echo2_topic else None
        self.diag_pub = self.create_publisher(DiagnosticArray, '/diagnostics', 10)

        self.last_scan_time: float | None = None
        self.scan_period: float | None = None
        self.last_obstruction: InteriorObstruction | None = None
        self.read_error: str | None = None
        self.running = True
        self._closed = False

        self.add_on_set_parameters_callback(self._on_set_parameters)
        self.ser = serial.Serial(str(self.p['port']), int(self.p['baud']), timeout=0.05)
        self.create_timer(0.5, self._publish_diagnostics)
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.get_logger().info(f"listening on {self.p['port']} @ {self.p['baud']} (READ ONLY)")
        self.thread.start()

    def _make_assembler(self) -> ScanAssembler:
        return ScanAssembler(
            bins=int(self.p['bins']),
            range_min=float(self.p['range_min']),
            range_max=float(self.p['range_max']),
            offset_deg=float(self.p['angle_offset_deg']),
            range_offset=float(self.p['range_offset_m']),
        )

    def _on_set_parameters(self, params: list[Parameter]) -> SetParametersResult:
        updated = dict(self.p)
        for param in params:
            updated[param.name] = param.value

        try:
            new_mask = parse_sectors(str(updated['mask_sectors_deg']))
            range_offset = float(updated['range_offset_m'])
            margin = float(updated['footprint_margin_m'])
            if not math.isfinite(range_offset):
                return SetParametersResult(successful=False, reason='range_offset_m must be finite')
            if not math.isfinite(margin) or margin < 0.0:
                return SetParametersResult(successful=False, reason='footprint_margin_m must be >= 0')
        except Exception as exc:
            return SetParametersResult(successful=False, reason=str(exc))

        with self.lock:
            self.p = updated
            self.mask = new_mask
            self.scans.range_offset = range_offset
            self.scans.range_min = float(updated['range_min'])
            self.scans.range_max = float(updated['range_max'])
            self.scans.offset_deg = float(updated['angle_offset_deg'])
        return SetParametersResult(successful=True)

    def _run(self) -> None:
        while self.running:
            try:
                waiting = self.ser.in_waiting
                chunk = self.ser.read(waiting if waiting > 0 else 1)
            except Exception as exc:
                if self.running:
                    self.read_error = f'serial read failed: {exc}'
                self.running = False
                return
            if not chunk:
                continue
            for pkt in self.stream.feed(chunk):
                with self.lock:
                    ranges = self.scans.add(pkt)
                    if ranges is not None:
                        intensities = list(self.scans.intensities or ())
                        ranges2 = list(self.scans.ranges2 or ()) if self.scans.ranges2 else None
                        intensities2 = list(self.scans.intensities2 or ()) if self.scans.intensities2 else None
                        snapshot = dict(self.p)
                        mask = list(self.mask)
                if ranges is not None:
                    self._publish_scan(ranges, intensities, ranges2, intensities2, snapshot, mask)

    def _publish_scan(
        self,
        ranges: list[float],
        intensities: list[float],
        ranges2: list[float] | None,
        intensities2: list[float] | None,
        params: dict,
        mask: list[tuple[float, float]],
    ) -> None:
        now = time.monotonic()
        masked_ranges = [float(r) for r in mask_ranges(ranges, mask)]
        obstruction: InteriorObstruction | None = None
        if bool(params['footprint_check_enabled']):
            obstruction = check_footprint_interior(
                masked_ranges,
                laser_x_m=float(params['laser_x_m']),
                laser_y_m=float(params['laser_y_m']),
                x_min_m=float(params['footprint_x_min_m']),
                x_max_m=float(params['footprint_x_max_m']),
                y_max_m=float(params['footprint_y_max_m']),
                margin_m=float(params['footprint_margin_m']),
            )

        with self.lock:
            if self.last_scan_time is not None:
                self.scan_period = now - self.last_scan_time
            self.last_scan_time = now
            self.last_obstruction = obstruction
            period = self.scan_period or 0.0

        stamp = self.get_clock().now().to_msg()
        try:
            self.pub.publish(self._build_scan_msg(stamp, period, masked_ranges, intensities, params))
            if self.pub2 is not None and ranges2 is not None and intensities2 is not None:
                masked2 = [float(r) for r in mask_ranges(ranges2, mask)]
                self.pub2.publish(self._build_scan_msg(stamp, period, masked2, intensities2, params))
        except Exception:
            pass

    def _build_scan_msg(
        self,
        stamp,
        period: float,
        masked_ranges: list[float],
        intensities: list[float],
        params: dict,
    ) -> LaserScan:
        bins = int(params['bins'])
        msg = LaserScan()
        msg.header.stamp = stamp
        msg.header.frame_id = str(params['frame_id'])
        msg.angle_min = 0.0
        msg.angle_increment = 2.0 * math.pi / bins
        msg.angle_max = msg.angle_increment * (bins - 1)
        msg.scan_time = float(period)
        msg.time_increment = float(period) / bins
        msg.range_min = float(params['range_min'])
        msg.range_max = float(params['range_max'])
        msg.ranges = masked_ranges
        msg.intensities = [
            float(inten) if math.isfinite(rng) else 0.0
            for inten, rng in zip(intensities, masked_ranges)
        ]
        return msg

    def _publish_diagnostics(self) -> None:
        now = time.monotonic()
        with self.lock:
            last = self.last_scan_time
            period = self.scan_period
            obstruction = self.last_obstruction
            scan_timeout = float(self.p['scan_timeout'])
            check_enabled = bool(self.p['footprint_check_enabled'])

        age = None if last is None else now - last
        status = DiagnosticStatus()
        status.name = 'r550_lidar: lidar'
        status.hardware_id = 'lslidar_n10p'

        if self.read_error:
            status.level = DiagnosticStatus.ERROR
            status.message = self.read_error
        elif age is None or age > scan_timeout:
            status.level = DiagnosticStatus.ERROR
            status.message = 'no scan'
        elif check_enabled and obstruction is not None:
            status.level = DiagnosticStatus.WARN
            status.message = obstruction.format_warning()
        else:
            status.level = DiagnosticStatus.OK
            status.message = 'ok'

        values = {
            'mode': 'READ ONLY',
            'scan_rate_hz': 'unknown' if not period else f'{1.0 / period:.1f}',
            'scan_age_s': 'none' if age is None else f'{age:.2f}',
            'bad_packets': str(self.stream.bad_packets),
            'dropped_bytes': str(self.stream.dropped_bytes),
            'interior_obstruction': (
                'disabled' if not check_enabled else ('true' if obstruction is not None else 'false')
            ),
            'interior_obstruction_count': str(obstruction.count if obstruction is not None else 0),
            'interior_nearest_range_m': (
                f'{obstruction.min_range_m:.3f}' if obstruction is not None else 'none'
            ),
            'interior_nearest_angle_deg': (
                f'{obstruction.nearest_angle_deg:.1f}' if obstruction is not None else 'none'
            ),
        }
        status.values = [KeyValue(key=k, value=v) for k, v in values.items()]
        arr = DiagnosticArray()
        arr.header.stamp = self.get_clock().now().to_msg()
        arr.status = [status]
        self.diag_pub.publish(arr)

    def close(self) -> None:
        """Stop reader thread and close serial port idempotently."""
        if self._closed:
            return
        self._closed = True
        self.running = False
        if self.thread.is_alive():
            self.thread.join(timeout=1.0)
        try:
            self.ser.close()
        except Exception:
            pass


def main() -> int:
    """ROS 2 console entry point for r550_lidar."""
    rclpy.init()
    try:
        node = LidarNode()
    except Exception as exc:
        print(f'r550_lidar: {exc}', file=sys.stderr, flush=True)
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
