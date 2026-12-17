"""Pure NumPy/Python L2 LiDAR-camera 3D fusion core (zero rclpy or r550_* imports)."""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Sequence

import numpy as np

# Ref: docs/REFERENCE.md#HW-C70 (C70 1280x720 checkerboard calibration intrinsics)
DEFAULT_FX = 822.81496
DEFAULT_FY = 819.18716
DEFAULT_CX = 584.22601
DEFAULT_CY = 400.34584
DEFAULT_IMAGE_WIDTH = 1280
DEFAULT_IMAGE_HEIGHT = 720

# Ref: docs/REFERENCE.md#HW-GEOM (rear-axle base_link to laser_link and C70 camera extrinsics)
BASE_TO_LASER_XYZ = (0.13, 0.0, 0.115)
BASE_TO_CAMERA_XYZ = (0.20, 0.0, 0.0679)
BASE_TO_CAMERA_RPY = (0.00959931, -0.00890118, 0.02495821)
CAMERA_TO_OPTICAL_RPY = (-math.pi / 2.0, 0.0, -math.pi / 2.0)

# Ref: docs/REFERENCE.md#HW-N10P (N10P range_min=0.10 m; 0.12 m filters chassis returns)
DEFAULT_MIN_RANGE_M = 0.12
# Ref: docs/REFERENCE.md#HW-TRACK (1.60 x 1.60 m indoor arena)
DEFAULT_MAX_RANGE_M = 5.0
DEFAULT_AZIMUTH_TOLERANCE_RAD = 0.08
DEFAULT_CLUSTER_GAP_M = 0.15
DEFAULT_FOREGROUND_MARGIN_M = 0.08
DEFAULT_MIN_CLUSTER_POINTS = 1
MIN_CAMERA_DEPTH_M = 0.05


@dataclass(frozen=True, slots=True)
class CameraIntrinsics:
    """Pinhole camera intrinsics for projecting 3D points to image pixels."""

    fx: float = DEFAULT_FX
    fy: float = DEFAULT_FY
    cx: float = DEFAULT_CX
    cy: float = DEFAULT_CY
    width: int = DEFAULT_IMAGE_WIDTH
    height: int = DEFAULT_IMAGE_HEIGHT

    def is_valid(self) -> bool:
        return (
            math.isfinite(self.fx)
            and self.fx > 0.0
            and math.isfinite(self.fy)
            and self.fy > 0.0
            and math.isfinite(self.cx)
            and math.isfinite(self.cy)
            and self.width > 0
            and self.height > 0
        )


@dataclass(frozen=True, slots=True)
class Transform3D:
    """Rigid 3D transform p_target = rotation @ p_source + translation."""

    rotation: np.ndarray
    translation: np.ndarray

    @classmethod
    def identity(cls) -> Transform3D:
        return cls(
            rotation=np.eye(3, dtype=np.float64),
            translation=np.zeros(3, dtype=np.float64),
        )

    @classmethod
    def from_quaternion_translation(
        cls,
        qx: float,
        qy: float,
        qz: float,
        qw: float,
        tx: float,
        ty: float,
        tz: float,
    ) -> Transform3D:
        """Build Transform3D from ROS geometry_msgs/Transform components."""
        norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
        if norm <= 0.0 or not math.isfinite(norm):
            raise ValueError('Quaternion must have finite non-zero norm')
        x, y, z, w = qx / norm, qy / norm, qz / norm, qw / norm
        rot = np.array(
            [
                [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)],
                [2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)],
                [2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)],
            ],
            dtype=np.float64,
        )
        trans = np.array([tx, ty, tz], dtype=np.float64)
        return cls(rotation=rot, translation=trans)

    @classmethod
    def from_xyz_rpy(
        cls,
        x: float,
        y: float,
        z: float,
        roll: float,
        pitch: float,
        yaw: float,
    ) -> Transform3D:
        """Build Transform3D from URDF xyz and extrinsic RPY (XYZ fixed / ZYX Euler)."""
        cr, sr = math.cos(roll), math.sin(roll)
        cp, sp = math.cos(pitch), math.sin(pitch)
        cy, sy = math.cos(yaw), math.sin(yaw)
        rot = np.array(
            [
                [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                [-sp, cp * sr, cp * cr],
            ],
            dtype=np.float64,
        )
        trans = np.array([x, y, z], dtype=np.float64)
        return cls(rotation=rot, translation=trans)

    def compose(self, other: Transform3D) -> Transform3D:
        """Return self(other(p))."""
        return Transform3D(
            rotation=self.rotation @ other.rotation,
            translation=self.rotation @ other.translation + self.translation,
        )

    def inverse(self) -> Transform3D:
        """Return the inverse rigid transform."""
        rot_inv = self.rotation.T
        return Transform3D(
            rotation=rot_inv,
            translation=-(rot_inv @ self.translation),
        )

    def apply_points(self, points: np.ndarray) -> np.ndarray:
        """Transform an (N, 3) array of points."""
        if points.size == 0:
            return points.reshape(0, 3)
        return points @ self.rotation.T + self.translation

    def apply_point(self, point: tuple[float, float, float]) -> tuple[float, float, float]:
        """Transform a single (x, y, z) tuple."""
        vec = self.rotation @ np.asarray(point, dtype=np.float64) + self.translation
        return (float(vec[0]), float(vec[1]), float(vec[2]))


def default_camera_from_laser_transform() -> Transform3D:
    """Return fallback T_camera_optical_from_laser derived from URDF/#HW-GEOM."""
    t_base_laser = Transform3D.from_xyz_rpy(*BASE_TO_LASER_XYZ, 0.0, 0.0, 0.0)
    t_base_cam = Transform3D.from_xyz_rpy(*BASE_TO_CAMERA_XYZ, *BASE_TO_CAMERA_RPY)
    t_cam_opt = Transform3D.from_xyz_rpy(0.0, 0.0, 0.0, *CAMERA_TO_OPTICAL_RPY)
    t_base_opt = t_base_cam.compose(t_cam_opt)
    return t_base_opt.inverse().compose(t_base_laser)


@dataclass(frozen=True, slots=True)
class LaserScanData:
    """Plain-Python representation of sensor_msgs/LaserScan."""

    angle_min: float
    angle_increment: float
    range_min: float
    range_max: float
    ranges: Sequence[float]


@dataclass(frozen=True, slots=True)
class Detection2D:
    """Plain-Python representation of an input 2D color detection."""

    color: str
    x_min: float
    y_min: float
    x_max: float
    y_max: float
    area: float
    azimuth_rad: float


@dataclass(frozen=True, slots=True)
class FusedDetection:
    """Output detection carrying optional map-frame 3D coordinates."""

    color: str
    x_min: float
    y_min: float
    x_max: float
    y_max: float
    area: float
    azimuth_rad: float
    has_3d_point: bool
    map_point: tuple[float, float, float]


@dataclass(frozen=True, slots=True)
class FusionConfig:
    """Tunable parameters for LiDAR-camera clustering and foreground selection."""

    azimuth_tolerance_rad: float = DEFAULT_AZIMUTH_TOLERANCE_RAD
    cluster_gap_m: float = DEFAULT_CLUSTER_GAP_M
    min_range_m: float = DEFAULT_MIN_RANGE_M
    max_range_m: float = DEFAULT_MAX_RANGE_M
    foreground_margin_m: float = DEFAULT_FOREGROUND_MARGIN_M
    min_cluster_points: int = DEFAULT_MIN_CLUSTER_POINTS


@dataclass(frozen=True, slots=True)
class LidarCluster:
    """Foreground/background LiDAR cluster projected into camera optical frame."""

    centroid_laser: tuple[float, float, float]
    points_laser: np.ndarray
    z_c: np.ndarray
    azimuths: np.ndarray
    z_c_min: float
    z_c_mean: float
    az_min: float
    az_max: float
    az_center: float
    u_min: float
    u_max: float
    point_count: int


def cluster_scan_in_camera_frame(
    scan: LaserScanData,
    intrinsics: CameraIntrinsics,
    t_cam_from_laser: Transform3D,
    config: FusionConfig,
) -> list[LidarCluster]:
    """Project valid LiDAR beams to camera optical frame and cluster by Euclidean gap."""
    if not scan.ranges or not intrinsics.is_valid():
        return []

    ranges = np.asarray(scan.ranges, dtype=np.float64)
    if ranges.ndim != 1 or ranges.size == 0:
        return []

    r_min = max(float(scan.range_min), float(config.min_range_m))
    r_max = min(float(scan.range_max), float(config.max_range_m))
    if not math.isfinite(r_min) or not math.isfinite(r_max) or r_min >= r_max:
        return []

    valid_mask = np.isfinite(ranges) & (ranges >= r_min) & (ranges <= r_max)
    if not np.any(valid_mask):
        return []

    indices = np.nonzero(valid_mask)[0]
    valid_ranges = ranges[indices]
    angles = float(scan.angle_min) + indices.astype(np.float64) * float(scan.angle_increment)

    pts_laser = np.column_stack(
        (
            valid_ranges * np.cos(angles),
            valid_ranges * np.sin(angles),
            np.zeros_like(valid_ranges),
        )
    )
    pts_cam = t_cam_from_laser.apply_points(pts_laser)

    # Only keep points in front of the camera image plane.
    front_mask = pts_cam[:, 2] > MIN_CAMERA_DEPTH_M
    if not np.any(front_mask):
        return []

    pts_laser = pts_laser[front_mask]
    pts_cam = pts_cam[front_mask]

    # Optical frame: +X right, +Y down, +Z forward; REP-103 azimuth is +left (-X_c).
    azimuths = np.arctan2(-pts_cam[:, 0], pts_cam[:, 2])
    u_coords = intrinsics.fx * (pts_cam[:, 0] / pts_cam[:, 2]) + intrinsics.cx

    # Keep only beams that project near or inside the camera horizontal FOV so
    # peripheral side-wall points at +-85 deg cannot skew foreground depth.
    fov_margin_px = float(intrinsics.width) * 0.15
    fov_mask = (u_coords >= -fov_margin_px) & (u_coords <= float(intrinsics.width) + fov_margin_px)
    if not np.any(fov_mask):
        return []
    pts_laser = pts_laser[fov_mask]
    pts_cam = pts_cam[fov_mask]
    azimuths = azimuths[fov_mask]
    u_coords = u_coords[fov_mask]

    # Why sort by azimuth descending (left-to-right in image): prevents a foreground
    # target dead ahead at 0 rad from being split across a 0/2*pi LaserScan wrap seam.
    order = np.argsort(-azimuths)
    pts_laser = pts_laser[order]
    pts_cam = pts_cam[order]
    azimuths = azimuths[order]
    u_coords = u_coords[order]

    # Split clusters wherever adjacent sorted beams jump by more than cluster_gap_m.
    if pts_laser.shape[0] == 1:
        split_indices = np.array([], dtype=np.intp)
    else:
        diffs = np.linalg.norm(pts_laser[1:] - pts_laser[:-1], axis=1)
        split_indices = np.nonzero(diffs > config.cluster_gap_m)[0] + 1

    starts = np.concatenate(([0], split_indices))
    ends = np.concatenate((split_indices, [pts_laser.shape[0]]))

    clusters: list[LidarCluster] = []
    for start, end in zip(starts, ends):
        count = int(end - start)
        if count < config.min_cluster_points:
            continue
        c_laser = pts_laser[start:end]
        c_cam = pts_cam[start:end]
        c_az = azimuths[start:end]
        c_u = u_coords[start:end]
        mean_laser = np.mean(c_laser, axis=0)
        clusters.append(
            LidarCluster(
                centroid_laser=(
                    float(mean_laser[0]),
                    float(mean_laser[1]),
                    float(mean_laser[2]),
                ),
                points_laser=c_laser,
                z_c=c_cam[:, 2],
                azimuths=c_az,
                z_c_min=float(np.min(c_cam[:, 2])),
                z_c_mean=float(np.mean(c_cam[:, 2])),
                az_min=float(np.min(c_az)),
                az_max=float(np.max(c_az)),
                az_center=float(np.mean(c_az)),
                u_min=float(np.min(c_u)),
                u_max=float(np.max(c_u)),
                point_count=count,
            )
        )
    return clusters


def _detection_azimuth_bounds(
    det: Detection2D,
    intrinsics: CameraIntrinsics,
    tolerance_rad: float,
) -> tuple[float, float]:
    """Return [az_low, az_high] search window for a 2D detection."""
    if det.x_max > det.x_min and det.x_max > 1.0 and intrinsics.is_valid():
        az_right = math.atan2(intrinsics.cx - float(det.x_max), intrinsics.fx)
        az_left = math.atan2(intrinsics.cx - float(det.x_min), intrinsics.fx)
        low = min(az_right, az_left) - tolerance_rad
        high = max(az_right, az_left) + tolerance_rad
        return low, high
    return float(det.azimuth_rad) - tolerance_rad, float(det.azimuth_rad) + tolerance_rad


def _passthrough_detection(det: Detection2D) -> FusedDetection:
    return FusedDetection(
        color=det.color,
        x_min=det.x_min,
        y_min=det.y_min,
        x_max=det.x_max,
        y_max=det.y_max,
        area=det.area,
        azimuth_rad=det.azimuth_rad,
        has_3d_point=False,
        map_point=(0.0, 0.0, 0.0),
    )


def fuse_detections(
    detections: Sequence[Detection2D],
    scan: LaserScanData | None,
    intrinsics: CameraIntrinsics,
    t_cam_from_laser: Transform3D,
    t_map_from_laser: Transform3D | None,
    config: FusionConfig,
) -> list[FusedDetection]:
    """Match 2D color detections to closest foreground LiDAR clusters (min Z_c) in map frame."""
    if not detections:
        return []

    if scan is None or t_map_from_laser is None:
        return [_passthrough_detection(det) for det in detections]

    clusters = cluster_scan_in_camera_frame(scan, intrinsics, t_cam_from_laser, config)
    if not clusters:
        return [_passthrough_detection(det) for det in detections]

    results: list[FusedDetection] = []
    for det in detections:
        if not math.isfinite(det.azimuth_rad):
            results.append(_passthrough_detection(det))
            continue

        az_low, az_high = _detection_azimuth_bounds(
            det, intrinsics, config.azimuth_tolerance_rad
        )
        candidates: list[tuple[float, float, LidarCluster]] = []
        for cluster in clusters:
            in_win = (cluster.azimuths >= az_low) & (cluster.azimuths <= az_high)
            if not np.any(in_win):
                continue
            # Why evaluate min Z_c inside the detection azimuth window: a long wall
            # cluster can extend to the side of the camera at smaller Z_c, while the
            # segment actually behind the 2D detection is much farther away.
            win_z_min = float(np.min(cluster.z_c[in_win]))
            win_az_dist = abs(float(np.mean(cluster.azimuths[in_win])) - det.azimuth_rad)
            candidates.append((win_z_min, win_az_dist, cluster))

        if not candidates:
            results.append(_passthrough_detection(det))
            continue

        min_z = min(item[0] for item in candidates)
        fg_cutoff = min_z + max(0.0, config.foreground_margin_m)
        foreground = [item for item in candidates if item[0] <= fg_cutoff]
        # Why filter by min_z + foreground_margin_m then pick closest azimuth:
        # rejects background walls (> foreground_margin_m behind the closest return)
        # while preferring the foreground cluster best aligned with the 2D detection
        # when nearby foreground objects sit at similar depth; tie-break by win_z_min.
        _, _, best = min(foreground, key=lambda item: (item[1], item[0]))
        map_xyz = t_map_from_laser.apply_point(best.centroid_laser)
        if not all(math.isfinite(v) for v in map_xyz):
            results.append(_passthrough_detection(det))
            continue

        results.append(
            FusedDetection(
                color=det.color,
                x_min=det.x_min,
                y_min=det.y_min,
                x_max=det.x_max,
                y_max=det.y_max,
                area=det.area,
                azimuth_rad=det.azimuth_rad,
                has_3d_point=True,
                map_point=map_xyz,
            )
        )
    return results
