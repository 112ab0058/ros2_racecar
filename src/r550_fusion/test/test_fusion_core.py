"""Unit tests for r550_fusion.fusion_core (no ROS/DDS runtime required)."""

from __future__ import annotations

import ast
import math
from pathlib import Path

import pytest

from r550_fusion.fusion_core import (
    CameraIntrinsics,
    Detection2D,
    FusionConfig,
    LaserScanData,
    Transform3D,
    default_camera_from_laser_transform,
    fuse_detections,
)

PKG_ROOT = Path(__file__).resolve().parent.parent


def _build_scan(
    beam_count: int = 480,
    angle_min: float = -math.pi,
    angle_max: float = math.pi,
    default_range: float = 2.0,
    overrides: list[tuple[float, float, float]] | None = None,
) -> LaserScanData:
    """Create a synthetic LaserScanData with optional (az_min, az_max, range_m) overrides."""
    inc = (angle_max - angle_min) / beam_count
    ranges = [default_range] * beam_count
    if overrides:
        for az_lo, az_hi, r_val in overrides:
            for i in range(beam_count):
                ang = angle_min + i * inc
                if az_lo <= ang <= az_hi:
                    ranges[i] = r_val
    return LaserScanData(
        angle_min=angle_min,
        angle_increment=inc,
        range_min=0.10,
        range_max=25.0,
        ranges=ranges,
    )


def test_foreground_cluster_selected_over_background_wall() -> None:
    """Closest foreground cluster (min Z_c) is chosen and transformed to map (< 0.05 m error)."""
    # Pillar at x_laser = 0.80 m, y_laser = 0.0 m; background wall at x_laser = 2.00 m.
    scan = _build_scan(
        default_range=2.0,
        overrides=[(-0.03, 0.03, 0.80)],
    )
    intrinsics = CameraIntrinsics()
    t_cam_from_laser = default_camera_from_laser_transform()
    # Robot in map frame at (1.0, 2.0, 0.0) with yaw = pi/2 (+X_laser -> +Y_map).
    t_map_from_laser = Transform3D.from_xyz_rpy(1.0, 2.0, 0.0, 0.0, 0.0, math.pi / 2.0)

    det = Detection2D(
        color='RED',
        x_min=570.0,
        y_min=300.0,
        x_max=600.0,
        y_max=450.0,
        area=4500.0,
        azimuth_rad=0.0,
    )
    fused = fuse_detections(
        detections=[det],
        scan=scan,
        intrinsics=intrinsics,
        t_cam_from_laser=t_cam_from_laser,
        t_map_from_laser=t_map_from_laser,
        config=FusionConfig(),
    )

    assert len(fused) == 1
    out = fused[0]
    assert out.has_3d_point is True
    assert out.color == 'RED'
    # Expected map position: (1.0, 2.0 + 0.80, 0.0) = (1.0, 2.80, 0.0)
    err = math.hypot(out.map_point[0] - 1.0, out.map_point[1] - 2.80)
    assert err < 0.05


def test_unmatched_detection_passes_through_without_3d_point() -> None:
    """When no LiDAR cluster lies within azimuth tolerance, has_3d_point=False."""
    # Only returns at +0.8 rad (far left), while detection is at -0.4 rad (right).
    scan = _build_scan(
        default_range=float('inf'),
        overrides=[(0.75, 0.85, 1.0)],
    )
    det = Detection2D(
        color='GREEN',
        x_min=900.0,
        y_min=300.0,
        x_max=940.0,
        y_max=420.0,
        area=4800.0,
        azimuth_rad=-0.40,
    )
    fused = fuse_detections(
        detections=[det],
        scan=scan,
        intrinsics=CameraIntrinsics(),
        t_cam_from_laser=default_camera_from_laser_transform(),
        t_map_from_laser=Transform3D.identity(),
        config=FusionConfig(),
    )
    assert len(fused) == 1
    assert fused[0].has_3d_point is False
    assert fused[0].color == 'GREEN'
    assert fused[0].azimuth_rad == pytest.approx(-0.40)


def test_missing_scan_or_tf_gracefully_passes_through() -> None:
    det = Detection2D('PINK', 500.0, 400.0, 560.0, 480.0, 4800.0, 0.05)
    for scan, tf_map in (
        (None, Transform3D.identity()),
        (_build_scan(), None),
    ):
        fused = fuse_detections(
            detections=[det],
            scan=scan,
            intrinsics=CameraIntrinsics(),
            t_cam_from_laser=default_camera_from_laser_transform(),
            t_map_from_laser=tf_map,
            config=FusionConfig(),
        )
        assert len(fused) == 1
        assert fused[0].has_3d_point is False
        assert fused[0].map_point == (0.0, 0.0, 0.0)


def test_fusion_core_static_isolation() -> None:
    """fusion_core.py must have zero rclpy, cv_bridge, gradio, or cross-package imports."""
    core_path = PKG_ROOT / 'r550_fusion' / 'fusion_core.py'
    tree = ast.parse(core_path.read_text(encoding='utf-8'), filename=str(core_path))
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            for alias in node.names:
                top = alias.name.split('.')[0]
                assert top not in ('rclpy', 'cv_bridge', 'gradio')
                assert not top.startswith('r550_')
        elif isinstance(node, ast.ImportFrom) and node.module:
            top = node.module.split('.')[0]
            assert top not in ('rclpy', 'cv_bridge', 'gradio')
            assert not top.startswith('r550_')
