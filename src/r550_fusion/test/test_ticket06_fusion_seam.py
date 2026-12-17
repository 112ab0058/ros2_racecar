"""Ticket 06 black-box seam tests for r550_fusion (no ROS/DDS runtime required)."""

from __future__ import annotations

import ast
import math
from pathlib import Path

import pytest
import yaml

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
REPO_ROOT = PKG_ROOT.parent.parent

# Ref: docs/REFERENCE.md#HW-C70
C70_FX = 822.81496
C70_FY = 819.18716
C70_CX = 584.22601
C70_CY = 400.34584
C70_WIDTH = 1280
C70_HEIGHT = 720

# Ref: GLOSSARY.md (_Avoid_ terms must never appear in code/config)
AVOID_TERMS = (
    '執行目錄',
    '開發工作區',
    '運動控制器',
    'AI 駕駛',
    '定點巡航',
    '離線預先建圖',
    '視覺直接控車',
    '原地旋轉脫困',
    '盲目開環倒車',
    '緊急煞車腳本',
    '統一控制台',
    '多席位搶佔式遙控頁',
    '獨立重複訂閱之第二橋接程序',
    '具控車權限之監控頁',
    '視覺語言規劃器',
)


def _c70_intrinsics() -> CameraIntrinsics:
    return CameraIntrinsics(
        fx=C70_FX,
        fy=C70_FY,
        cx=C70_CX,
        cy=C70_CY,
        width=C70_WIDTH,
        height=C70_HEIGHT,
    )


def _project_laser_point_to_pixel_and_az(
    pt_laser: tuple[float, float, float],
    intrinsics: CameraIntrinsics,
    t_cam_from_laser: Transform3D,
) -> tuple[float, float]:
    pt_cam = t_cam_from_laser.apply_point(pt_laser)
    assert pt_cam[2] > 0.0
    u = intrinsics.fx * (pt_cam[0] / pt_cam[2]) + intrinsics.cx
    az = math.atan2(-pt_cam[0], pt_cam[2])
    return u, az


def _make_scan_from_points(
    beam_count: int = 480,
    angle_min: float = -math.pi,
    angle_max: float = math.pi,
    default_range: float = 2.5,
    point_ranges: list[tuple[float, float, float]] | None = None,
) -> LaserScanData:
    inc = (angle_max - angle_min) / beam_count
    ranges = [default_range] * beam_count
    if point_ranges:
        for az_lo, az_hi, r_val in point_ranges:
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


def test_seam3_off_axis_foreground_pillar_over_background_wall_in_map_frame() -> None:
    """Off-axis foreground cluster is selected over background wall with < 0.05 m map error."""
    intrinsics = _c70_intrinsics()
    t_cam_from_laser = default_camera_from_laser_transform()
    # Robot pose in map frame: (1.20, -0.45, 0.0) rotated by yaw = -0.40 rad
    t_map_from_laser = Transform3D.from_xyz_rpy(1.20, -0.45, 0.0, 0.0, 0.0, -0.40)

    # Foreground pillar at (0.90, 0.25, 0.0) in laser frame
    pillar_laser = (0.90, 0.25, 0.0)
    pillar_az_laser = math.atan2(pillar_laser[1], pillar_laser[0])
    pillar_r_laser = math.hypot(pillar_laser[0], pillar_laser[1])

    u_pillar, az_cam = _project_laser_point_to_pixel_and_az(
        pillar_laser, intrinsics, t_cam_from_laser
    )

    # Background wall at 2.20 m behind the pillar, plus an unrelated closer side-wall at +0.45 rad
    scan = _make_scan_from_points(
        default_range=2.20,
        point_ranges=[
            (pillar_az_laser - 0.02, pillar_az_laser + 0.02, pillar_r_laser),
            (0.42, 0.55, 0.55),
        ],
    )

    det = Detection2D(
        color='RED',
        x_min=u_pillar - 18.0,
        y_min=280.0,
        x_max=u_pillar + 18.0,
        y_max=440.0,
        area=36.0 * 160.0,
        azimuth_rad=az_cam,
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

    expected_map = t_map_from_laser.apply_point(pillar_laser)
    err_m = math.hypot(
        out.map_point[0] - expected_map[0],
        out.map_point[1] - expected_map[1],
    )
    assert err_m < 0.05


def test_seam3_mixed_matched_and_unmatched_detections_passthrough() -> None:
    """Matched target gets 3D map point while unmatched 2D target passes through cleanly."""
    intrinsics = _c70_intrinsics()
    t_cam_from_laser = default_camera_from_laser_transform()
    t_map_from_laser = Transform3D.from_xyz_rpy(0.25, 0.10, 0.0, 0.0, 0.0, 0.25)

    green_laser = (0.75, -0.10, 0.0)
    green_az_laser = math.atan2(green_laser[1], green_laser[0])
    green_r_laser = math.hypot(green_laser[0], green_laser[1])
    u_green, az_green_cam = _project_laser_point_to_pixel_and_az(
        green_laser, intrinsics, t_cam_from_laser
    )

    # Scan only has returns near green pillar; pink detection at +0.35 rad has no returns (+inf)
    scan = _make_scan_from_points(
        default_range=float('inf'),
        point_ranges=[(green_az_laser - 0.015, green_az_laser + 0.015, green_r_laser)],
    )

    det_green = Detection2D(
        color='GREEN',
        x_min=u_green - 15.0,
        y_min=300.0,
        x_max=u_green + 15.0,
        y_max=450.0,
        area=4500.0,
        azimuth_rad=az_green_cam,
    )
    det_pink_unmatched = Detection2D(
        color='PINK',
        x_min=260.0,
        y_min=340.0,
        x_max=310.0,
        y_max=430.0,
        area=4500.0,
        azimuth_rad=0.35,
    )

    fused = fuse_detections(
        detections=[det_green, det_pink_unmatched],
        scan=scan,
        intrinsics=intrinsics,
        t_cam_from_laser=t_cam_from_laser,
        t_map_from_laser=t_map_from_laser,
        config=FusionConfig(),
    )

    assert len(fused) == 2
    assert fused[0].color == 'GREEN'
    assert fused[0].has_3d_point is True
    expected_green_map = t_map_from_laser.apply_point(green_laser)
    assert math.hypot(
        fused[0].map_point[0] - expected_green_map[0],
        fused[0].map_point[1] - expected_green_map[1],
    ) < 0.05

    assert fused[1].color == 'PINK'
    assert fused[1].has_3d_point is False
    assert fused[1].map_point == (0.0, 0.0, 0.0)
    assert fused[1].x_min == pytest.approx(260.0)
    assert fused[1].x_max == pytest.approx(310.0)
    assert fused[1].azimuth_rad == pytest.approx(0.35)


def test_non_finite_azimuth_passes_through_without_crashing() -> None:
    """Non-finite azimuth_rad must gracefully pass through with has_3d_point=False."""
    det = Detection2D('RED', 500.0, 300.0, 540.0, 420.0, 4800.0, float('nan'))
    fused = fuse_detections(
        detections=[det],
        scan=_make_scan_from_points(default_range=1.0),
        intrinsics=_c70_intrinsics(),
        t_cam_from_laser=default_camera_from_laser_transform(),
        t_map_from_laser=Transform3D.identity(),
        config=FusionConfig(),
    )
    assert len(fused) == 1
    assert fused[0].has_3d_point is False
    assert fused[0].map_point == (0.0, 0.0, 0.0)


def test_r550_fusion_package_zero_cross_package_and_forbidden_imports() -> None:
    """All Python modules in r550_fusion obey zero cross-pkg imports and zero cv_bridge/gradio."""
    py_files = [
        PKG_ROOT / 'r550_fusion' / 'fusion_core.py',
        PKG_ROOT / 'r550_fusion' / 'fusion_node.py',
        PKG_ROOT / 'launch' / 'fusion.launch.py',
    ]
    for path in py_files:
        tree = ast.parse(path.read_text(encoding='utf-8'), filename=str(path))
        for node in ast.walk(tree):
            modules: list[str] = []
            if isinstance(node, ast.Import):
                modules = [alias.name for alias in node.names]
            elif isinstance(node, ast.ImportFrom) and node.module:
                modules = [node.module]
            for mod in modules:
                top = mod.split('.')[0]
                assert top not in ('cv_bridge', 'gradio'), f'Forbidden {top} in {path}'
                if top.startswith('r550_'):
                    assert top in ('r550_fusion', 'r550_msgs'), (
                        f'Cross-package internal import {mod!r} in {path}'
                    )
                if path.name == 'fusion_core.py':
                    assert top != 'rclpy', 'fusion_core.py must have zero rclpy'


def test_runtime_packages_and_settings_schema_registration() -> None:
    """r550_fusion is in runtime_packages.txt, has valid settings_schema.yaml, and ament resource."""
    runtime_pkgs = (REPO_ROOT / 'tools' / 'runtime_packages.txt').read_text(encoding='utf-8').splitlines()
    assert 'r550_fusion' in [line.strip() for line in runtime_pkgs if line.strip()]

    schema_path = PKG_ROOT / 'config' / 'settings_schema.yaml'
    assert schema_path.is_file()
    schema = yaml.safe_load(schema_path.read_text(encoding='utf-8'))
    assert schema['group_id'] == 'fusion'
    assert schema['node'] == '/r550_fusion'
    assert isinstance(schema['fields'], list) and len(schema['fields']) > 0

    resource_marker = PKG_ROOT / 'resource' / 'r550_settings_schema' / 'r550_fusion'
    assert resource_marker.is_file()

    fusion_yaml = yaml.safe_load((PKG_ROOT / 'config' / 'fusion.yaml').read_text(encoding='utf-8'))
    assert '/r550_fusion' in fusion_yaml
    assert 'ros__parameters' in fusion_yaml['/r550_fusion']


def test_bringup_launches_enable_fusion_by_default() -> None:
    """Both real_stack.launch.py and sim_stack.launch.py declare launch_fusion:=true and include fusion."""
    for launch_name in ('real_stack.launch.py', 'sim_stack.launch.py'):
        launch_path = REPO_ROOT / 'src' / 'r550_bringup' / 'launch' / launch_name
        content = launch_path.read_text(encoding='utf-8')
        assert "'launch_fusion'" in content
        assert "default_value='true'" in content
        assert "'r550_fusion'" in content
        assert "fusion.launch.py" in content


def test_r550_fusion_refs_and_zero_avoid_terms() -> None:
    """r550_fusion has traceable # Ref: annotations and zero _Avoid_ glossary terms."""
    core_text = (PKG_ROOT / 'r550_fusion' / 'fusion_core.py').read_text(encoding='utf-8')
    yaml_text = (PKG_ROOT / 'config' / 'fusion.yaml').read_text(encoding='utf-8')
    assert '# Ref: docs/REFERENCE.md#HW-GEOM' in core_text
    assert '# Ref: docs/REFERENCE.md#HW-TRACK' in core_text
    assert '# Ref: docs/REFERENCE.md#HW-TRACK' in yaml_text


def test_foreground_margin_tie_breaks_nearby_clusters_by_azimuth_proximity() -> None:
    """Clusters within min_z + foreground_margin_m tie-break by closest azimuth to det.azimuth_rad."""
    intrinsics = _c70_intrinsics()
    t_cam_from_laser = default_camera_from_laser_transform()
    t_map_from_laser = Transform3D.identity()

    # Cluster A: slightly closer (r=0.80 m) but off-axis at -0.14 rad in laser frame
    cluster_a_laser = (0.80 * math.cos(-0.14), 0.80 * math.sin(-0.14), 0.0)
    # Cluster B: slightly farther (r=0.85 m, within +0.10 m margin) and aligned at +0.10 rad
    cluster_b_laser = (0.85 * math.cos(0.10), 0.85 * math.sin(0.10), 0.0)

    u_b, az_b_cam = _project_laser_point_to_pixel_and_az(
        cluster_b_laser, intrinsics, t_cam_from_laser
    )

    scan = _make_scan_from_points(
        default_range=float('inf'),
        point_ranges=[
            (-0.155, -0.125, 0.80),
            (0.085, 0.115, 0.85),
        ],
    )
    det = Detection2D(
        color='RED',
        x_min=u_b - 15.0,
        y_min=300.0,
        x_max=u_b + 15.0,
        y_max=440.0,
        area=4200.0,
        azimuth_rad=az_b_cam,
    )

    # With foreground_margin_m=0.10, both clusters are foreground; Cluster B wins by azimuth proximity.
    fused_margin = fuse_detections(
        detections=[det],
        scan=scan,
        intrinsics=intrinsics,
        t_cam_from_laser=t_cam_from_laser,
        t_map_from_laser=t_map_from_laser,
        config=FusionConfig(azimuth_tolerance_rad=0.25, foreground_margin_m=0.10),
    )
    assert len(fused_margin) == 1 and fused_margin[0].has_3d_point is True
    err_b = math.hypot(
        fused_margin[0].map_point[0] - cluster_b_laser[0],
        fused_margin[0].map_point[1] - cluster_b_laser[1],
    )
    assert err_b < 0.05

    # With foreground_margin_m=0.0, strict min_z selects the closer Cluster A instead.
    fused_strict = fuse_detections(
        detections=[det],
        scan=scan,
        intrinsics=intrinsics,
        t_cam_from_laser=t_cam_from_laser,
        t_map_from_laser=t_map_from_laser,
        config=FusionConfig(azimuth_tolerance_rad=0.25, foreground_margin_m=0.0),
    )
    assert len(fused_strict) == 1 and fused_strict[0].has_3d_point is True
    err_a = math.hypot(
        fused_strict[0].map_point[0] - cluster_a_laser[0],
        fused_strict[0].map_point[1] - cluster_a_laser[1],
    )
    assert err_a < 0.05

    for path in PKG_ROOT.rglob('*'):
        if path.resolve() == Path(__file__).resolve():
            continue
        if path.is_file() and path.suffix in ('.py', '.yaml', '.xml', '.cfg'):
            text = path.read_text(encoding='utf-8')
            for term in AVOID_TERMS:
                assert term not in text, f'Forbidden _Avoid_ term {term!r} found in {path}'
