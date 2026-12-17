"""Ticket 06 black-box seam tests for r550_track_obstacles.sdf height and Ref contracts."""

from __future__ import annotations

import pathlib
import xml.etree.ElementTree as ET

import pytest

PKG_ROOT = pathlib.Path(__file__).resolve().parent.parent
OBSTACLES_WORLD_PATH = PKG_ROOT / 'worlds' / 'r550_track_obstacles.sdf'

# Ref: docs/REFERENCE.md#HW-TRACK & docs/PHYSICAL_DEFECTS.md#PHY-15
MIN_LIDAR_PLANE_HEIGHT_M = 0.15
EXPECTED_OBSTACLE_HEIGHT_M = 0.20

# Ref: GLOSSARY.md (_Avoid_ terms)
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


def _parse_floats(raw: str) -> list[float]:
    return [float(v) for v in raw.split()]


def test_obstacles_and_pink_dividers_exceed_lidar_scan_plane() -> None:
    """All obstacles and pink_parking_zone posts must be >= 0.15 m (0.20 m) and intersect 0.15 m."""
    root = ET.parse(OBSTACLES_WORLD_PATH).getroot()
    models = {m.attrib['name']: m for m in root.iter('model')}

    for pillar_name in ('red_pillar', 'green_pillar'):
        pillar = models[pillar_name]
        pose_z = _parse_floats(pillar.find('pose').text)[2]
        cyl_len = float(pillar.find('.//collision/geometry/cylinder/length').text)
        assert cyl_len >= MIN_LIDAR_PLANE_HEIGHT_M
        assert cyl_len == pytest.approx(EXPECTED_OBSTACLE_HEIGHT_M, abs=1e-4)
        assert pose_z - cyl_len / 2.0 <= MIN_LIDAR_PLANE_HEIGHT_M <= pose_z + cyl_len / 2.0

    pink = models['pink_parking_zone']
    for post_col_name in ('left_post', 'right_post'):
        col = pink.find(f'.//collision[@name="{post_col_name}"]')
        assert col is not None, f'Missing collision {post_col_name}'
        pose_z = _parse_floats(col.find('pose').text)[2]
        box_z = _parse_floats(col.find('geometry/box/size').text)[2]
        assert box_z >= MIN_LIDAR_PLANE_HEIGHT_M
        assert box_z == pytest.approx(EXPECTED_OBSTACLE_HEIGHT_M, abs=1e-4)
        assert pose_z - box_z / 2.0 <= MIN_LIDAR_PLANE_HEIGHT_M <= pose_z + box_z / 2.0

    for post_vis_name in ('left_post_visual', 'right_post_visual'):
        vis = pink.find(f'.//visual[@name="{post_vis_name}"]')
        assert vis is not None, f'Missing visual {post_vis_name}'
        box_z = _parse_floats(vis.find('geometry/box/size').text)[2]
        assert box_z == pytest.approx(EXPECTED_OBSTACLE_HEIGHT_M, abs=1e-4)


def test_obstacles_sdf_ref_annotations_and_zero_avoid_terms() -> None:
    """r550_track_obstacles.sdf must carry #PHY-15 / #HW-TRACK Ref and zero _Avoid_ terms."""
    text = OBSTACLES_WORLD_PATH.read_text(encoding='utf-8')
    assert 'docs/PHYSICAL_DEFECTS.md#PHY-15' in text
    assert 'docs/REFERENCE.md#HW-TRACK' in text
    for term in AVOID_TERMS:
        assert term not in text, f'Forbidden _Avoid_ term {term!r} found in {OBSTACLES_WORLD_PATH}'
