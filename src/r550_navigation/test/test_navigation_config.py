"""Configuration invariant and ROS 2 integration tests for r550_navigation."""

from __future__ import annotations

import ast
import pathlib
import xml.etree.ElementTree as ET

import pytest
import yaml


PKG_ROOT = pathlib.Path(__file__).resolve().parent.parent
CONFIG_DIR = PKG_ROOT / 'config'
LAUNCH_DIR = PKG_ROOT / 'launch'

EXPECTED_FOOTPRINT = [
    [-0.031, -0.095],
    [-0.031, 0.095],
    [0.240, 0.095],
    [0.240, -0.095],
]


def _load_yaml(path: pathlib.Path) -> dict:
    assert path.is_file(), f'Missing config file: {path}'
    with path.open('r', encoding='utf-8') as fh:
        data = yaml.safe_load(fh)
    assert isinstance(data, dict), f'Expected dict YAML in {path}'
    return data


def test_package_static_isolation() -> None:
    """No cross-package r550_* imports, cv_bridge, gradio, or ground_truth."""
    for py_path in list((PKG_ROOT / 'r550_navigation').rglob('*.py')) + list(
        LAUNCH_DIR.glob('*.py')
    ):
        text = py_path.read_text(encoding='utf-8')
        assert 'ground_truth' not in text, f'Forbidden ground_truth reference in {py_path}'
        tree = ast.parse(text, filename=str(py_path))
        for node in ast.walk(tree):
            if isinstance(node, ast.Import):
                for alias in node.names:
                    top = alias.name.split('.')[0]
                    assert not top.startswith('r550_') or top == 'r550_navigation'
                    assert top not in ('cv_bridge', 'gradio')
            elif isinstance(node, ast.ImportFrom) and node.module:
                top = node.module.split('.')[0]
                assert not top.startswith('r550_') or top == 'r550_navigation'
                assert top not in ('cv_bridge', 'gradio')


def test_ekf_config_invariants() -> None:
    """EKF fuses /odom vx+vy=0 (excluding wheel vyaw) and /imu/data vyaw."""
    ekf = _load_yaml(CONFIG_DIR / 'ekf.yaml')
    params = ekf['ekf_filter_node']['ros__parameters']

    assert params['two_d_mode'] is True
    assert params['frequency'] == pytest.approx(30.0)
    assert params['publish_tf'] is True
    assert params['odom_frame'] == 'odom'
    assert params['base_link_frame'] == 'base_link'
    assert params['world_frame'] == 'odom'

    assert params['odom0'] == '/odom'
    odom_cfg = params['odom0_config']
    assert len(odom_cfg) == 15
    assert odom_cfg[6] is True   # vx
    assert odom_cfg[7] is True   # vy = 0 constraint
    assert odom_cfg[11] is False  # strictly exclude wheel vyaw

    assert params['imu0'] == '/imu/data'
    imu_cfg = params['imu0_config']
    assert len(imu_cfg) == 15
    assert imu_cfg[11] is True   # gyro vyaw after ZUPT
    assert not any(imu_cfg[i] for i in range(15) if i != 11)


def test_slam_toolbox_config_invariants() -> None:
    """Online SLAM uses 0.02 m map, loop closing, and inf_is_valid: false."""
    slam = _load_yaml(CONFIG_DIR / 'slam_toolbox.yaml')
    params = slam['slam_toolbox']['ros__parameters']

    assert params['mode'] == 'mapping'
    assert params['resolution'] == pytest.approx(0.02)
    assert params['map_frame'] == 'map'
    assert params['odom_frame'] == 'odom'
    assert params['base_frame'] == 'base_link'
    assert params['scan_topic'] == '/scan'
    assert params['do_loop_closing'] is True
    assert params['inf_is_valid'] is False


def test_nav2_ackermann_and_costmap_invariants() -> None:
    """Nav2 uses Dubins SmacHybrid, non-spinning RPP, R550 footprint, and inf_is_valid: false."""
    nav2 = _load_yaml(CONFIG_DIR / 'nav2_r550.yaml')

    planner = nav2['planner_server']['ros__parameters']['GridBased']
    assert planner['plugin'] == 'nav2_smac_planner::SmacPlannerHybrid'
    assert planner['motion_model_for_search'] == 'DUBIN'
    assert planner['allow_reverse_expansion'] is False
    assert planner['minimum_turning_radius'] >= 0.38

    ctrl_params = nav2['controller_server']['ros__parameters']
    assert ctrl_params['enable_stamped_cmd_vel'] is False
    assert ctrl_params['odom_topic'] == '/odometry/filtered'
    rpp = ctrl_params['FollowPath']
    assert rpp['plugin'] == 'nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController'
    assert rpp['use_rotate_to_heading'] is False
    assert rpp['allow_reversing'] is False

    bt_params = nav2['bt_navigator']['ros__parameters']
    assert bt_params['odom_topic'] == '/odometry/filtered'
    assert 'bt_r550_nav_to_pose.xml' in bt_params['default_nav_to_pose_bt_xml']

    for costmap_key in ('local_costmap', 'global_costmap'):
        cm = nav2[costmap_key][costmap_key]['ros__parameters']
        fp = yaml.safe_load(cm['footprint']) if isinstance(cm['footprint'], str) else cm['footprint']
        assert len(fp) == len(EXPECTED_FOOTPRINT)
        for got_pt, exp_pt in zip(fp, EXPECTED_FOOTPRINT):
            assert got_pt == pytest.approx(exp_pt)
        assert cm['resolution'] == pytest.approx(0.02)

        obs_scan = cm['obstacle_layer']['scan']
        assert obs_scan['topic'] == '/scan'
        assert obs_scan['inf_is_valid'] is False

        inf = cm['inflation_layer']
        assert 0.16 <= inf['inflation_radius'] <= 0.20

    global_cm = nav2['global_costmap']['global_costmap']['ros__parameters']
    assert 'static_layer' in global_cm['plugins']
    assert global_cm['static_layer']['map_topic'] == '/map'


def test_bt_xml_has_zero_spin_nodes() -> None:
    """Ackermann BT XML must parse cleanly and contain zero <Spin> nodes."""
    bt_path = CONFIG_DIR / 'bt_r550_nav_to_pose.xml'
    assert bt_path.is_file(), f'Missing BT XML: {bt_path}'
    tree = ET.parse(bt_path)
    root = tree.getroot()
    spin_nodes = [el for el in root.iter() if el.tag.lower() == 'spin']
    assert spin_nodes == [], f'Ackermann BT must never contain <Spin>: {spin_nodes}'


def test_settings_schema_manifest_contract() -> None:
    """settings_schema.yaml conforms to Part 4 manifest contract."""
    schema = _load_yaml(CONFIG_DIR / 'settings_schema.yaml')
    assert schema['group_id']
    assert schema['title']
    assert schema['node'].startswith('/')
    assert isinstance(schema['fields'], list) and len(schema['fields']) >= 3
    valid_types = {'number', 'slider', 'boolean', 'select', 'text'}
    for field in schema['fields']:
        assert field['name']
        assert field['label']
        assert field['type'] in valid_types
