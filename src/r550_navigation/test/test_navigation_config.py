"""Configuration invariant and ROS 2 integration tests for r550_navigation."""

from __future__ import annotations

import ast
import math
import os
import pathlib
import re
import shutil
import signal
import subprocess
import tempfile
import time
import xml.etree.ElementTree as ET

import pytest
import yaml


PKG_ROOT = pathlib.Path(__file__).resolve().parent.parent
REPO_ROOT = PKG_ROOT.parent.parent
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
    """Online SLAM uses 0.02 m map, anti-drift scan-matching/loop-closing defaults, and inf_is_valid: false."""
    slam = _load_yaml(CONFIG_DIR / 'slam_toolbox.yaml')
    params = slam['slam_toolbox']['ros__parameters']

    assert params['mode'] == 'mapping'
    assert params['resolution'] == pytest.approx(0.02)
    assert params['map_frame'] == 'map'
    assert params['odom_frame'] == 'odom'
    assert params['base_frame'] == 'base_link'
    assert params['scan_topic'] == '/scan'
    assert params['use_scan_matching'] is False
    assert params['do_loop_closing'] is False
    assert params['inf_is_valid'] is False
    assert params['restamp_tf'] is True
    assert params['transform_timeout'] == pytest.approx(0.5)


def test_nav2_ackermann_and_costmap_invariants() -> None:
    """Nav2 uses Reeds-Shepp SmacHybrid, non-spinning reversing RPP, R550 footprint, and inf_is_valid: false."""
    nav2 = _load_yaml(CONFIG_DIR / 'nav2_r550.yaml')

    planner_params = nav2['planner_server']['ros__parameters']
    assert planner_params['expected_planner_frequency'] == pytest.approx(2.0)
    planner = planner_params['GridBased']
    assert planner['plugin'] == 'nav2_smac_planner::SmacPlannerHybrid'
    assert planner['motion_model_for_search'] == 'REEDS_SHEPP'
    assert planner['allow_reverse_expansion'] is True
    assert planner['allow_unknown'] is False
    assert planner['minimum_turning_radius'] == pytest.approx(0.36)
    assert planner['reverse_penalty'] == pytest.approx(5.0)
    assert planner['change_penalty'] == pytest.approx(1.0)

    ctrl_params = nav2['controller_server']['ros__parameters']
    assert ctrl_params['enable_stamped_cmd_vel'] is False
    assert ctrl_params['odom_topic'] == '/odometry/filtered'
    rpp = ctrl_params['FollowPath']
    assert rpp['plugin'] == 'nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController'
    assert rpp['use_rotate_to_heading'] is False
    assert rpp['allow_reversing'] is True
    assert rpp['transform_tolerance'] == pytest.approx(0.5)

    bt_params = nav2['bt_navigator']['ros__parameters']
    assert bt_params['odom_topic'] == '/odometry/filtered'
    assert bt_params['transform_tolerance'] == pytest.approx(0.5)
    assert 'bt_r550_nav_to_pose.xml' in bt_params['default_nav_to_pose_bt_xml']

    beh_params = nav2['behavior_server']['ros__parameters']
    assert beh_params['transform_tolerance'] == pytest.approx(0.5)

    for costmap_key in ('local_costmap', 'global_costmap'):
        cm = nav2[costmap_key][costmap_key]['ros__parameters']
        assert cm['transform_tolerance'] == pytest.approx(0.5)
        fp = yaml.safe_load(cm['footprint']) if isinstance(cm['footprint'], str) else cm['footprint']
        assert len(fp) == len(EXPECTED_FOOTPRINT)
        for got_pt, exp_pt in zip(fp, EXPECTED_FOOTPRINT):
            assert got_pt == pytest.approx(exp_pt)
        assert cm['resolution'] == pytest.approx(0.02)

        obs_scan = cm['obstacle_layer']['scan']
        assert obs_scan['topic'] == '/scan'
        assert obs_scan['inf_is_valid'] is False

        inf = cm['inflation_layer']
        assert 0.27 <= inf['inflation_radius'] <= 0.35
        assert inf['cost_scaling_factor'] == pytest.approx(10.0)

    global_cm = nav2['global_costmap']['global_costmap']['ros__parameters']
    assert 'static_layer' in global_cm['plugins']
    assert global_cm['static_layer']['map_topic'] == '/map'


def test_bt_xml_has_zero_spin_nodes() -> None:
    """Ackermann BT XML must parse cleanly and contain zero <Spin> or <BackUp> nodes."""
    bt_path = CONFIG_DIR / 'bt_r550_nav_to_pose.xml'
    assert bt_path.is_file(), f'Missing BT XML: {bt_path}'
    tree = ET.parse(bt_path)
    root = tree.getroot()
    spin_nodes = [el for el in root.iter() if el.tag.lower() == 'spin']
    assert spin_nodes == [], f'Ackermann BT must never contain <Spin>: {spin_nodes}'
    backup_nodes = [el for el in root.iter() if el.tag.lower() == 'backup']
    assert backup_nodes == [], f'Ackermann BT must never contain <BackUp>: {backup_nodes}'


def test_settings_schema_manifest_contract() -> None:
    """settings_schema.yaml conforms to Part 4 manifest contract with all 3 navigation groups."""
    schema = _load_yaml(CONFIG_DIR / 'settings_schema.yaml')
    assert isinstance(schema.get('groups'), list)
    by_id = {g['group_id']: g for g in schema['groups']}
    assert set(by_id) == {'nav_controller', 'nav_costmap', 'slam_toolbox'}

    expected_fields = {
        'nav_controller': (
            '/controller_server',
            {
                'FollowPath.desired_linear_vel',
                'FollowPath.regulated_linear_scaling_min_speed',
                'FollowPath.lookahead_dist',
                'FollowPath.curvature_lookahead_dist',
                'FollowPath.min_approach_linear_velocity',
                'FollowPath.max_angular_accel',
            },
        ),
        'nav_costmap': (
            '/local_costmap/local_costmap',
            {'inflation_layer.inflation_radius', 'inflation_layer.cost_scaling_factor'},
        ),
        'slam_toolbox': (
            '/slam_toolbox',
            {
                'use_scan_matching',
                'do_loop_closing',
                'distance_variance_penalty',
                'angle_variance_penalty',
                'minimum_angle_penalty',
                'minimum_distance_penalty',
            },
        ),
    }

    assert by_id['nav_costmap'].get('sync_nodes') == ['/global_costmap/global_costmap']

    valid_types = {'number', 'slider', 'boolean', 'select', 'text'}
    for gid, (exp_node, exp_names) in expected_fields.items():
        group = by_id[gid]
        assert group['title']
        assert group['node'] == exp_node
        fields = group['fields']
        assert {f['name'] for f in fields} >= exp_names
        for field in fields:
            assert field['name']
            assert field['label']
            assert field['type'] in valid_types

    # Unified real + sim anti-drift SLAM defaults in settings_schema.yaml
    # Ref: docs/PHYSICAL_DEFECTS.md#PHY-08
    slam_fields = {f['name']: f for f in by_id['slam_toolbox']['fields']}
    assert slam_fields['use_scan_matching']['default'] is False
    assert slam_fields['do_loop_closing']['default'] is False


def test_config_ref_annotations_and_glossary_hygiene() -> None:
    """Ticket 07 steering/SLAM params carry valid # Ref: tags and zero _Avoid_ glossary terms."""
    nav2_text = (CONFIG_DIR / 'nav2_r550.yaml').read_text(encoding='utf-8')
    slam_text = (CONFIG_DIR / 'slam_toolbox.yaml').read_text(encoding='utf-8')
    schema_text = (CONFIG_DIR / 'settings_schema.yaml').read_text(encoding='utf-8')

    # Required defect references from Ticket 07
    assert 'docs/PHYSICAL_DEFECTS.md#PHY-02' in nav2_text
    assert 'docs/PHYSICAL_DEFECTS.md#PHY-04' in nav2_text
    assert 'docs/PHYSICAL_DEFECTS.md#PHY-06' in nav2_text
    assert 'docs/PHYSICAL_DEFECTS.md#PHY-04' in slam_text
    assert 'docs/PHYSICAL_DEFECTS.md#PHY-08' in slam_text
    assert 'docs/PHYSICAL_DEFECTS.md#PHY-08' in schema_text

    # Every # Ref: target in config/*.yaml must resolve to an existing repo file (and anchor if present)
    ref_pattern = re.compile(r'#\s*Ref:\s*([^\s)#]+)(?:#([A-Za-z0-9_-]+))?')
    for yaml_path in sorted(CONFIG_DIR.glob('*.yaml')):
        text = yaml_path.read_text(encoding='utf-8')
        for rel_file, anchor in ref_pattern.findall(text):
            target = REPO_ROOT / rel_file
            assert target.is_file(), f'Broken # Ref: {rel_file} in {yaml_path.name}'
            if anchor:
                doc_text = target.read_text(encoding='utf-8')
                assert f'#{anchor}' in doc_text, f'Missing anchor #{anchor} in {rel_file}'

    # Zero _Avoid_ glossary terms in src/r550_navigation/
    glossary_path = REPO_ROOT / 'GLOSSARY.md'
    assert glossary_path.is_file()
    avoid_terms: list[str] = []
    for line in glossary_path.read_text(encoding='utf-8').splitlines():
        if line.startswith('_Avoid_:'):
            raw = line.split(':', 1)[1]
            avoid_terms.extend(t.strip() for t in raw.split(',') if t.strip())
    assert avoid_terms, 'Failed to parse _Avoid_ terms from GLOSSARY.md'

    for fpath in list(CONFIG_DIR.glob('*')) + list(LAUNCH_DIR.glob('*.py')) + list(
        (PKG_ROOT / 'r550_navigation').rglob('*.py')
    ):
        if fpath.is_file():
            content = fpath.read_text(encoding='utf-8')
            for term in avoid_terms:
                assert term not in content, f'Forbidden glossary _Avoid_ term {term!r} in {fpath}'


def test_ament_index_settings_schema_registered() -> None:
    """r550_navigation is registered in ament_index r550_settings_schema."""
    ament_pkg = pytest.importorskip('ament_index_python.packages')
    ament_res = pytest.importorskip('ament_index_python.resources')
    resources = ament_res.get_resources('r550_settings_schema')
    assert 'r550_navigation' in resources
    content, _prefix = ament_res.get_resource('r550_settings_schema', 'r550_navigation')
    rel_path = content.strip()
    share_dir = pathlib.Path(ament_pkg.get_package_share_directory('r550_navigation'))
    assert (share_dir / rel_path).is_file()
    assert (share_dir / 'settings_schema.yaml').is_file()


def test_navigation_launch_show_args() -> None:
    """navigation.launch.py --show-args succeeds and declares required arguments."""
    if shutil.which('ros2') is None:
        pytest.skip('ros2 CLI unavailable on host')
    res = subprocess.run(
        ['ros2', 'launch', 'r550_navigation', 'navigation.launch.py', '--show-args'],
        capture_output=True,
        text=True,
        check=False,
    )
    assert res.returncode == 0, f'--show-args failed:\n{res.stdout}\n{res.stderr}'
    for arg_name in ('use_sim_time', 'overrides_file', 'autostart'):
        assert arg_name in res.stdout


def test_navigation_launch_live_ros_graph_and_overrides() -> None:
    """Launch EKF + SLAM + Nav2 in r550-ros2:sim, check lifecycle, services, topics, overrides."""
    if shutil.which('ros2') is None:
        pytest.skip('ros2 CLI unavailable on host')
    rclpy = pytest.importorskip('rclpy')
    TransformStamped = pytest.importorskip('geometry_msgs.msg').TransformStamped
    GetState = pytest.importorskip('lifecycle_msgs.srv').GetState
    nav_msgs = pytest.importorskip('nav_msgs.msg')
    OccupancyGrid, Odometry = nav_msgs.OccupancyGrid, nav_msgs.Odometry
    GetParameters = pytest.importorskip('rcl_interfaces.srv').GetParameters
    SingleThreadedExecutor = pytest.importorskip('rclpy.executors').SingleThreadedExecutor
    Node = pytest.importorskip('rclpy.node').Node
    qos_mod = pytest.importorskip('rclpy.qos')
    DurabilityPolicy, QoSProfile, ReliabilityPolicy = (
        qos_mod.DurabilityPolicy,
        qos_mod.QoSProfile,
        qos_mod.ReliabilityPolicy,
    )
    sensor_msgs = pytest.importorskip('sensor_msgs.msg')
    Imu, LaserScan = sensor_msgs.Imu, sensor_msgs.LaserScan
    TFMessage = pytest.importorskip('tf2_msgs.msg').TFMessage
    StaticTransformBroadcaster = pytest.importorskip('tf2_ros').StaticTransformBroadcaster
    overrides_data = {
        '/r550_base': {
            'ros__parameters': {
                'max_vx': 0.25,
            }
        },
        '/controller_server': {
            'ros__parameters': {
                'FollowPath.desired_linear_vel': 0.22,
            }
        },
    }
    with tempfile.NamedTemporaryFile('w', suffix='.yaml', delete=False, encoding='utf-8') as fh:
        yaml.safe_dump(overrides_data, fh)
        overrides_path = fh.name

    env = os.environ.copy()
    env['ROS_DOMAIN_ID'] = '94'

    proc = subprocess.Popen(
        [
            'ros2',
            'launch',
            'r550_navigation',
            'navigation.launch.py',
            'use_sim_time:=false',
            'autostart:=true',
            f'overrides_file:={overrides_path}',
        ],
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
        env=env,
        start_new_session=True,
    )

    ctx = rclpy.Context()
    ctx.init(domain_id=94)
    probe = Node('nav_smoke_probe', context=ctx)
    executor = SingleThreadedExecutor(context=ctx)
    executor.add_node(probe)

    static_tf = StaticTransformBroadcaster(probe)
    tf_laser = TransformStamped()
    tf_laser.header.frame_id = 'base_link'
    tf_laser.child_frame_id = 'laser_link'
    tf_laser.transform.translation.x = 0.13
    tf_laser.transform.translation.z = 0.115
    tf_laser.transform.rotation.w = 1.0

    tf_imu = TransformStamped()
    tf_imu.header.frame_id = 'base_link'
    tf_imu.child_frame_id = 'imu_link'
    tf_imu.transform.rotation.w = 1.0
    static_tf.sendTransform([tf_laser, tf_imu])

    odom_pub = probe.create_publisher(Odometry, '/odom', 10)
    imu_pub = probe.create_publisher(Imu, '/imu/data', 10)
    scan_pub = probe.create_publisher(LaserScan, '/scan', 10)

    filtered_odoms: list[Odometry] = []
    maps: list[OccupancyGrid] = []
    tfs: list[TFMessage] = []

    map_qos = QoSProfile(
        depth=1,
        durability=DurabilityPolicy.TRANSIENT_LOCAL,
        reliability=ReliabilityPolicy.RELIABLE,
    )
    probe.create_subscription(Odometry, '/odometry/filtered', filtered_odoms.append, 10)
    probe.create_subscription(OccupancyGrid, '/map', maps.append, map_qos)
    probe.create_subscription(TFMessage, '/tf', tfs.append, 100)

    lifecycle_nodes = (
        'slam_toolbox',
        'controller_server',
        'planner_server',
        'behavior_server',
        'bt_navigator',
    )
    state_clients = {
        name: probe.create_client(GetState, f'/{name}/get_state')
        for name in lifecycle_nodes
    }
    ctrl_param_cli = probe.create_client(GetParameters, '/controller_server/get_parameters')

    try:
        expected_nodes = {
            'ekf_filter_node',
            'slam_toolbox',
            'controller_server',
            'planner_server',
            'behavior_server',
            'bt_navigator',
            'lifecycle_manager_navigation',
        }

        def _publish_sensors() -> None:
            now_msg = probe.get_clock().now().to_msg()
            odom = Odometry()
            odom.header.stamp = now_msg
            odom.header.frame_id = 'odom'
            odom.child_frame_id = 'base_link'
            odom.pose.pose.orientation.w = 1.0
            odom.twist.covariance[0] = 0.001
            odom.twist.covariance[7] = 0.001
            odom_pub.publish(odom)

            imu = Imu()
            imu.header.stamp = now_msg
            imu.header.frame_id = 'imu_link'
            imu.orientation.w = 1.0
            imu.angular_velocity_covariance[8] = 1.0e-6
            imu_pub.publish(imu)

            scan = LaserScan()
            scan.header.stamp = now_msg
            scan.header.frame_id = 'laser_link'
            scan.angle_min = 0.0
            scan.angle_increment = 2.0 * math.pi / 480.0
            scan.angle_max = scan.angle_increment * 479.0
            scan.range_min = 0.1
            scan.range_max = 12.0
            scan.ranges = [0.8] * 480
            scan_pub.publish(scan)

        deadline = time.monotonic() + 30.0
        nodes_ready = False
        while time.monotonic() < deadline:
            if proc.poll() is not None:
                out = proc.stdout.read() if proc.stdout else ''
                pytest.fail(f'navigation.launch.py exited early ({proc.returncode}):\n{out}')
            _publish_sensors()
            executor.spin_once(timeout_sec=0.1)
            discovered = set(probe.get_node_names())
            if expected_nodes.issubset(discovered):
                nodes_ready = True
                break

        assert nodes_ready, f'Missing nodes: {expected_nodes - set(probe.get_node_names())}'

        # Wait for all managed lifecycle nodes to become active (id == 3)
        active_deadline = time.monotonic() + 25.0
        active_states = {name: False for name in lifecycle_nodes}
        while time.monotonic() < active_deadline and not all(active_states.values()):
            _publish_sensors()
            for name, cli in state_clients.items():
                if not active_states[name] and cli.service_is_ready():
                    fut = cli.call_async(GetState.Request())
                    while not fut.done() and time.monotonic() < active_deadline:
                        executor.spin_once(timeout_sec=0.05)
                    if fut.done() and fut.result() is not None:
                        active_states[name] = fut.result().current_state.id == 3
            executor.spin_once(timeout_sec=0.1)

        for name, is_active in active_states.items():
            assert is_active, f'{name} did not reach ACTIVE state'

        # Verify /slam_toolbox/reset service exists on graph
        services = dict(probe.get_service_names_and_types())
        assert '/slam_toolbox/reset' in services

        # Verify controller_server publishes Twist to /cmd_vel_nav (and nothing publishes /cmd_vel)
        nav_pubs = probe.get_publishers_info_by_topic('/cmd_vel_nav')
        assert any(
            p.node_name == 'controller_server' and p.topic_type == 'geometry_msgs/msg/Twist'
            for p in nav_pubs
        ), f'Expected controller_server Twist publisher on /cmd_vel_nav, got {nav_pubs}'
        assert probe.get_publishers_info_by_topic('/cmd_vel') == []

        # Verify overrides_file took effect and settings_schema parameter names match live nodes
        schema = _load_yaml(CONFIG_DIR / 'settings_schema.yaml')
        for group in schema['groups']:
            targets = [group['node'], *group.get('sync_nodes', [])]
            schema_param_names = [f['name'] for f in group['fields']]
            for target_node in targets:
                cli = (
                    ctrl_param_cli
                    if target_node == '/controller_server'
                    else probe.create_client(GetParameters, f'{target_node}/get_parameters')
                )
                assert cli.wait_for_service(timeout_sec=5.0), f'Missing {target_node}/get_parameters'
                fut = cli.call_async(GetParameters.Request(names=schema_param_names))
                param_deadline = time.monotonic() + 5.0
                while not fut.done() and time.monotonic() < param_deadline:
                    executor.spin_once(timeout_sec=0.05)
                assert fut.done() and fut.result() is not None
                values = fut.result().values
                assert len(values) == len(schema_param_names)
                if target_node == '/controller_server':
                    assert values[0].type != 0  # ParameterType.PARAMETER_NOT_SET == 0
                    assert values[0].double_value == pytest.approx(0.22)
                for name, val in zip(schema_param_names, values):
                    assert val.type != 0, f'Schema field {name} is not declared on {target_node}'

        # Wait for EKF (/odometry/filtered + TF odom->base_link) and SLAM (/map + TF map->odom)
        data_deadline = time.monotonic() + 15.0
        saw_odom_tf = False
        saw_map_tf = False
        while time.monotonic() < data_deadline:
            _publish_sensors()
            executor.spin_once(timeout_sec=0.1)
            for msg in tfs:
                for tr in msg.transforms:
                    if tr.header.frame_id == 'odom' and tr.child_frame_id == 'base_link':
                        saw_odom_tf = True
                    if tr.header.frame_id == 'map' and tr.child_frame_id == 'odom':
                        saw_map_tf = True
            if filtered_odoms and maps and saw_odom_tf and saw_map_tf:
                break

        assert filtered_odoms, 'EKF did not publish /odometry/filtered'
        assert saw_odom_tf, 'EKF did not publish odom -> base_link TF'
        assert maps, 'slam_toolbox did not publish /map'
        assert saw_map_tf, 'slam_toolbox did not publish map -> odom TF'
    finally:
        executor.remove_node(probe)
        probe.destroy_node()
        ctx.shutdown()
        try:
            os.killpg(proc.pid, signal.SIGTERM)
        except ProcessLookupError:
            pass
        try:
            proc.wait(timeout=8)
        except subprocess.TimeoutExpired:
            try:
                os.killpg(proc.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
            proc.wait(timeout=5)
        if os.path.exists(overrides_path):
            os.unlink(overrides_path)
