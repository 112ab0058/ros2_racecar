"""Contract tests for r550_sim SDF model vs r550_description URDF and track worlds."""

from __future__ import annotations

import math
import pathlib
import subprocess
import xml.etree.ElementTree as ET

import pytest


PKG_ROOT = pathlib.Path(__file__).resolve().parent.parent
SRC_ROOT = PKG_ROOT.parent
URDF_PATH = SRC_ROOT / 'r550_description' / 'urdf' / 'r550.urdf'
MODEL_SDF_PATH = PKG_ROOT / 'models' / 'r550' / 'model.sdf'
MODEL_CONFIG_PATH = PKG_ROOT / 'models' / 'r550' / 'model.config'
TRACK_WORLD_PATH = PKG_ROOT / 'worlds' / 'r550_track.sdf'
OBSTACLES_WORLD_PATH = PKG_ROOT / 'worlds' / 'r550_track_obstacles.sdf'


def _parse_floats(raw: str) -> list[float]:
    return [float(v) for v in raw.split()]


def _load_model() -> ET.Element:
    assert MODEL_SDF_PATH.is_file(), f'Missing {MODEL_SDF_PATH}'
    return ET.parse(MODEL_SDF_PATH).getroot()


def _load_urdf() -> tuple[dict[str, ET.Element], dict[str, ET.Element]]:
    assert URDF_PATH.is_file(), f'Missing {URDF_PATH}'
    root = ET.parse(URDF_PATH).getroot()
    links = {el.attrib['name']: el for el in root.findall('link')}
    joints = {el.attrib['name']: el for el in root.findall('joint')}
    return links, joints


def _find_plugin(root: ET.Element, name: str) -> ET.Element:
    for plugin in root.iter('plugin'):
        if plugin.attrib.get('name') == name:
            return plugin
    raise KeyError(f'Plugin {name!r} not found')


def _link_pose(root: ET.Element, name: str) -> list[float]:
    for link in root.iter('link'):
        if link.attrib.get('name') == name:
            return _parse_floats(link.find('pose').text)
    raise KeyError(f'Link {name!r} not found')


def test_sdf_files_validate_with_gz_sdf() -> None:
    assert MODEL_CONFIG_PATH.is_file()
    for path in (MODEL_SDF_PATH, TRACK_WORLD_PATH, OBSTACLES_WORLD_PATH):
        assert path.is_file(), f'Missing SDF: {path}'
        res = subprocess.run(
            ['gz', 'sdf', '-k', str(path)],
            capture_output=True,
            text=True,
            check=False,
        )
        assert res.returncode == 0, f'gz sdf -k {path} failed:\n{res.stdout}\n{res.stderr}'


def test_model_geometry_matches_urdf_and_constants() -> None:
    sdf = _load_model()
    urdf_links, urdf_joints = _load_urdf()

    # Body footprint & size match URDF base_link collision/visual
    urdf_box = urdf_links['base_link'].find('collision/geometry/box')
    urdf_box_xyz = _parse_floats(urdf_links['base_link'].find('collision/origin').attrib['xyz'])
    urdf_box_size = _parse_floats(urdf_box.attrib['size'])

    sdf_body = sdf.find('.//link[@name="base_link"]/collision[@name="body"]')
    assert sdf_body is not None
    sdf_body_pose = _parse_floats(sdf_body.find('pose').text)
    sdf_body_size = _parse_floats(sdf_body.find('geometry/box/size').text)
    assert sdf_body_pose[:3] == pytest.approx(urdf_box_xyz, abs=1e-4)
    assert sdf_body_size == pytest.approx(urdf_box_size, abs=1e-4)

    # Wheelbase and track match URDF joints
    fl_urdf = _parse_floats(urdf_joints['front_left_wheel_joint'].find('origin').attrib['xyz'])
    fr_urdf = _parse_floats(urdf_joints['front_right_wheel_joint'].find('origin').attrib['xyz'])
    rl_urdf = _parse_floats(urdf_joints['rear_left_wheel_joint'].find('origin').attrib['xyz'])
    rr_urdf = _parse_floats(urdf_joints['rear_right_wheel_joint'].find('origin').attrib['xyz'])

    assert _link_pose(sdf, 'front_left_steer')[:2] == pytest.approx(fl_urdf[:2], abs=1e-4)
    assert _link_pose(sdf, 'front_right_steer')[:2] == pytest.approx(fr_urdf[:2], abs=1e-4)
    assert _link_pose(sdf, 'rear_left_wheel')[:2] == pytest.approx(rl_urdf[:2], abs=1e-4)
    assert _link_pose(sdf, 'rear_right_wheel')[:2] == pytest.approx(rr_urdf[:2], abs=1e-4)

    # Ackermann plugin matches wheelbase, track, steer_p_gain=20, and no internal speed clip
    ack_el = _find_plugin(sdf, 'gz::sim::systems::AckermannSteering')
    ack = {c.tag: c.text for c in ack_el}
    assert ack_el.attrib['filename'] == 'gz-sim-ackermann-steering-system'
    assert float(ack['wheel_base']) == pytest.approx(0.144, abs=1e-4)
    assert float(ack['wheel_separation']) == pytest.approx(0.162, abs=1e-4)
    assert float(ack['kingpin_width']) == pytest.approx(0.162, abs=1e-4)
    assert float(ack['wheel_radius']) == pytest.approx(0.0342, abs=1e-3)
    assert float(ack['steer_p_gain']) == pytest.approx(20.0, abs=1e-3)
    assert ack['left_joint'].startswith('rear_') and ack['right_joint'].startswith('rear_')
    assert ack['topic'] == '/sim/cmd_vel'
    for forbidden in ('min_velocity', 'max_velocity', 'min_acceleration', 'max_acceleration'):
        assert forbidden not in ack, f'{forbidden} distorts angular curvature in gz-sim 8'

    # Wheel cylinder geometries match plugin wheel_radius and URDF wheel width (0.028)
    for wheel in ('rear_left_wheel', 'rear_right_wheel', 'front_left_wheel', 'front_right_wheel'):
        cyl = sdf.find(f'.//link[@name="{wheel}"]/collision/geometry/cylinder')
        assert cyl is not None
        assert float(cyl.find('radius').text) == pytest.approx(float(ack['wheel_radius']), abs=1e-5)
        assert float(cyl.find('length').text) == pytest.approx(0.028, abs=1e-4)


def test_model_sensors_match_urdf_poses_and_specs() -> None:
    sdf = _load_model()
    _, urdf_joints = _load_urdf()

    base_link = sdf.find('.//link[@name="base_link"]')
    assert base_link is not None
    visual_names = {v.attrib['name'] for v in base_link.findall('visual')}
    sensor_names = {s.attrib['name'] for s in base_link.findall('sensor')}
    assert visual_names.isdisjoint(sensor_names), (
        f'Visual and sensor names must not collide (gz-sim 8 segfault): {visual_names & sensor_names}'
    )

    sensors = {s.attrib['name']: s for s in sdf.iter('sensor')}

    # GPU Lidar: 480 beams, 10 Hz, matches laser_joint
    lidar = sensors['lidar']
    assert lidar.attrib['type'] == 'gpu_lidar'
    assert lidar.find('gz_frame_id').text == 'laser_link'
    assert int(lidar.find('.//samples').text) == 480
    assert float(lidar.find('update_rate').text) == pytest.approx(10.0)
    urdf_laser = _parse_floats(urdf_joints['laser_joint'].find('origin').attrib['xyz'])
    assert _parse_floats(lidar.find('pose').text)[:3] == pytest.approx(urdf_laser, abs=1e-4)

    # IMU: 20 Hz, matches imu_joint
    imu = sensors['imu']
    assert imu.attrib['type'] == 'imu'
    assert imu.find('gz_frame_id').text == 'imu_link'
    assert float(imu.find('update_rate').text) == pytest.approx(20.0)
    urdf_imu = _parse_floats(urdf_joints['imu_joint'].find('origin').attrib['xyz'])
    assert _parse_floats(imu.find('pose').text)[:3] == pytest.approx(urdf_imu, abs=1e-4)

    # RGB Camera: matches camera_joint pose & c70 aspect/FOV
    cam = sensors['camera']
    assert cam.attrib['type'] == 'camera'
    urdf_cam_xyz = _parse_floats(urdf_joints['camera_joint'].find('origin').attrib['xyz'])
    urdf_cam_rpy = _parse_floats(urdf_joints['camera_joint'].find('origin').attrib['rpy'])
    cam_pose = _parse_floats(cam.find('pose').text)
    assert cam_pose[:3] == pytest.approx(urdf_cam_xyz, abs=1e-4)
    assert cam_pose[3:] == pytest.approx(urdf_cam_rpy, abs=1e-4)

    width = int(cam.find('.//image/width').text)
    height = int(cam.find('.//image/height').text)
    assert width / height == pytest.approx(1280.0 / 720.0, abs=1e-3)
    expected_hfov = 2.0 * math.atan(1280.0 / (2.0 * 822.81496))
    assert float(cam.find('.//horizontal_fov').text) == pytest.approx(expected_hfov, abs=1e-3)

    # Ground truth publisher isolated to /sim/ground_truth with unused tf topic
    gt_el = _find_plugin(sdf, 'gz::sim::systems::OdometryPublisher')
    gt = {c.tag: c.text for c in gt_el}
    assert gt['odom_topic'] == '/sim/ground_truth'
    assert gt['tf_topic'] != '/tf'


def test_track_worlds_dimensions_and_obstacles() -> None:
    for world_path in (TRACK_WORLD_PATH, OBSTACLES_WORLD_PATH):
        root = ET.parse(world_path).getroot()
        collisions = {c.attrib['name']: c for c in root.iter('collision')}
        for wall in ('north', 'south', 'east', 'west', 'island'):
            assert wall in collisions, f'{world_path.name} missing wall {wall}'

        north_pose = _parse_floats(collisions['north'].find('pose').text)
        north_size = _parse_floats(collisions['north'].find('geometry/box/size').text)
        south_pose = _parse_floats(collisions['south'].find('pose').text)
        south_size = _parse_floats(collisions['south'].find('geometry/box/size').text)
        east_pose = _parse_floats(collisions['east'].find('pose').text)
        east_size = _parse_floats(collisions['east'].find('geometry/box/size').text)
        west_pose = _parse_floats(collisions['west'].find('pose').text)
        west_size = _parse_floats(collisions['west'].find('geometry/box/size').text)
        island_size = _parse_floats(collisions['island'].find('geometry/box/size').text)

        # Inner faces at +/- 0.80 m (1.60 x 1.60 m inner arena)
        assert north_pose[1] - north_size[1] / 2.0 == pytest.approx(0.80, abs=1e-4)
        assert south_pose[1] + south_size[1] / 2.0 == pytest.approx(-0.80, abs=1e-4)
        assert east_pose[0] - east_size[0] / 2.0 == pytest.approx(0.80, abs=1e-4)
        assert west_pose[0] + west_size[0] / 2.0 == pytest.approx(-0.80, abs=1e-4)
        # Center island 0.40 x 0.40 m -> 0.60 m lanes
        assert island_size[:2] == pytest.approx([0.40, 0.40], abs=1e-4)
        assert north_size[2] == pytest.approx(0.25, abs=1e-4)

    obs_root = ET.parse(OBSTACLES_WORLD_PATH).getroot()
    model_names = {m.attrib['name'] for m in obs_root.iter('model')}
    assert {'red_pillar', 'green_pillar', 'pink_parking_zone'}.issubset(model_names)
