"""Regression tests for the generated vehicle model and simulation world."""

import math
from pathlib import Path
import subprocess
import xml.etree.ElementTree as ET

import pytest


PACKAGE_ROOT = Path(__file__).resolve().parents[1]
MODEL_PATH = PACKAGE_ROOT / 'urdf' / 'veh' / 'complete_vehicle.urdf.xacro'
WORLD_PATH = PACKAGE_ROOT / 'world' / 'empty.world'


def expand_vehicle(*xacro_args):
    """Expand the real vehicle XACRO and return its XML root."""
    result = subprocess.run(
        ['xacro', str(MODEL_PATH), *xacro_args],
        check=True,
        capture_output=True,
        text=True,
    )
    return ET.fromstring(result.stdout)


def link_height(root, link_name):
    """Return a link's Z position by following joint origins."""
    joints = {}
    for joint in root.findall('joint'):
        child = joint.find('child').attrib['link']
        parent = joint.find('parent').attrib['link']
        origin = joint.find('origin')
        z = float(origin.attrib.get('xyz', '0 0 0').split()[2])
        joints[child] = (parent, z)

    height = 0.0
    current = link_name
    while current in joints:
        current, offset = joints[current]
        height += offset
    return height


@pytest.fixture(scope='module')
def default_vehicle():
    """Expand the default vehicle once for tests that share it."""
    return expand_vehicle()


def test_all_wheel_centres_are_coplanar(default_vehicle):
    """Catch a front axle mounted higher than the rear axle."""
    wheel_links = (
        'front_left_wheel',
        'front_right_wheel',
        'rear_left_wheel',
        'rear_right_wheel',
    )
    heights = [link_height(default_vehicle, name) for name in wheel_links]
    assert heights == pytest.approx([0.08, 0.08, 0.08, 0.08])


def test_ackermann_plugin_uses_humble_supported_limits(default_vehicle):
    """Catch parameters copied from a different drive plugin."""
    plugin = next(
        item for item in default_vehicle.findall('.//plugin')
        if item.attrib.get('filename') == 'libgazebo_ros_ackermann_drive.so'
    )
    centre = math.atan(0.4 / (0.4 / math.tan(0.5236) + 0.15))
    assert float(plugin.findtext('max_steer')) == pytest.approx(centre)
    assert float(plugin.findtext('max_speed')) == pytest.approx(0.8)
    unsupported_tags = {
        'wheel_separation',
        'wheel_diameter',
        'wheelbase',
        'steering_ratio',
        'min_steer_angle',
        'max_steer_angle',
        'max_acceleration',
        'max_deceleration',
    }
    generated_tags = {child.tag for child in plugin}
    assert unsupported_tags.isdisjoint(generated_tags)


def test_ackermann_plugin_binds_every_wheel_joint(default_vehicle):
    """Catch misspelled Humble wheel-joint parameter names."""
    plugin = next(
        item for item in default_vehicle.findall('.//plugin')
        if item.attrib.get('filename') == 'libgazebo_ros_ackermann_drive.so'
    )
    expected = {
        'front_left_joint': 'front_left_joint',
        'front_right_joint': 'front_right_joint',
        'left_steering_joint': 'left_steering_joint',
        'right_steering_joint': 'right_steering_joint',
        'rear_left_joint': 'rear_left_joint',
        'rear_right_joint': 'rear_right_joint',
    }
    joint_names = {joint.attrib['name'] for joint in default_vehicle.findall('joint')}
    for tag, joint_name in expected.items():
        assert plugin.findtext(tag) == joint_name
        assert joint_name in joint_names


def test_wheel_joints_are_continuous_and_limited(default_vehicle):
    """Catch rolling joints that hit artificial position limits."""
    wheel_names = (
        'front_left_joint',
        'front_right_joint',
        'rear_left_joint',
        'rear_right_joint',
    )
    joints = {
        joint.attrib['name']: joint for joint in default_vehicle.findall('joint')
    }
    for name in wheel_names:
        joint = joints[name]
        assert joint.attrib['type'] == 'continuous'
        assert joint.find('axis').attrib['xyz'] == '0 1 0'
        assert float(joint.find('limit').attrib['velocity']) == pytest.approx(10.0)


def test_steering_joints_use_low_damping_for_light_vehicle(default_vehicle):
    """Keep steering actuators responsive without changing their friction."""
    joints = {
        joint.attrib['name']: joint
        for joint in default_vehicle.findall('joint')
    }
    for name in ('left_steering_joint', 'right_steering_joint'):
        dynamics = joints[name].find('dynamics')
        assert float(dynamics.attrib['damping']) == pytest.approx(0.1)
        assert float(dynamics.attrib['friction']) == pytest.approx(0.05)


def test_wheel_inertia_matches_rotated_cylinder(default_vehicle):
    """Catch cylinder inertia expressed in the unrotated link frame."""
    for wheel_name in (
        'front_left_wheel',
        'front_right_wheel',
        'rear_left_wheel',
        'rear_right_wheel',
    ):
        link = next(
            item for item in default_vehicle.findall('link')
            if item.attrib['name'] == wheel_name
        )
        assert link.find('inertial/origin').attrib['rpy'] == '1.5707963267948966 0 0'


def test_wheel_physics_use_small_vehicle_contact_values(default_vehicle):
    """Catch contact and joint dynamics that destabilize this 2 kg model."""
    for wheel_name in (
        'front_left_wheel',
        'front_right_wheel',
        'rear_left_wheel',
        'rear_right_wheel',
    ):
        gazebo = next(
            item for item in default_vehicle.findall('gazebo')
            if item.attrib.get('reference') == wheel_name
        )
        assert float(gazebo.findtext('kp')) == pytest.approx(100000)
        assert float(gazebo.findtext('kd')) == pytest.approx(100.0)
        assert float(gazebo.findtext('minDepth')) == pytest.approx(0.001)

        joint_name = wheel_name.replace('_wheel', '_joint')
        joint = next(
            item for item in default_vehicle.findall('joint')
            if item.attrib['name'] == joint_name
        )
        dynamics = joint.find('dynamics')
        assert float(dynamics.attrib['damping']) == pytest.approx(0.01)
        assert float(dynamics.attrib['friction']) == pytest.approx(0.005)


def test_ackermann_plugin_declares_bounded_pid_gains(default_vehicle):
    """Catch missing or unsafe PID values in the generated plugin."""
    plugin = next(
        item for item in default_vehicle.findall('.//plugin')
        if item.attrib.get('filename') == 'libgazebo_ros_ackermann_drive.so'
    )
    assert plugin.findtext('linear_velocity_pid_gain').split() == ['0', '0', '0']
    drive = default_vehicle.find(".//plugin[@filename='libveh_rear_axle_drive.so']")
    assert float(drive.findtext('kp')) == pytest.approx(0.02)
    assert float(drive.findtext('kd')) == pytest.approx(0.0)
    assert float(drive.findtext('torque_limit')) == pytest.approx(0.35)
    assert float(drive.findtext('acceleration')) == pytest.approx(1.0)
    for tag in ('left_steering_pid_gain', 'right_steering_pid_gain'):
        assert plugin.findtext(tag).split() == ['0', '0', '0']
    assert float(drive.findtext('steer_p')) == pytest.approx(5.0)
    assert float(drive.findtext('steer_d')) == pytest.approx(0.1)
    assert float(drive.findtext('steer_i')) == pytest.approx(6.0)
    assert float(drive.findtext('steer_rate')) == pytest.approx(2.5)
    for joint in ('left_steering_joint', 'right_steering_joint'):
        limit = default_vehicle.find(f"./joint[@name='{joint}']/limit")
        assert float(drive.findtext('steer_torque')) == pytest.approx(float(limit.get('effort')))
        assert float(drive.findtext('steer_rate')) <= float(limit.get('velocity'))


@pytest.mark.parametrize('stddev', ['0.5', '2.0', '5.0'])
def test_gps_noise_profiles_reach_gazebo_sensor(stddev):
    """Catch GPS noise placed under the ROS plugin instead of the sensor."""
    root = expand_vehicle(f'gps_noise_stddev:={stddev}')
    sensor = next(
        item for item in root.findall('.//sensor')
        if item.attrib.get('name') == 'gps_sensor'
    )
    horizontal = sensor.findtext(
        'gps/position_sensing/horizontal/noise/stddev')
    vertical = sensor.findtext(
        'gps/position_sensing/vertical/noise/stddev')
    assert float(horizontal) == pytest.approx(float(stddev))
    assert float(vertical) == pytest.approx(float(stddev))


def test_sensor_contracts_are_explicit(default_vehicle):
    """Keep sensor rates, frames, and ROS output names stable."""
    expected = {
        'lidar_sensor': ("ray", 10.0, 'lidar_link', 'scan'),
        'imu_sensor': ("imu", 100.0, 'imu_link', 'imu'),
        'camera_sensor': ("depth", 10.0, 'camera_optical_link', None),
        'gps_sensor': ("gps", 1.0, 'gps_link', 'gps/fix'),
    }
    sensors = {
        sensor.attrib['name']: sensor
        for sensor in default_vehicle.findall('.//sensor')
    }
    assert set(expected).issubset(sensors)
    for name, (sensor_type, rate, frame, topic) in expected.items():
        sensor = sensors[name]
        assert sensor.attrib['type'] == sensor_type
        assert float(sensor.findtext('update_rate')) == pytest.approx(rate)
        plugin = sensor.find('plugin')
        if frame is not None:
            frame_text = plugin.findtext('frame_name')
            assert frame_text == frame
        if topic is not None:
            assert plugin.findtext('ros/remapping').endswith(f':={topic}')


def test_world_defines_beijing_wgs84_origin():
    """Catch reference coordinates placed inside an unsupported plugin tag."""
    world = ET.parse(WORLD_PATH).getroot().find('world')
    spherical = world.find('spherical_coordinates')
    assert spherical is not None
    assert spherical.findtext('surface_model') == 'EARTH_WGS84'
