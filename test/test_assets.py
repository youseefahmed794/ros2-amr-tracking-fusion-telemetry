from pathlib import Path
import xml.etree.ElementTree as ET
import yaml
from ros2_amr_nmpc_telemetry.simulation import PlantConfig

ROOT = Path(__file__).resolve().parents[1]


def test_robot_geometry_agrees_with_simulator():
    config = PlantConfig()
    for name in ('amr.urdf', 'amr_gazebo.urdf'):
        root = ET.parse(ROOT/'urdf'/name).getroot()
        joints = {j.attrib['name']:j for j in root.findall('joint')}
        left = float(joints['left_wheel_joint'].find('origin').attrib['xyz'].split()[1])
        right = float(joints['right_wheel_joint'].find('origin').attrib['xyz'].split()[1])
        assert left-right == config.wheel_separation
        for link in ('left_wheel','right_wheel'):
            radius = root.find(f"link[@name='{link}']/collision/geometry/cylinder").attrib['radius']
            assert float(radius) == config.wheel_radius
        links = {link.attrib['name'] for link in root.findall('link')}
        for joint in joints.values():
            assert joint.find('parent').attrib['link'] in links
            assert joint.find('child').attrib['link'] in links


def test_gazebo_world_and_bridge_direction():
    assert ET.parse(ROOT/'worlds/warehouse.sdf').getroot().find('world').attrib['name']=='amr_lab'
    mappings = yaml.safe_load((ROOT/'config/gazebo_bridge.yaml').read_text())
    names = [m['ros_topic_name'] for m in mappings]
    assert len(names) == len(set(names))
    for m in mappings:
        assert m['direction'] == ('ROS_TO_GZ' if m['ros_topic_name']=='/gazebo/cmd_vel' else 'GZ_TO_ROS')


def test_gazebo_braking_load_stays_between_caster_and_drive_axle():
    """Check longitudinal load transfer on level ground at the drive limits."""
    model = ET.parse(ROOT/'urdf/amr_gazebo.urdf').getroot()
    drive = model.find("gazebo/plugin[@name='gz::sim::systems::DiffDrive']")
    accel = float(drive.findtext('max_linear_acceleration'))
    assert accel > 0 and float(drive.findtext('min_linear_acceleration', '0')) == -accel

    def xyz(element):
        origin = element.find('origin')
        return tuple(map(float, origin.get('xyz').split())) if origin is not None else (0, 0, 0)

    def offset(link):
        return xyz(model.find(f"joint[@name='{link}_joint']")) if link != 'base_link' else (0, 0, 0)

    # The axle is on x=0. Heights below are relative to the ground plane.
    z_base = xyz(model.find("joint[@name='base_joint']"))[2]
    axle = offset('left_wheel')[0]
    caster = offset('caster')[0]
    mass = mx = mz = 0.0
    for link in ('base_link', 'left_wheel', 'right_wheel', 'caster'):
        inertial = model.find(f"link[@name='{link}']/inertial")
        m = float(inertial.find('mass').get('value'))
        x, _, z = offset(link)
        dx, _, dz = xyz(inertial)
        mass += m
        mx += m * (x + dx)
        mz += m * (z_base + z + dz)
    for a in (-accel, accel):
        assert caster < (mx - mz * a / 9.81) / mass < axle


def test_gazebo_gyro_config_matches_sensor_model():
    import runpy
    import pytest
    pytest.importorskip('launch_ros')
    params = runpy.run_path(str(ROOT/'launch/amr_gazebo.launch.py')).get('GAZEBO_EKF', {})
    model = ET.parse(ROOT/'urdf/amr_gazebo.urdf').getroot()
    noise = model.find(".//sensor[@name='imu']/imu/angular_velocity/z/noise")
    assert float(noise.findtext('mean')) == 0
    for key in ('bias_mean', 'bias_stddev', 'dynamic_bias_stddev'):
        assert float(noise.findtext(key, '0')) == 0
    assert params.get('estimate_gyro_bias', True) is False
    assert params['meas_noise_imu'] == pytest.approx(float(noise.findtext('stddev')) ** 2)
