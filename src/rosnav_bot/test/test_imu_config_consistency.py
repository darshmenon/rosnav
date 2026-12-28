"""OpenVINS sidecar noise config must match the simulated IMU (urdf/imu.xacro)."""
import math
import os
import re

import yaml

ROOT = os.path.join(os.path.dirname(__file__), '..')
OV = os.path.join(ROOT, '..', '..', 'docker', 'openvins', 'params')


def _xacro():
    text = open(os.path.join(ROOT, 'urdf', 'imu.xacro')).read()
    rate = float(re.search(r'<update_rate>([\d.eE+-]+)</update_rate>', text).group(1))

    def block(tag):
        b = re.search(r'<%s>(.*?)</%s>' % (tag, tag), text, re.S).group(1)
        sd = {float(v) for v in re.findall(r'<stddev>([\d.eE+-]+)</stddev>', b)}
        bs = {float(v) for v in re.findall(r'<bias_stddev>([\d.eE+-]+)</bias_stddev>', b)}
        assert len(sd) == 1 and len(bs) == 1, f'{tag} axes differ'
        return sd.pop(), bs.pop()
    return rate, block('angular_velocity'), block('linear_acceleration')


def _imu0():
    s = open(os.path.join(OV, 'kalibr_imu_chain.yaml')).read()
    s = '\n'.join(l for l in s.splitlines() if not l.startswith('%') and l != '---')
    return yaml.safe_load(s)['imu0']


def test_openvins_noise_matches_imu_xacro():
    rate, (gn, gb), (an, ab) = _xacro()
    assert rate == 200.0
    imu = _imu0()
    k = math.sqrt(rate)
    assert imu['update_rate'] == rate and imu['rostopic'] == '/imu'
    for key, val in (('gyroscope_noise_density', gn), ('gyroscope_random_walk', gb),
                     ('accelerometer_noise_density', an), ('accelerometer_random_walk', ab)):
        assert math.isclose(imu[key], val * k, rel_tol=0.01), key


def test_all_bridge_configs_carry_imu():
    for name in ('gz_bridge.yaml', 'gz_bridge_rgbd.yaml', 'gz_bridge_3d.yaml', 'gz_bridge_3d_rgbd.yaml'):
        assert '"/imu"' in open(os.path.join(ROOT, 'config', name)).read(), name


def test_xacro_has_bias_terms():
    text = open(os.path.join(ROOT, 'urdf', 'imu.xacro')).read()
    assert text.count('<bias_stddev>') == 6 and text.count('<bias_mean>') == 6
