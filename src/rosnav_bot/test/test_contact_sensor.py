"""Opt-in chassis contact sensor: static checks only (xacro expansion, gz sdf conversion, bridge yaml).

No Gazebo is started. `gz sdf -p` is an offline converter; those checks are skipped if gz is missing.
"""
import os
import re
import shutil
import subprocess
import xml.etree.ElementTree as ET

import pytest
import yaml

PKG = os.path.join(os.path.dirname(__file__), '..')
URDF = os.path.join(PKG, 'urdf', 'robot.urdf.xacro')


def _xacro(contacts):
    env = dict(os.environ)
    env.pop('ROSNAV_CONTACTS', None)
    if contacts:
        env['ROSNAV_CONTACTS'] = '1'
    return subprocess.check_output(['xacro', URDF], env=env, text=True)


def test_default_model_has_no_contact_sensor():
    assert 'type="contact"' not in _xacro(False)


def test_opt_in_model_expands_with_one_contact_sensor():
    urdf = _xacro(True)
    ET.fromstring(urdf)                                   # still well-formed XML
    assert urdf.count('type="contact"') == 1 and '<topic>contacts</topic>' in urdf


def test_only_the_contact_sensor_differs():
    a = [l for l in _xacro(False).splitlines() if l.strip()]
    b = [l for l in _xacro(True).splitlines() if l.strip()]
    assert [l for l in b if l not in a] and all(l in b for l in a)   # additions only


@pytest.mark.skipif(shutil.which('gz') is None, reason='gz sdf converter not installed')
def test_sensor_names_a_collision_that_exists_after_conversion(tmp_path):
    f = tmp_path / 'robot.urdf'
    f.write_text(_xacro(True))
    sdf = ET.fromstring(subprocess.check_output(['gz', 'sdf', '-p', str(f)], text=True))
    sensors = [s for s in sdf.iter('sensor') if s.get('type') == 'contact']
    assert len(sensors) == 1
    wanted = sensors[0].find('contact/collision').text
    names = {c.get('name') for c in sdf.iter('collision')}
    assert wanted in names, f'{wanted} not in {sorted(names)}'
    link = [l for l in sdf.iter('link') if sensors[0] in list(l)][0]
    assert wanted in {c.get('name') for c in link.findall('collision')}   # same link as the sensor


def test_bridge_yaml_parses_and_matches_the_benchmark_topic():
    entries = yaml.safe_load(open(os.path.join(PKG, 'config', 'gz_bridge_contacts.yaml')))
    assert len(entries) == 1
    e = entries[0]
    assert e['ros_topic_name'] == '/contacts' and e['direction'] == 'GZ_TO_ROS'
    assert e['ros_type_name'] == 'ros_gz_interfaces/msg/Contacts'
    assert e['gz_type_name'] == 'gz.msgs.Contacts'
    assert re.search(r'<topic>contacts</topic>', open(os.path.join(PKG, 'urdf', 'contact.xacro')).read())


def test_launch_arg_defaults_off_and_other_bridges_untouched():
    src = open(os.path.join(PKG, 'launch', 'slam_nav.launch.py')).read()
    assert re.search(r"name='enable_contacts', default_value='false'", src)
    for y in ('gz_bridge.yaml', 'gz_bridge_3d.yaml', 'gz_bridge_rgbd.yaml', 'gz_bridge_3d_rgbd.yaml'):
        assert '/contacts' not in open(os.path.join(PKG, 'config', y)).read()
