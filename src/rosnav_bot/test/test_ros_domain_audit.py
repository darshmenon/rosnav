import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'scripts'))
import ros_domain_audit as ra  # noqa: E402


def test_parse_environ_skips_malformed():
    env = ra.parse_environ(b'A=1\0junk\0ROS_DOMAIN_ID=94\0EMPTY=\0')
    assert env == {'A': '1', 'ROS_DOMAIN_ID': '94', 'EMPTY': ''}


def test_value_with_equals_kept():
    assert ra.parse_environ(b'X=a=b\0')['X'] == 'a=b'


def test_domain_explicit_wins():
    assert ra.domain_of({'ROS_DOMAIN_ID': '95'}, 'bash') == 95


def test_domain_default_only_for_ros_like():
    assert ra.domain_of({}, '/opt/ros/humble/lib/nav2_controller/controller_server') == 0
    assert ra.domain_of({}, 'vim notes.txt') is None
    assert ra.domain_of({}, 'bash -c ros2 launch x') is None
    assert ra.domain_of({'ROS_DOMAIN_ID': 'abc'}, 'vim notes.txt') is None


def test_group_by_domain():
    procs = [dict(pid=1, domain=94, cmd='/usr/bin/ruby gz sim', rss_mb=100.0),
             dict(pid=2, domain=94, cmd='/x/rviz2 -d a', rss_mb=50.0),
             dict(pid=3, domain=None, cmd='vim', rss_mb=5.0),
             dict(pid=4, domain=1, cmd='/x/rviz2', rss_mb=10.0)]
    g = ra.group_by_domain(procs)
    assert set(g) == {94, 1}
    assert g[94]['n'] == 2 and g[94]['rss_mb'] == 150.0 and g[94]['pids'] == [1, 2]
    assert g[94]['cmds'] == ['ruby', 'rviz2']


def test_scan_reads_fake_proc(tmp_path):
    d = tmp_path / '4242'
    d.mkdir()
    (d / 'environ').write_bytes(b'ROS_DOMAIN_ID=7\0')
    (d / 'cmdline').write_bytes(b'/opt/ros/humble/bin/ros2\0launch\0')
    (d / 'statm').write_text('100 200 3 4 0 5 0')
    (tmp_path / 'self').mkdir()
    out = list(ra.scan(str(tmp_path), skip_pid=-1))
    assert len(out) == 1 and out[0]['domain'] == 7 and out[0]['pid'] == 4242 and out[0]['rss_mb'] > 0
