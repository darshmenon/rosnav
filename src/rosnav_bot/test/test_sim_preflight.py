import importlib.util
import os

_p = os.path.join(os.path.dirname(__file__), "..", "scripts", "sim_preflight.py")
_s = importlib.util.spec_from_file_location("sim_preflight", _p)
sp = importlib.util.module_from_spec(_s)
_s.loader.exec_module(sp)


def test_parse_meminfo():
    m = sp.parse_meminfo("MemTotal:  16000000 kB\nMemAvailable:    1700000 kB\nbad line\n")
    assert m["MemAvailable"] == 1700000 and m["MemTotal"] == 16000000


def test_classify_disk():
    assert sp.classify_disk(10) == "FAIL"
    assert sp.classify_disk(15) == "WARN"
    assert sp.classify_disk(24.9) == "WARN"
    assert sp.classify_disk(25) == "PASS"


def test_classify_mem():
    assert sp.classify_mem(1.6) == "FAIL"
    assert sp.classify_mem(3) == "WARN"
    assert sp.classify_mem(5) == "PASS"


def test_classify_load():
    assert sp.classify_load(8.0) == "PASS"
    assert sp.classify_load(8.1) == "WARN"


def test_classify_domain():
    assert sp.classify_domain(None) == "FAIL"
    assert sp.classify_domain("0") == "WARN"
    assert sp.classify_domain("94") == "PASS"


def test_cmdline_and_environ():
    assert sp.is_sim_cmdline(["gz", "sim", "-r", "x.sdf"])
    assert sp.is_sim_cmdline(["/opt/ros/humble/bin/rviz2"])
    assert not sp.is_sim_cmdline(["bash", "-c", "echo ros2"])
    assert sp.parse_environ_domain(b"A=1\0ROS_DOMAIN_ID=94\0B=2") == "94"
    assert sp.parse_environ_domain(b"A=1\0") is None


def test_installed_ros_nodes_match():
    for cmd in ("/opt/ros/humble/lib/nav2_controller/controller_server --ros-args",
                "/opt/ros/humble/lib/ros_gz_bridge/parameter_bridge /clock",
                "/opt/ros/humble/lib/slam_toolbox/async_slam_toolbox_node",
                "/usr/bin/python3 /home/x/ws/install/rosnav_bot/lib/rosnav_bot/frontier_explorer.py --ros-args",
                "/usr/bin/python3 -u /home/x/ws/install/lib/rosnav_bot/frontier_explorer.py",
                "/usr/bin/python3 /opt/ros/humble/bin/ros2 launch a b",
                "ruby /usr/bin/gz sim -s", "ign gazebo -r w.sdf", "gzserver w.world"):
        assert sp.is_sim_cmdline(cmd.split()), cmd


def test_mentions_do_not_match():
    for cmd in ("bash -c /opt/ros/humble/lib/x/y", "code /opt/ros/humble/lib/python3.10/site-packages",
                "python3 -c print('ros2')", "python3 -m pytest test", "/usr/bin/python3 scripts/sim_preflight.py",
                "vim gz sim", "gz topic -l", "python3"):
        assert not sp.is_sim_cmdline(cmd.split()), cmd
    assert not sp.is_sim_cmdline([])


def test_find_leftovers_fake_proc(tmp_path):
    for pid, cmd, dom in (("10", b"/opt/ros/humble/lib/nav2_planner/planner_server\0", b"94"),
                          ("11", b"/opt/ros/humble/lib/nav2_planner/planner_server\0", b"95"),
                          ("12", b"bash\0", b"94")):
        (tmp_path / pid).mkdir()
        (tmp_path / pid / "cmdline").write_bytes(cmd)
        (tmp_path / pid / "environ").write_bytes(b"ROS_DOMAIN_ID=" + dom + b"\0")
    assert [p for p, _ in sp.find_leftovers("94", str(tmp_path))] == ["10"]
