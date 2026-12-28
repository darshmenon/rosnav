"""benchmark_crossing.sh: every arm maps to launch arguments that slam_nav.launch.py really has (no sim)."""
import os
import re

PKG = os.path.join(os.path.dirname(__file__), '..')
SCRIPT = open(os.path.join(PKG, 'scripts', 'benchmark_crossing.sh')).read()
LAUNCH = open(os.path.join(PKG, 'launch', 'slam_nav.launch.py')).read()


def test_arm_table_has_the_seven_arms():
    line = next(l for l in SCRIPT.splitlines() if 'case $ARM in' in l)
    arms = re.findall(r'(\w+)\) EXTRA=', line)
    assert arms == ['dwb', 'dwbfp', 'cv', 'cvc', 'ttc', 'mppi', 'rpp']
    assert 'ARMS=${*:-dwb dwbfp cv cvc ttc mppi rpp}' in SCRIPT


def test_arm_arguments_exist_in_the_launch_file():
    line = next(l for l in SCRIPT.splitlines() if 'case $ARM in' in l)
    for name in re.findall(r'(\w+):=', ' '.join(re.findall(r'EXTRA="([^"]*)"', line))):
        assert re.search(rf"DeclareLaunchArgument\(\s*(name=)?'{name}'", LAUNCH), f'{name} is not a launch argument'


def test_rpp_is_a_valid_controller_choice():
    assert 'rpp' in LAUNCH and "controller" in LAUNCH


def test_ttc_arm_is_wired_in_the_launch_file_and_the_controller_node():
    assert "controller == 'ttc'" in LAUNCH and "'solver': 'ttc'" in LAUNCH
    node = open(os.path.join(PKG, 'scripts', 'mpc_controller.py')).read()
    assert "self._solver_name == 'ttc'" in node and 'from ttc_sampler import TTCSampler' in node
