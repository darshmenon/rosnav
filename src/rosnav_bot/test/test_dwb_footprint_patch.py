"""dwb_footprint:=true swaps DWB's centre-only obstacle critic for the footprint one."""
import os
import sys

import yaml

HERE = os.path.dirname(__file__)
sys.path.insert(0, os.path.join(HERE, '..', 'launch'))
import _common  # noqa: E402


def test_swaps_the_critic_in_the_shipped_dwb_params():
    with open(os.path.join(HERE, '..', 'config', 'nav2_params.yaml')) as f:
        data = yaml.safe_load(f)
    assert _common.dwb_footprint_patch(data)
    dwb = data['controller_server']['ros__parameters']['FollowPath']
    assert 'ObstacleFootprint' in dwb['critics'] and 'BaseObstacle' not in dwb['critics']
    assert dwb['ObstacleFootprint.scale'] == 0.02 and 'BaseObstacle.scale' not in dwb
    assert _common.dwb_footprint_patch(data) == []


def test_leaves_other_controllers_alone():
    data = {'controller_server': {'ros__parameters': {'FollowPath': {'critics': ['PathFollowCritic']}}}}
    assert _common.dwb_footprint_patch(data) == []
