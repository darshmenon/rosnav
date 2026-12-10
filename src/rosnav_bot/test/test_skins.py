"""Every chassis skin must expand to valid URDF and every mesh it names must exist in the package."""
import re
import shutil
import subprocess
from pathlib import Path

import pytest

PKG = Path(__file__).resolve().parents[1]
SKINS = {"custom": "robot.urdf.xacro", "mir100": "robot_mir100.urdf.xacro", "husky": "robot_husky.urdf.xacro"}

xacro = shutil.which("xacro")
pytestmark = pytest.mark.skipif(xacro is None, reason="xacro not on PATH (source ROS)")


def _expand(name):
    return subprocess.run([xacro, str(PKG / "urdf" / SKINS[name])], capture_output=True, text=True, check=True).stdout


@pytest.mark.parametrize("skin", SKINS)
def test_skin_expands_and_meshes_exist(skin):
    urdf = _expand(skin)
    assert "<robot" in urdf
    for m in re.findall(r'package://rosnav_bot/([^"]+)', urdf):
        assert (PKG / m).is_file(), f"{skin}: missing mesh {m}"


def test_launch_maps_skin_to_urdf():
    import importlib.util
    spec = importlib.util.spec_from_file_location("_common", PKG / "launch" / "_common.py")
    c = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(c)
    assert c.urdf_filename_for("diff", "husky") == SKINS["husky"]
    assert c.urdf_filename_for("diff", "mir100") == SKINS["mir100"]
    assert c.urdf_filename_for("diff", "custom") == SKINS["custom"]
    assert c.urdf_filename_for("mecanum", "husky") == "robot_mecanum.urdf.xacro"  # skin ignored off diff
