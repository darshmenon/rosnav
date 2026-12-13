"""ramp_park generator: valid SDF, hills have the stated peak grade, and the foot is eased in (no knife edge)."""
import importlib.util
import math
import os
import re
import xml.dom.minidom

_p = os.path.join(os.path.dirname(__file__), '..', 'scripts', 'gen_ramp_world.py')
_spec = importlib.util.spec_from_file_location('grw', _p)
grw = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(grw)


def test_valid_sdf_with_three_hills(capsys):
    grw.main()
    out = capsys.readouterr().out
    xml.dom.minidom.parseString(out)
    assert len(re.findall(r'<model name="hill_', out)) == 3


def test_peak_grade_and_eased_foot():
    for _, _, deg, h, _ in grw.HILLS:
        pts, run = grw.profile(deg, h)
        up = pts[:15]
        slopes = [(z2 - z1) / (x2 - x1) for (x1, z1), (x2, z2) in zip(up, up[1:])]
        assert slopes[0] < math.tan(math.radians(deg)) / 3  # eased-in foot, not a knife edge
        assert abs(math.degrees(math.atan(max(slopes))) - deg) < 1.5
        assert abs(up[-1][1] - h) < 1e-9  # reaches the plateau height
        assert abs(pts[-1][1]) < 1e-9  # comes back to the ground
