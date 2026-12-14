import os
import re

import numpy as np
from PIL import Image

_PKG = os.path.join(os.path.dirname(__file__), '..')


def test_rocks_and_trees_sit_on_the_ground_gazebo_draws():
    img = Image.open(os.path.join(_PKG, 'models/rough_terrain/materials/textures/height.png')).convert('L')
    h = np.asarray(img, float) / 255.0 * 3.0
    n = h.shape[0]
    world = open(os.path.join(_PKG, 'worlds/rough_terrain.world')).read()
    props = re.findall(r'<model name="(?:rock|tree)_\d+">.*?<pose>([-\d.]+) ([-\d.]+) ([-\d.]+)', world, re.S)
    assert len(props) == 70
    for x, y, z in (tuple(map(float, p)) for p in props):
        ground = h[int(round((50 - y) / 100 * (n - 1))), int(round((x + 50) / 100 * (n - 1)))]  # image row 0 = +y
        assert -0.01 <= z - ground <= 0.17
