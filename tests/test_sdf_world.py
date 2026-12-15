"""Тести еталонної карти стін з SDF і перевірка маршруту R03 у maze.sdf."""
import math
import os
import sys

import pytest

from fpv_coursework.mapping.grid import GridGeometry
from fpv_coursework.mapping.sdf_world import Box, load_walls, parse_pose, rasterize, world_map

SDF = '''<sdf version="1.9"><world name="w">
<model name="walls"><pose degrees="{deg}">1 0 0 0 0 {yaw}</pose>
  <link name="l"><collision name="c"><pose>2 0 0 0 0 0</pose>
    <geometry><box><size>4 0.2 3</size></box></geometry></collision></link>
</model>
<model name="floor"><link name="f"><collision name="c">
  <geometry><box><size>100 100 0.1</size></box></geometry></collision></link></model>
</world></sdf>'''


def test_pose_degrees_and_radians():
    import xml.etree.ElementTree as ET
    deg = ET.fromstring('<m><pose degrees="true">1 2 0 0 0 90</pose></m>')
    rad = ET.fromstring('<m><pose>1 2 0 0 0 1.5</pose></m>')
    assert parse_pose(deg) == pytest.approx((1.0, 2.0, math.pi / 2))
    assert parse_pose(rad) == pytest.approx((1.0, 2.0, 1.5))
    assert parse_pose(ET.fromstring('<m/>')) == (0.0, 0.0, 0.0)


@pytest.mark.parametrize('deg,yaw', [('true', '90'), ('false', str(math.pi / 2))])
def test_model_rotation_applies_to_child_pose(deg, yaw):
    walls = load_walls(SDF.format(deg=deg, yaw=yaw))
    assert len(walls) == 1  # підлогу пропущено
    w = walls[0]
    # колізія (2, 0) у моделі, поверненій на 90° у (1, 0) -> (1, 2), стіна вздовж Y
    assert (w.x, w.y) == pytest.approx((1.0, 2.0))
    assert w.distance(1.0, 3.9) == pytest.approx(0.0)
    assert w.distance(2.0, 2.0) == pytest.approx(0.9)


def test_box_distance():
    b = Box(0.0, 0.0, 0.0, 2.0, 0.2)
    assert b.distance(0.0, 0.0) == 0.0
    assert b.distance(0.0, 1.1) == pytest.approx(1.0)
    assert b.distance(4.0, 0.0) == pytest.approx(3.0)
    assert b.distance(4.0, 4.1) == pytest.approx(5.0)


def test_rasterize_thin_wall_is_continuous():
    geometry = GridGeometry(0.25, -2.0, -2.0, 16, 16)
    grid = rasterize([Box(0.03, 0.0, math.radians(30), 3.0, 0.05)], geometry)
    occupied = {(c, r) for r in range(16) for c in range(16) if grid[r, c] == 100}
    assert occupied
    for c, r in occupied:  # без «дірок»: кожна клітинка має сусіда (8-зв'язність)
        assert any((c + dc, r + dr) in occupied
                   for dc in (-1, 0, 1) for dr in (-1, 0, 1) if (dc, dr) != (0, 0))


def test_world_map_has_occupancy_grid_fields():
    m = world_map([Box(0.0, 0.0, 0.0, 1.0, 1.0)], (-1.0, -1.0, 1.0, 1.0), 0.1)
    assert (m.info.width, m.info.height) == (20, 20)
    assert len(m.data) == 400
    assert GridGeometry.from_map_info(m.info) == m.geometry


MAZE = os.path.expanduser(
    '~/ardu_ws/install/ardupilot_gz_gazebo/share/ardupilot_gz_gazebo/worlds/maze.sdf')


@pytest.mark.skipif(not os.path.exists(MAZE), reason='maze.sdf not installed')
def test_route_r03_from_default_start_is_feasible():
    """Типовий старт (2,0; 4,5): усі точки >= 0,5 м від стін, шлях без невідомих."""
    sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'scripts'))
    from check_route_world import check
    assert check((2.0, 4.5), MAZE, verbose=False)
    assert not check((6.5, 5.5), MAZE, verbose=False)  # P2 0,40 м від стіни
