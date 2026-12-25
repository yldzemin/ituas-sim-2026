"""Uretilen dunya ve tekne dosyalari"""
import itertools
import os
import xml.etree.ElementTree as ET

import pytest

from conftest import SOURCES
from sim_control.catalog import CATALOG
from sim_control.config import SimulationConfig
from sim_control.world import RobotBuilder, WorldBuilder

FILES = os.path.join(SOURCES, 'sim_files')
BASE, URDF = os.path.join(FILES, 'worlds', 'itu_golet.sdf'), os.path.join(FILES, 'urdf', 'ship.urdf')
pytestmark = pytest.mark.skipif(not os.path.exists(BASE), reason='sim_files kaynagi yok')


@pytest.mark.parametrize('place, course, floating', itertools.product(('golet', 'acik_su'), (False, True), (False, True)))
def test_world(place, course, floating):
    config = SimulationConfig({'world.environment': place, 'world.course': course, 'world.buoys_float': floating,
                               'water.depth': 4.0, 'water.level': 0.1})
    builder = WorldBuilder(config, BASE)
    world = ET.fromstring(builder.text()).find('world')
    assert builder.warnings == []
    names = [m.get('name') for m in world.findall('model')]
    assert len(names) == len(set(names))
    assert sum(n.startswith('samandira_') for n in names) == (74 if course else 0)
    assert len(world.findall(".//plugin[@name='ituas::Buoy']")) == (74 if course and floating else 0)
    params = {p.get('name'): float(p.text) for p in world.findall("plugin[@name='ituas::WaterWorld']/param")}
    assert params == {k: float(config[k]) for k in CATALOG.keys('physics')}
    assert float(world.find("model[@name='lake_bottom']/pose").text.split()[2]) == pytest.approx(-3.9)
    if place == 'golet':
        x0, x1, y0, y1 = builder.environment.info['water_box']
        assert x0 < builder.start.x < x1 and y0 < builder.start.y < y1


def test_start_can_be_given():
    config = SimulationConfig({'world.start_custom': True, 'world.start_x': 5.0, 'world.start_yaw': 90.0})
    start = WorldBuilder(config, BASE).start
    assert (start.x, start.y, start.yaw) == pytest.approx((5.0, 0.0, 1.570796), abs=1e-5)


@pytest.mark.parametrize('boat, mass', [('ship', 5.2), ('boat_2025', 99.2)])
def test_robot(boat, mass):
    root = ET.fromstring(RobotBuilder(SimulationConfig({'world.boat': boat, 'world.friction': 0.45}), URDF).text())
    assert sum(float(m.get('value')) for m in root.iter('mass')) == pytest.approx(mass)
    friction = {g.get('reference'): float(g.find('mu1').text) for g in root.findall('gazebo') if g.find('mu1') is not None}
    solid = {link.get('name') for link in root.findall('link') if link.find('collision') is not None}
    assert set(friction) == solid and set(friction.values()) == {0.45}
    for link in root.findall('link'):          # SDF cevirici surtunmeyi yalnizca bu adlara verir
        assert all(c.get('name').startswith(link.get('name') + '_collision') for c in link.findall('collision'))


def test_only_ticked_sensors_are_mounted():
    def sensors(**ticks):
        config = SimulationConfig({'world.' + k: v for k, v in ticks.items()})
        return {s.get('type') for s in ET.fromstring(RobotBuilder(config, URDF).text()).iter('sensor')}
    assert sensors() == {'gpu_lidar', 'camera', 'imu', 'navsat'}
    assert sensors(depth=True, lidar=False, gps=False) == {'camera', 'depth_camera', 'imu'}
    assert sensors(lidar=False, camera=False, imu=False, gps=False) == set()
