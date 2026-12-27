"""Uretilen dunya ve tekne dosyalari"""
import itertools
import math
import os
import xml.etree.ElementTree as ET

import numpy as np
import pytest
import yaml

from conftest import SOURCES
from sim_control.catalog import CATALOG
from sim_control.config import SimulationConfig
from sim_control.course import IcmtcBuoy, Njord, NjordBuoy, Teknofest
from sim_control.geometry import gps
from sim_control.meshes import read_obj
from sim_control.sdf import Pose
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


@pytest.mark.parametrize('boat, mass', [('ship', 32.24), ('boat_2025', 99.2)])
def test_robot(boat, mass):
    root = ET.fromstring(RobotBuilder(SimulationConfig({'world.boat': boat, 'world.friction': 0.45}), URDF).text())
    assert sum(float(m.get('value')) for m in root.iter('mass')) == pytest.approx(mass)
    friction = {g.get('reference'): float(g.find('mu1').text) for g in root.findall('gazebo') if g.find('mu1') is not None}
    solid = {link.get('name') for link in root.findall('link') if link.find('collision') is not None}
    assert set(friction) == solid and set(friction.values()) == {0.45}
    for link in root.findall('link'):          # SDF cevirici surtunmeyi yalnizca bu adlara verir
        assert all(c.get('name').startswith(link.get('name') + '_collision') for c in link.findall('collision'))


def test_sensor_node_learns_the_boat():
    def told(boat, **ticks):
        return RobotBuilder(SimulationConfig({'world.boat': boat, **{'world.' + k: v for k, v in ticks.items()}}), URDF).sensors()
    small, big = told('ship'), told('boat_2025')
    assert big['mount.lidar'] == pytest.approx([2 * v for v in small['mount.lidar']])
    assert small['full_speed'] == pytest.approx(586, abs=5) and big['full_speed'] < small['full_speed']
    assert small['lidar_field'] == pytest.approx([0.4, 100, -np.pi, np.pi, -np.radians(15), np.radians(15)], abs=1e-4)
    assert 'lidar_field' not in told('ship', lidar=False)


def test_only_ticked_sensors_are_mounted():
    def sensors(**ticks):
        config = SimulationConfig({'world.' + k: v for k, v in ticks.items()})
        return {s.get('type') for s in ET.fromstring(RobotBuilder(config, URDF).text()).iter('sensor')}
    assert sensors() == {'gpu_lidar', 'camera', 'imu', 'navsat'}
    assert sensors(depth=True, lidar=False, gps=False) == {'camera', 'depth_camera', 'imu'}
    assert sensors(lidar=False, camera=False, imu=False, gps=False) == set()


# ---------------------------------------------------------------- parkurlar
TASKS = {name: [c for c, _ in CATALOG[f'world.{name}_task'].choices] for name in ('egypt', 'norway')}
ALL = [{'world.course': True}] + [{'world.course_egypt': True, 'world.egypt_task': t} for t in TASKS['egypt']] + [
    {'world.course_norway': True, 'world.norway_task': t, 'world.norway_seed': 7} for t in TASKS['norway']]
SOLID = 'samandira_', 'iskele', 'levha_', 'gemi_', 'otter'


def built(**values):
    builder = WorldBuilder(SimulationConfig({'world.' + k: v for k, v in values.items()}), BASE)
    return builder, {m.get('name'): m for m in ET.fromstring(builder.text()).find('world').findall('model')}


def places(models, prefix):
    """Adi prefix ile baslayan modellerin x, y'si"""
    return np.array([[float(v) for v in m.find('pose').text.split()[:2]] for n, m in sorted(models.items()) if n.startswith(prefix)])


@pytest.fixture(scope='module')
def shore():
    """Goletin kiyi kutularinin merkezleri: su cizgisinin 1 m icinde"""
    model = ET.parse(os.path.join(FILES, 'worlds', 'models', 'itu_golet', 'model.sdf'))
    points = np.array([[float(v) for v in c.find('pose').text.split()[:2]] for c in model.iter('collision')])
    return np.concatenate([np.linspace(a, b, 8) for a, b in zip(points, np.roll(points, -1, axis=0))])


@pytest.mark.parametrize('values', ALL, ids=lambda v: v.get('world.norway_task') or v.get('world.egypt_task') or 'teknofest')
def test_course_fits_the_pond_and_starts_clear(values, shore):
    builder, models = built(**{k[6:]: v for k, v in values.items()})
    solid = np.concatenate([places(models, p) for p in SOLID if len(places(models, p))])
    for x, y in np.concatenate([solid, [[p.x, p.y] for p in builder.course.points.values()] or [[0, 0]]]):
        assert np.hypot(*(shore - (x, y)).T).min() > 9.0, (x, y)
    start = np.array([builder.start.x, builder.start.y])
    assert np.hypot(*(solid - start).T).min() > 1.5            # tekne bir seyin icinde baslamaz
    masses = [float(e.text) for name, m in models.items() if name.startswith('samandira_') for e in m.iter('mass')]
    assert all(m > 0.5 for m in masses)


@pytest.mark.parametrize('seed', [0, 1, 2, 3, 17, 404, 9999])
def test_teknofest_layouts_are_fair(seed, shore):
    """Tohumla uretilen her yerlesim golete sigar, kapilari gecilebilir ve hakemle uyumludur"""
    builder, models = built(course=True, course_seed=seed)
    course = builder.course
    at = {n: (b['x'], b['y'], b['color']) for n, b in enumerate(course.data['buoys'])}
    assert sorted(c for *_, c in at.values() if c in course.TARGETS) == sorted(course.TARGETS)
    border = {n for n, b in at.items() if b[2] == 'turuncu'}
    first, second = (stage['gates'] for stage in course.plan['stages'])
    assert border == {n for s in course.plan['stages'] for side in ('left', 'right') for n in s[side]} and len(second) >= 10
    for left, right in first + second:
        assert at[left][1] > at[right][1] and 8.0 <= np.hypot(at[left][0] - at[right][0], at[left][1] - at[right][1]) <= 12.5
    places_ = np.array([b[:2] for b in at.values()])
    gaps = np.hypot(*(places_[:, None] - places_[None]).transpose(2, 0, 1)) + 99 * np.eye(len(places_))
    assert gaps.min() >= 1.5
    assert list(builder.points()) == ['GN1', 'GN2', 'GN3', 'GN4', 'GN5']
    solid = np.concatenate([places(models, 'samandira_'), places(models, 'iskele')])
    assert min(np.hypot(*(shore - p).T).min() for p in solid) > 9.0
    if seed:
        assert course.data == built(course=True, course_seed=seed)[0].course.data != built(course=True)[0].course.data


@pytest.mark.parametrize('kind, wide, high', [('turuncu', 0.30, 0.50), ('sari', 0.30, 0.50), ('kirmizi', 0.64, 0.95)])
def test_teknofest_buoys_have_the_sizes_in_the_rules(kind, wide, high):
    buoy = Teknofest.kinds[kind]
    assert 2 * buoy.radius == pytest.approx(wide) and buoy.profile[-1][0] - buoy.profile[0][0] == pytest.approx(high)
    v = read_obj(os.path.join(FILES, 'worlds', 'models', 'samandira', 'meshes', buoy.mesh + '.obj'))[:, :3]
    body = v[v[:, 2] <= buoy.profile[-1][0] + 1e-6]
    assert 2 * np.hypot(body[:, 0], body[:, 1]).max() == pytest.approx(wide, rel=0.01)


@pytest.mark.parametrize('task, count, wide, apart', [('9.2', 2, (1.5, 3.0), (6.0, 15.0)), ('9.3', 12, (2.0, 3.0), (1.0, 3.0))])
def test_egypt_gates_have_the_sizes_in_the_rules(task, count, wide, apart):
    builder, models = built(course_egypt=True, egypt_task=task, environment='acik_su')
    red, green = places(models, 'samandira_kirmizi'), places(models, 'samandira_yesil')
    assert len(red) == len(green) == count and builder.origin == pytest.approx((30.0097, 31.2522), abs=1e-3)
    middle = np.vstack([[builder.start.x, builder.start.y], (red + green) / 2])
    along, across = np.diff(middle, axis=0), red - green
    assert ((wide[0] <= np.hypot(*across.T)) & (np.hypot(*across.T) <= wide[1])).all()
    assert (along[:, 0] * across[:, 1] - along[:, 1] * across[:, 0] > 0).all()                 # kirmizi solda
    for side in (red, green):
        gaps = np.hypot(*np.diff(side, axis=0).T)
        assert ((apart[0] <= gaps) & (gaps <= apart[1])).all()
    if task == '9.3':
        assert 20 <= np.hypot(*np.diff(middle[1:], axis=0).T).sum() <= 30
        yellow = places(models, 'samandira_sari')
        for buoy in yellow:                   # tekne (0.78 m) sarilarin bir yanindan gecebilir
            assert max(np.hypot(*(side - buoy).T).min() for side in (red, green)) - 0.2 - 0.15 > 1.2
    # Teknenin burnu ilk kapinin 1 m onunde
    assert np.hypot(*(middle[1] - middle[0])) - 0.708 == pytest.approx(1.0, abs=0.05)


def test_egypt_targets_face_the_boat():
    builder, models = built(course_egypt=True, egypt_task='9.4')
    assert {n[6:] for n in models if n.startswith('levha_')} == {c for c, _ in CATALOG['world.egypt_target'].choices}
    for pose in builder.course.targets('boards').values():
        ahead = pose * Pose(1.0)
        assert math.dist((ahead.x, ahead.y), (builder.start.x, builder.start.y)) < math.dist((pose.x, pose.y), (builder.start.x, builder.start.y))
    pictures = {e.text.partition('://')[2] for m in models.values() for e in m.iter('albedo_map') if 'icmtc' in e.text}
    assert len(pictures) == 4 and all(os.path.exists(os.path.join(FILES, 'worlds', 'models', p)) for p in pictures)
    _, models = built(course_egypt=True, egypt_task='9.5')
    assert sum(n.startswith('gemi_') for n in models) == 4 and 'gemi_kirmizi' in models


def test_norway_gates_are_five_metres_wide_and_five_apart():
    _, models = built(course_norway=True, environment='acik_su')
    red, green = places(models, 'samandira_kirmizi'), places(models, 'samandira_yesil')
    assert len(red) == len(green) == 10 and len(places(models, 'samandira_nokta')) == 17
    assert np.hypot(*(red - green).T) == pytest.approx([5.0] * 10)
    apart = np.hypot(*np.diff((red + green) / 2, axis=0).T)
    assert apart[[0, 2, 3, 4, 6, 7, 8]] == pytest.approx([5.0] * 7, abs=0.15)
    # Guneye gidiste (denizden donus) kirmizi sancakta: batida
    assert (red[:, 0] < green[:, 0]).all() and (np.diff(red[:, 1]) < 0).all()


@pytest.mark.parametrize('place', ('golet', 'acik_su'))
def test_cardinal_marks_point_to_true_directions(place):
    """Tehlike dogu isaretinin batisinda, bati isaretinin ve (kuzeye giderken sancakta kalan) yesilin dogusunda"""
    builder, models = built(course_norway=True, norway_task='2', environment=place)
    route = np.array([[p.x, p.y] for p in builder.course.points.values()])
    assert (np.diff(route[:, 1]) > 0).all()                     # kuzeye gidilir
    marks = [places(models, 'samandira_' + name)[0] for name in ('yesil_01', 'dogu_02', 'bati_02')]
    danger = [builder.course.pose * Pose(*at) for at in builder.course.data['danger']]
    assert [np.sign(round(d.x - m[0], 1)) for d, m in zip(danger, marks)] == [1, -1, 1]
    for d in danger:                          # GPS noktalari arasindaki duz cizgi tehlikeye gider
        assert abs(np.interp(d.y, route[:, 1], route[:, 0]) - d.x) < 1.2


def test_cardinal_mark_colors():
    def bands(kind):
        return ''.join('s' if look[2][0] > 0.5 else 'k' for look in Njord.kinds[kind]._looks())
    assert {k: bands(k) for k in ('kuzey', 'guney', 'dogu', 'bati')} == {
        'kuzey': 'ssk', 'guney': 'kks', 'dogu': 'ksk', 'bati': 'sks'}


@pytest.mark.parametrize('task', ('3.1', '3.2'))
def test_otter_comes_from_starboard(task):
    paths = set()
    for seed in range(1, 40):
        builder, models = built(course_norway=True, norway_task=task, norway_seed=seed, environment='acik_su')
        plugin = models['otter'].find("plugin[@name='ituas::Vessel']")
        path = np.array(plugin.find('path').text.split(), float).reshape(-1, 2)
        meet = np.array(plugin.find('meet').text.split(), float)
        assert (path[0][0] - builder.start.x) > 5.0             # kuzeye giden teknenin sancagi dogu
        assert meet[0] == pytest.approx(builder.start.x) and 25 < meet[1] - builder.start.y < 40
        leg = path[-1] - path[-2]
        angle = math.degrees(math.atan2(leg[1], leg[0])) % 360   # kuzeyle arasindaki aci: 90 = tam bati
        assert 169.9 <= angle <= 190.1
        paths.add(tuple(path.ravel()))
    assert len(paths) == 39
    same = [built(course_norway=True, norway_task=task, norway_seed=5)[1]['otter'].find('plugin/path').text for _ in range(2)]
    assert same[0] == same[1]


def test_otter_blocks_one_berth():
    spots = set()
    for seed in range(1, 12):
        _, models = built(course_norway=True, norway_task='4.1', norway_seed=seed, environment='acik_su')
        assert models['otter'].find('static').text == 'true' and models['otter'].find("plugin[@name='ituas::Vessel']") is None
        spots.add(tuple(places(models, 'otter')[0].round(2)))
    assert len(spots) == 2
    assert sum(n.startswith('etiket_') for n in models) == 5
    assert 'otter' not in built(course_norway=True, norway_task='4.2')[1]


@pytest.mark.parametrize('buoy', (NjordBuoy, IcmtcBuoy))
def test_buoy_mesh_matches_the_physics_profile(buoy):
    v = read_obj(os.path.join(FILES, 'worlds', 'models', 'samandira', 'meshes', buoy.mesh + '.obj'))[:, :3]
    top = buoy.pole[1] if buoy.pole else buoy.profile[-1][0]
    assert (v[:, 2].min(), v[:, 2].max()) == pytest.approx((buoy.profile[0][0], top), abs=2e-3)
    assert np.hypot(v[:, 0], v[:, 1]).max() == pytest.approx(max(r for _, r in buoy.profile), abs=2e-3)


def test_points_have_coordinates():
    builder, _ = built(course_norway=True, norway_task='2')
    points = builder.points()
    assert list(points) == ['3', '3.1', '3.2', '3.3', '4']
    assert points['3']['enlem'] == pytest.approx(41.1, abs=0.01) and points['4']['enlem'] > points['3']['enlem']
    far, _ = built(course_norway=True, norway_task='2', environment='acik_su')
    assert far.points()['3']['enlem'] == pytest.approx(63.44, abs=0.01)
    assert built()[0].points() == {}
    assert list(built(course=True)[0].points()) == ['GN1', 'GN2', 'GN3', 'GN4', 'GN5']


def test_gps_matches_gazebo():
    """gz-math'in WGS84 donusumuyle ayni"""
    gz = pytest.importorskip('gz.math7')
    lat, lon = 63.43993, 10.41706
    s = gz.SphericalCoordinates(gz.SphericalCoordinates.EARTH_WGS84, gz.Angle(math.radians(lat)),
                                gz.Angle(math.radians(lon)), 0.0, gz.Angle(0.0))
    for x, y in ((100.0, 0.0), (0.0, 100.0), (-80.0, 120.0)):
        v = s.position_transform(gz.Vector3d(x, y, 0.0), gz.SphericalCoordinates.LOCAL2, gz.SphericalCoordinates.SPHERICAL)
        assert gps((lat, lon), x, y) == pytest.approx((math.degrees(v.x()), math.degrees(v.y())), abs=1e-7)   # 1 cm


def test_every_course_file_is_used():
    for name, tasks in (('misir', TASKS['egypt']), ('norvec', TASKS['norway'])):
        folder = os.path.join(FILES, 'worlds', 'maps', name)
        assert sorted(os.listdir(folder)) == sorted(f'gorev_{t.replace(".", "_")}.yaml' for t in tasks)
    for name in os.listdir(folder):
        with open(os.path.join(folder, name)) as f:
            assert yaml.safe_load(f)['place']['golet'][2] == 90, name    # yon isaretleri gercek pusulaya gore
