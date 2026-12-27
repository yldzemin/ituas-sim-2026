"""Sensor bozuculari"""
import copy
from types import SimpleNamespace

import numpy as np
import pytest

from sim_control.catalog import CATALOG
from sim_control.sensors.camera import DepthSample, ImageSample
from sim_control.sensors.effect import World
from sim_control.sensors.lidar import LidarSample
from sim_control.sensors.navigation import GpsSample, ImuSample, OdomSample
from sim_control.sensors.registry import EFFECTS

ANGLES = np.linspace(-np.pi, np.pi, 360, endpoint=False)


def sample(sensor):
    if sensor == 'lidar':
        return LidarSample(ranges=np.where(np.abs(ANGLES) < 1.0, 6.0, np.inf), angles=ANGLES)
    if sensor == 'camera':
        shade = np.linspace(20, 235, 160).astype(np.uint8)
        return ImageSample(image=np.dstack([np.tile(shade, (120, 1)), np.tile(shade[::-1], (120, 1)),
                                            np.full((120, 160), 90, np.uint8)]).copy(), focal=95.0)
    if sensor == 'depth':
        return DepthSample(depth=np.tile(np.linspace(1.0, 80.0, 160, dtype=np.float32), (120, 1)), focal=95.0)
    return {'imu': ImuSample, 'gps': GpsSample, 'odom': OdomSample}[sensor]()


def world():
    w = World(roll=0.05, pitch=0.03, rates=np.array([0.3, 0.5, 1.5]), propeller=500.0, sun=np.array([0.95, 0.05, 0.3]))
    w.scan = sample('lidar')
    return w


def same(a, b):
    return all(np.array_equal(np.asarray(getattr(a, k), float), np.asarray(getattr(b, k), float), equal_nan=True)
               for k in vars(a))


ALL = [(sensor, effect) for sensor, effects in EFFECTS.items() for effect in effects]


@pytest.mark.parametrize('sensor, effect', ALL, ids=[f'{s}-{e.__name__}' for s, e in ALL])
def test_effect_changes_data_and_stays_valid(sensor, effect):
    values = CATALOG.defaults()
    values.update({k: True for k in values if k.startswith('weather.') and k.endswith('.enabled')})
    # Seyrek olaylar (sicrama, kesinti, donma) kisa testte de gorulsun
    values.update({k: CATALOG[k].high for k in values if k.endswith(('.rate', '.chance')) and k != 'weather.rain.rate'})
    e, changed = effect(values, np.random.default_rng(3)), False
    for _ in range(60):
        s, clean = sample(sensor), sample(sensor)
        s.dt = clean.dt = 0.1
        e.apply(s, world())
        changed = changed or not same(s, clean)
        if sensor == 'camera':
            assert s.image.dtype == np.uint8 and s.image.shape == clean.image.shape
        elif sensor == 'depth':
            assert s.depth.shape == clean.depth.shape and not np.isinf(s.depth).any()
        elif sensor == 'lidar':
            s.clean()
            assert not np.isnan(s.ranges).any() and s.ranges.shape == clean.ranges.shape
        else:
            assert all(np.isfinite(np.asarray(v, float)).all() for v in vars(s).values())
        assert s.delay >= 0.0
    assert changed


def run(sensor, name, steps, dt=0.1, **settings):
    """Tek bozucuyu calistirip her adimin sonucunu verir"""
    effect = next(e for e in EFFECTS[sensor] if e.key == f'{sensor}.{name}')
    values = CATALOG.defaults()
    values.update({f'{sensor}.{name}.{k}': v for k, v in settings.items()})
    e, w = effect(values, np.random.default_rng(5)), world()
    for _ in range(steps):
        s = sample(sensor)
        s.dt = dt
        e.apply(s, w)
        yield copy.copy(s)


def test_sizes_match_the_settings():
    """Panelde yazan buyukluk gercekten uretilen buyukluk mu"""
    ranges = np.array([s.ranges[np.abs(ANGLES) < 1.0] for s in run('lidar', 'noise', 400, sigma=0.05, relative=0.0)])
    assert ranges.std() == pytest.approx(0.05, rel=0.05) and ranges.mean() == pytest.approx(6.0, abs=0.01)
    lost = np.array([np.isinf(s.ranges[np.abs(ANGLES) < 1.0]).mean() for s in run('lidar', 'dropout', 400, chance=20.0)])
    assert lost.mean() == pytest.approx(0.20, abs=0.02)
    wander = np.array([s.offset for s in run('gps', 'wander', 40000, dt=1.0, sigma=2.0, time=10.0)])
    assert wander[:, 0].std() == pytest.approx(2.0, rel=0.1) and abs(wander[:, 0].mean()) < 0.2
    imu = list(run('imu', 'noise', 4000, gyro=0.5, accel=0.2, attitude=1.0))
    assert np.degrees([s.gyro for s in imu]).std(axis=0) == pytest.approx([0.5] * 3, rel=0.05)
    assert np.std([s.accel for s in imu], axis=0) == pytest.approx([0.2] * 3, rel=0.05)
    assert np.degrees([s.turn for s in imu]).std(axis=0) == pytest.approx([1.0, 1.0, 0.0], rel=0.05)
    compass = [np.degrees(s.turn[2]) for s in run('imu', 'compass', 50, offset=10.0, wander=0.0, motor=0.0)]
    assert compass == pytest.approx([10.0] * 50)
    gps = np.std([s.offset for s in run('gps', 'noise', 4000, sigma=0.5)], axis=0)
    assert gps == pytest.approx([0.5, 0.5, 0.85], rel=0.05)
    lost_fix = np.mean([not s.fix for s in run('gps', 'outage', 200000, rate=6.0, duration=5.0)])
    assert lost_fix == pytest.approx(1 / 3, abs=0.05)              # 10 s calisir, 5 s kesilir
    odom = list(run('odom', 'noise', 4000, position=0.1, heading=2.0, velocity=0.05))
    assert np.std([s.offset for s in odom], axis=0) == pytest.approx([0.1] * 3, rel=0.05)
    assert np.degrees(np.std([s.heading for s in odom])) == pytest.approx(2.0, rel=0.05)
    pixels = np.array([s.image.astype(float) - sample('camera').image for s in run('camera', 'noise', 20, sigma=10.0)])
    spread = pixels[:, :, 40:120].std(axis=(0, 1, 2))          # her renk kanali; uclarda deger 0 ya da 255'e dayanir
    assert spread == pytest.approx([10.0, 10.0, 9.0], rel=0.15)
    late = np.array([s.delay for s in run('odom', 'link', 2000, latency=80.0, jitter=10.0, loss=25.0)])
    assert late.mean() == pytest.approx(0.080, abs=0.003)
    assert np.mean([s.lost for s in run('odom', 'link', 4000, loss=25.0)]) == pytest.approx(0.25, abs=0.03)


def test_messages_round_trip():
    gazebo = pytest.importorskip('sim_control.gazebo')
    values = {'a': True, 'b': False, 'c': 1.5, 'd': 'metin', 'e': 0.0}
    assert gazebo.unpack(gazebo.pack(values)) == values


def test_first_odometry_after_a_start_is_dropped():
    """Gazebo'nun ilk hizi yanlistir: tekne (0, 0, 0)'dan baslangic yerine bir adimda gelmis gibi"""
    channels = pytest.importorskip('sim_control.sensors.node')
    sent = []
    node = SimpleNamespace(values=CATALOG.defaults(), rng=np.random.default_rng(1), world=World(), water_level=0.0,
                           create_publisher=lambda *_: SimpleNamespace(publish=sent.append), create_subscription=lambda *_: None)
    channel = channels.OdomChannel(node)
    for ms in (100, 120, 140, 50, 70):                         # sonra dunya basa alinir
        message = channels.Odometry()
        message.header.stamp.nanosec = ms * 10**6
        channel.receive(message)
    assert [m.header.stamp.nanosec // 10**6 for m in sent] == [120, 140, 70]
