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


def make_channel(name, seed=0, **settings):
    """Sensor kanali, ROS olmadan: (kanal, yayinlananlar)"""
    channels, sent = pytest.importorskip('sim_control.sensors.node'), []
    publisher = SimpleNamespace(publish=sent.append)
    node = SimpleNamespace(values={**CATALOG.defaults(), **{k.replace('__', '.'): v for k, v in settings.items()}},
                           world=World(), water_level=0.0, lidar=[0.4, 100.0, -np.pi, np.pi, -0.2618, 0.2618],
                           random=lambda sensor: np.random.default_rng([seed, *sensor.encode()] if seed else None),
                           create_publisher=lambda *_: publisher, create_subscription=lambda *_: None)
    return getattr(channels, name)(node), sent


def cloud(ranges):
    """Gazebo'nun bulutu: katman x yon duzeninde, donmeyen isin sonsuz"""
    from sensor_msgs.msg import PointCloud2
    rows, columns = ranges.shape
    rise, angle = np.meshgrid(np.linspace(-0.2618, 0.2618, rows), np.linspace(-np.pi, np.pi, columns), indexing='ij')
    data = np.zeros((rows * columns, 8), np.float32)
    with np.errstate(invalid='ignore'):
        data[:, :3] = (ranges[..., None] * np.stack((np.cos(rise) * np.cos(angle), np.cos(rise) * np.sin(angle),
                                                     np.sin(rise)), axis=-1)).reshape(-1, 3)
    return PointCloud2(height=rows, width=columns, point_step=32, row_step=32 * columns, data=data.tobytes())


def points(message):
    return np.frombuffer(message.data, np.float32).reshape(-1, 8)[:, :3]


def test_cloud_keeps_the_returns_and_gives_the_scan():
    ranges = np.full((16, 1800), np.inf)
    ranges[:, 900:1000] = 7.0
    ranges[8, 100] = 12.0
    ranges[3, 200] = 0.2                                       # cok yakin
    channel, sent = make_channel('LidarChannel')
    channel.receive(cloud(ranges))
    scan, out = sent
    assert (out.height, out.width, out.is_dense) == (1, 1601, True)
    assert np.sort(np.linalg.norm(points(out), axis=1)) == pytest.approx([7.0] * 1600 + [12.0], abs=1e-4)
    assert np.flatnonzero(np.isfinite(scan.ranges)).tolist() == [100, *range(900, 1000)]
    assert scan.ranges[100] == pytest.approx(12.0) and scan.angle_min == pytest.approx(-np.pi)
    seen = channel.node.world.scan                             # kamera sisi: her yondeki en yakin cisim
    assert seen.ranges.shape == (1800,) and seen.ranges[950] == pytest.approx(7.0)


def test_cloud_noise_stays_on_the_ray():
    channel, sent = make_channel('LidarChannel', lidar__noise__enabled=True, lidar__noise__sigma=0.1)
    channel.receive(cloud(np.full((16, 1800), 20.0)))
    noisy, clean = points(sent[1]), points(cloud(np.full((16, 1800), 20.0)))
    far = np.linalg.norm(noisy, axis=1)
    assert far.std() == pytest.approx(0.2, rel=0.05)           # 0,1 m sabit + 20 m'nin %0,5'i
    assert np.abs(np.cross(noisy / far[:, None], clean / 20.0)).max() < 1e-5


def test_only_downward_rays_reach_the_water():
    channel, sent = make_channel('LidarChannel', lidar__water__enabled=True, lidar__water__chance=100.0,
                                 lidar__water__reach=30.0, lidar__water__ripple=0.0)
    channel.receive(cloud(np.full((16, 1800), np.inf)))
    hits = points(sent[1])
    height = channel.node.world.height + 0.312
    assert len(hits) > 5000 and hits[:, 2] == pytest.approx(np.full(len(hits), -height), abs=1e-3)


def test_same_seed_gives_the_same_noise():
    def noise(seed):
        channel, sent = make_channel('ImuChannel', seed, imu__noise__enabled=True)
        for _ in range(3):
            channel.receive(pytest.importorskip('sensor_msgs.msg').Imu())
        return [m.linear_acceleration.x for m in sent]
    assert noise(5) == noise(5) != noise(6)
    assert noise(0) != noise(0)


def test_covariance_tells_the_size_of_the_noise():
    from sensor_msgs.msg import Imu
    from nav_msgs.msg import Odometry
    channel, sent = make_channel('ImuChannel', imu__noise__enabled=True, imu__noise__accel=0.2, imu__noise__attitude=1.0)
    channel.receive(Imu())
    assert np.diag(np.reshape(sent[0].linear_acceleration_covariance, (3, 3))) == pytest.approx([0.04] * 3)
    assert np.sqrt(np.diag(np.reshape(sent[0].orientation_covariance, (3, 3)))) == pytest.approx(np.radians([1, 1, 0]))
    channel, sent = make_channel('OdomChannel', odom__noise__enabled=True, odom__noise__position=0.3)
    for second in (1, 2):
        message = Odometry()
        message.header.stamp.sec = second
        channel.receive(message)
    assert np.sqrt(np.diag(np.reshape(sent[0].pose.covariance, (6, 6)))) == pytest.approx(
        [0.3] * 3 + [0, 0, np.radians(0.5)])
    channel, sent = make_channel('ImuChannel')                 # bozucu yoksa olcum kusursuz
    channel.receive(Imu())
    assert not np.any(sent[0].orientation_covariance)


def test_first_odometry_after_a_start_is_dropped():
    """Gazebo'nun ilk hizi yanlistir: tekne (0, 0, 0)'dan baslangic yerine bir adimda gelmis gibi"""
    channels = pytest.importorskip('sim_control.sensors.node')
    channel, sent = make_channel('OdomChannel')
    for ms in (100, 120, 140, 50, 70):                         # sonra dunya basa alinir
        message = channels.Odometry()
        message.header.stamp.nanosec = ms * 10**6
        channel.receive(message)
    assert [m.header.stamp.nanosec // 10**6 for m in sent] == [120, 140, 70]
