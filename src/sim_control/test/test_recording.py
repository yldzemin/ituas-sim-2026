"""Kayit alma, okuma, oynatma ve disa aktarma (ekransiz, Gazebo olmadan)"""
import csv
import math
import os
import signal
import subprocess
import sys
import threading
import time
from array import array

import numpy as np
import pytest

rclpy = pytest.importorskip('rclpy')
pytest.importorskip('rosbag2_py')
cv2 = pytest.importorskip('cv2')

from conftest import HERE, until, write_log                                                    # noqa: E402
from geometry_msgs.msg import TransformStamped                                                 # noqa: E402
from nav_msgs.msg import Odometry                                                              # noqa: E402
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy                          # noqa: E402
from sensor_msgs.msg import CompressedImage, Image, Imu, NavSatFix, PointCloud2                # noqa: E402
from sim_control import images, launcher                                                       # noqa: E402
from sim_control.config import SimulationConfig                                                # noqa: E402
from sim_control.export import export                                                          # noqa: E402
from sim_control.recorder import Recorder                                                      # noqa: E402
from sim_control.recording import Player, Recording, recordings                                # noqa: E402
from std_msgs.msg import Float64, String                                                       # noqa: E402
from tf2_msgs.msg import TFMessage                                                             # noqa: E402

ORANGE = (240, 120, 20)


def picture(encoding='rgb8', pixel=ORANGE, kind=np.uint8):
    pixels = np.full((48, 64, len(pixel)), pixel, kind)
    return Image(height=48, width=64, step=pixels.nbytes // 48, encoding=encoding, data=array('B', pixels.tobytes()))


@pytest.fixture
def boat():
    """100 Hz kayipli Imu, 20 Hz kamera ve onun bozulmamisi, derinlik, nokta bulutu, bir kez yayinlanan model"""
    context = rclpy.context.Context()
    rclpy.init(context=context)
    node = rclpy.node.Node('boat', context=context)
    lossy = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    fast = [(node.create_publisher(Imu, '/imu', lossy), Imu())]
    slow = [(node.create_publisher(type(m), name, 10), m) for name, m in (
        ('/camera', picture()), ('/raw/camera', picture()), ('/depth', picture('32FC1', (2.5,), np.float32)),
        ('/cloud', PointCloud2()))]
    node.create_publisher(String, '/model', latched).publish(String(data='tekne'))
    stop, node.sent = threading.Event(), 0

    def publish():
        for k in range(10**6):
            for publisher, message in fast + (slow if k % 5 == 0 else []):
                publisher.publish(message)
            node.sent += 1
            if stop.wait(0.01):
                return

    thread = threading.Thread(target=publish)
    thread.start()
    yield node

    stop.set()
    thread.join()
    node.destroy_node()
    rclpy.shutdown(context=context)


def loaded(path):
    recording = Recording(path)
    assert all(0.0 <= share <= 1.0 for share in recording.load())
    return recording


# ---------------------------------------------------------------- kaydetme
def test_recorder_writes_what_is_published(boat, tmp_path):
    recorder = Recorder(str(tmp_path))
    recorder.open()
    assert until(lambda: {'/imu', '/camera/compressed', '/model'} <= set(recorder.kinds))
    first, before = recorder.count, boat.sent
    time.sleep(1.0)
    sent = boat.sent - before
    assert recorder.count - first == pytest.approx(1.2 * sent, rel=0.1)        # Imu ve her besincide kamera: kayip yok
    running, = recordings(tmp_path)
    assert running.active and running.damaged and recorder.check() == ''
    recorder.finish()

    done, = recordings(tmp_path)
    assert not done.active and not done.damaged and done.count == recorder.count
    assert set(done.topics) == {'/imu', '/camera/compressed', '/model'}        # buyukler istenmedikce yazilmaz
    assert done.began == pytest.approx(time.time(), abs=10)    # sistem saati
    recording = loaded(done.path)
    photo = images.rgb(recording.message(recording.channels['/camera/compressed'], 0))
    assert photo.shape == (48, 64, 3) and np.abs(photo[20, 30].astype(int) - ORANGE).max() < 6
    assert 'transient_local' in open(os.path.join(done.path, 'metadata.yaml')).read()          # ros2 bag play icin


def test_recorder_can_keep_clouds_and_leave_the_camera(boat, tmp_path):
    recorder = Recorder(str(tmp_path), camera=False, clouds=True)
    recorder.open()
    assert until(lambda: {'/imu', '/cloud', '/depth'} <= set(recorder.kinds))
    time.sleep(0.6)
    recorder.finish()
    assert set(recordings(tmp_path)[0].topics) == {'/imu', '/cloud', '/depth', '/model'}


def start(folder, *options):
    env = {**os.environ, 'PYTHONPATH': os.path.dirname(HERE) + os.pathsep + os.environ.get('PYTHONPATH', '')}
    return subprocess.Popen([sys.executable, '-m', 'sim_control.recorder', '-o', str(folder), *options], env=env,
                            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)


def test_ctrl_c_finishes_the_recording(boat, tmp_path):
    process = start(tmp_path)
    path = process.stdout.readline().strip().partition(': ')[2]
    assert until(lambda: os.path.isdir(path)) and os.path.dirname(path) == str(tmp_path)
    time.sleep(2.0)
    process.send_signal(signal.SIGINT)
    assert 'Kayıt bitti' in process.communicate(timeout=20)[0] and process.returncode == 0
    assert loaded(path).topics['/imu'][1] > 50


def test_nothing_is_left_when_nothing_was_published(tmp_path):
    process = start(tmp_path)
    process.stdout.readline()
    process.send_signal(signal.SIGINT)
    assert 'Hiç mesaj gelmedi' in process.communicate(timeout=20)[0]
    assert os.listdir(tmp_path) == []


def test_recorder_does_not_outlive_the_program_that_started_it(tmp_path):
    """Panel cokerse kayit sahipsiz surup diski doldurmasin"""
    env = {**os.environ, 'PYTHONPATH': os.path.dirname(HERE) + os.pathsep + os.environ.get('PYTHONPATH', '')}
    code = ('import subprocess, sys, os; p = subprocess.Popen([sys.executable, "-m", "sim_control.recorder", "-o", '
            'sys.argv[1], "--with-parent"], stdout=subprocess.PIPE); p.stdout.readline(); print(p.pid); '
            'sys.stdout.flush(); os._exit(1)')
    pid = int(subprocess.run([sys.executable, '-c', code, str(tmp_path)], env=env, capture_output=True, text=True).stdout)
    assert until(lambda: not os.path.exists(f'/proc/{pid}')) and os.listdir(tmp_path) == []


def test_a_recording_cut_short_is_repaired(boat, tmp_path):
    process = start(tmp_path)
    path = process.stdout.readline().strip().partition(': ')[2]
    noise = np.random.default_rng(1).integers(0, 255, (480, 640, 3), np.uint8)                 # dosyaya hemen yazilsin
    publisher = boat.create_publisher(Image, '/noisy', 10)
    end = time.monotonic() + 4.0
    while time.monotonic() < end:
        publisher.publish(Image(height=480, width=640, step=1920, encoding='rgb8', data=array('B', noise.tobytes())))
        time.sleep(0.05)
    process.kill()
    process.wait()
    broken = Recording(path)
    assert broken.damaged and not broken.active
    recording = loaded(path)
    assert not recording.damaged and recording.count > 50 and '/imu' in recording.channels


def test_settings_of_the_running_simulation_are_kept(tmp_path, monkeypatch):
    monkeypatch.setattr(launcher, 'FOLDER', str(tmp_path / 'ituas'))
    config = SimulationConfig({'waves.height': 0.3})
    config.save(launcher.running_settings(2**22 + 1))          # zorla kapatilmis bir simulasyondan kalma
    assert not launcher.copy_settings(str(tmp_path))
    sleeper = subprocess.Popen([sys.executable, '-c', 'import time; time.sleep(30)', 'launch'])
    try:
        config.save(launcher.running_settings(sleeper.pid))
        assert launcher.copy_settings(str(tmp_path))
    finally:
        sleeper.kill()
    write_log(tmp_path / 'kayit', [(0.0, '/x', Float64())])
    os.replace(tmp_path / launcher.SETTINGS, tmp_path / 'kayit' / launcher.SETTINGS)
    assert Recording(tmp_path / 'kayit').settings()['waves.height'] == 0.3


# ---------------------------------------------------------------- oynatma
def odometry(x):
    message = Odometry()
    message.header.frame_id, message.child_frame_id = 'odom', 'base_link'
    message.pose.pose.position.x = float(x)
    return message


@pytest.fixture
def trip(tmp_path):
    """100 s'lik yol: 50 Hz odometri, 2 Hz kamera, basta bir kez gelen model ve sabit cerceveler, ortada susan GPS"""
    photo = CompressedImage(format='jpeg', data=images.jpeg(np.random.default_rng(1).integers(0, 255, (200, 200, 3), np.uint8)))
    log = [(0.0, '/model', String(data='tekne'))]
    log += [(0.01 * i, '/tf_static', TFMessage(transforms=[TransformStamped(child_frame_id=f'parca{i}')])) for i in range(3)]
    log += [(0.02 * i, '/odom', odometry(0.02 * i)) for i in range(5001)]
    log += [(0.5 * i, '/camera/compressed', photo) for i in range(200)]
    log += [(float(i), '/gps', NavSatFix(latitude=41.0 + 1e-5 * i, longitude=29.0)) for i in range(40)]
    return loaded(write_log(tmp_path / 'trip', sorted(log, key=lambda m: m[0])))


def test_player_gives_messages_like_the_live_monitor(trip):
    player = Player(trip)
    assert trip.duration == pytest.approx(100.0) and not player.live
    odom, model, static, camera = (player.reader(n) for n in ('/odom', '/model', '/tf_static', '/camera/compressed'))
    player.seek(10.0)
    assert [m.data for _, m in model.take()] == ['tekne']      # bir kez yayinlanmisti
    assert len(static.take()) == 3
    assert odom.take()[-1][1].pose.pose.position.x == pytest.approx(10.0) and odom.take() == []
    assert len(camera.take()) == 1                             # buyuk mesajlardan yalnizca gorunecek olan okunur

    player.speed = 50.0
    player.play(True)
    time.sleep(0.05)
    player.advance()
    fresh = [m.pose.pose.position.x for _, m in odom.take()]
    assert fresh[0] == pytest.approx(10.02) and np.allclose(np.diff(fresh), 0.02)              # atlama ve yineleme yok
    assert until(lambda: player.advance() or not player.flowing) and player.position == trip.duration
    player.play(True)                                          # sonda basilirsa bastan baslar
    assert player.position < 1.0


def test_seeking_rebuilds_the_whole_path(trip):
    player, epoch = Player(trip), 0
    reader = player.reader('/odom')
    for goal in (90.0, 30.0):
        player.seek(goal)
        assert player.epoch > epoch
        epoch = player.epoch
        way = np.array([(s, m.pose.pose.position.x) for s, m in reader.take()])
        assert way[0, 1] == 0.0 and way[-1, 1] == pytest.approx(goal, abs=0.03) and np.diff(way[:, 0]).max() < 0.1


def test_rates_belong_to_the_moment(trip):
    player = Player(trip)
    player.seek(20.0)
    now = {t.name: t for t in player.topics()}
    assert now['/odom'].rate == pytest.approx(50, rel=0.02) and now['/gps'].rate == pytest.approx(1.0)
    player.seek(80.0)
    assert {t.name: t for t in player.topics()}['/gps'].rate == 0.0            # susmustu


def test_series_cover_the_recording(trip):
    assert all(0 <= share <= 1 for share in trip.read_series('/odom'))
    unit, x = trip.channels['/odom'].series[('pose', 'pose', 'position', 'x')]
    assert unit == 'm' and len(x) == 5001 and np.allclose(x, trip.channels['/odom'].stamps)
    assert not trip.channels['/camera/compressed'].measured


def test_any_file_that_is_not_a_recording_is_refused(tmp_path, trip):
    (tmp_path / 'bos').mkdir()
    with pytest.raises(ValueError, match='ROS 2 kaydı değil'):
        Recording(tmp_path / 'bos')
    (tmp_path / 'bozuk').mkdir()
    (tmp_path / 'bozuk' / 'x.mcap').write_bytes(b'mcap degil')
    with pytest.raises(ValueError, match='onarılamadı'):
        list(Recording(tmp_path / 'bozuk').load())
    alone = tmp_path / 'tek'
    alone.mkdir()
    os.rename(trip.files[0], alone / 'tekne.mcap')             # klasoru ve ozeti olmayan tek dosya
    assert len(loaded(alone / 'tekne.mcap').channels['/odom'].moments) == 5001


# ---------------------------------------------------------------- disa aktarma
def test_export_gives_tables_and_video(tmp_path):
    log = [(0.1 * i, '/imu', Imu()) for i in range(30)]
    log[7][2].angular_velocity.z = math.nan
    log[8][2].angular_velocity.z = -0.25
    colors = [(250, 0, 0)] * 10 + [(0, 0, 250)] * 10
    log += [(0.1 * i, '/camera/image_raw/compressed', CompressedImage(
        format='jpeg', data=images.jpeg(np.full((49, 65, 3), color, np.uint8)))) for i, color in enumerate(colors)]
    recording = loaded(write_log(tmp_path / 'log', sorted(log, key=lambda m: m[0])))
    assert all(0 <= share <= 1 for _, share in export(recording, str(tmp_path / 'out')))
    assert sorted(os.listdir(tmp_path / 'out')) == ['camera_image_raw.mp4', 'imu.csv']

    with open(tmp_path / 'out' / 'imu.csv', encoding='utf-8') as f:
        rows = list(csv.DictReader(f))
    assert len(rows) == 30 and rows[7]['angular_velocity.z [rad/s]'] == ''
    assert float(rows[8]['angular_velocity.z [rad/s]']) == -0.25 and float(rows[8]['saniye']) == 0.8
    assert rows[8]['saat'] == time.strftime('%Y-%m-%d %H:%M:%S', time.localtime(1_800_000_000)) + '.800'

    video = cv2.VideoCapture(str(tmp_path / 'out' / 'camera_image_raw.mp4'))
    frames = []
    while True:
        good, frame = video.read()
        if not good:
            break
        frames.append(frame[20, 30])
    assert len(frames) == 20 and video.get(cv2.CAP_PROP_FPS) == 10
    assert frames[2][2] > 200 > 60 > frames[2][0] and frames[17][0] > 200 > 60 > frames[17][2]               # BGR
