"""Topicler sayfasi: dinleme, alanlar, gorseller ve pencereler (ekransiz, Gazebo olmadan)"""
import math
import threading
import time
from array import array

import numpy as np
import pytest

rclpy = pytest.importorskip('rclpy')
pytest.importorskip('PyQt5.QtWidgets')

from conftest import FakeMonitor, until                                                        # noqa: E402
from geometry_msgs.msg import Quaternion, TransformStamped                                     # noqa: E402
from nav_msgs.msg import Odometry                                                              # noqa: E402
from PyQt5.QtCore import QPointF, Qt                                                           # noqa: E402
from rclpy.executors import SingleThreadedExecutor                                             # noqa: E402
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy                          # noqa: E402
from rclpy.serialization import serialize_message                                              # noqa: E402
from sensor_msgs.msg import Image, Imu, JointState, LaserScan, NavSatFix                       # noqa: E402
from sim_control import ros_topics                                                             # noqa: E402
from sim_control.fields import read                                                            # noqa: E402
from sim_control.panel import layers, topics, views                                            # noqa: E402
from sim_control.panel.gl import Eye                                                           # noqa: E402
from sim_control.ros_topics import TopicMonitor                                                # noqa: E402
from std_msgs.msg import Float64, Header, String                                               # noqa: E402
from tf2_msgs.msg import TFMessage                                                             # noqa: E402
from visualization_msgs.msg import Marker, MarkerArray                                         # noqa: E402

# ---------------------------------------------------------------- dinleme
@pytest.fixture
def robot():
    """100 Hz kayipli Imu, 15 Hz buyuk goruntu, bir kez yayinlanan metin, yayincisi olmayan komut"""
    context = rclpy.context.Context()
    rclpy.init(context=context)
    node = rclpy.node.Node('robot', context=context)
    lossy = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    imu, camera = node.create_publisher(Imu, '/imu', lossy), node.create_publisher(Image, '/camera', 10)
    node.create_publisher(String, '/model', latched).publish(String(data='tekne'))
    node.create_subscription(Float64, '/thrust', lambda _: None, 10)
    picture = Image(height=480, width=640, step=1920, encoding='rgb8', data=array('B', bytes(921600)))
    stop = threading.Event()

    def publish(publisher, message, rate):
        due = time.monotonic()
        while not stop.is_set():
            publisher.publish(message)
            due += 1.0 / rate
            time.sleep(max(0.0, due - time.monotonic()))

    threads = [threading.Thread(target=publish, args=a) for a in ((imu, Imu(), 100), (camera, picture, 15))]
    for t in threads:
        t.start()
    node.camera = camera
    yield node

    stop.set()
    for t in threads:
        t.join()
    node.destroy_node()
    rclpy.shutdown(context=context)


def test_monitor_finds_measures_and_reads_topics(robot):
    monitor = TopicMonitor()

    def seen(name):
        return next((t for t in monitor.topics() if t.name == name), None)

    try:
        monitor.listening = True
        monitor.open()
        assert until(lambda: seen('/imu') and seen('/camera') and seen('/imu').rate and seen('/camera').rate)
        time.sleep(3.0)
        assert seen('/imu').rate == pytest.approx(100, rel=0.05)
        assert seen('/camera').rate == pytest.approx(15, rel=0.05)      # kayipli abonelik burada kare dusurur
        assert seen('/imu').publishers == ('robot',) and seen('/imu').subscribers == ()        # panel sayilmaz
        assert seen('/thrust').publishers == () and seen('/thrust').age is None

        assert [m.data for _, m in monitor.reader('/model').take()] == ['tekne']       # bir kez, coktan yayinlanmisti
        first, second = monitor.reader('/imu'), monitor.reader('/imu')
        time.sleep(0.5)
        assert 40 <= len(first.take()) <= 65 and 40 <= len(second.take()) <= 65        # birbirinin mesajini almaz

        monitor.listening = False             # yalnizca okuyucusu olanlar dinlenir
        assert until(lambda: robot.camera.get_subscription_count() == 0)
        first.take()
        time.sleep(0.3)
        assert first.take()

        heard, executor = [], SingleThreadedExecutor(context=robot.context)
        robot.create_subscription(Float64, '/goal', heard.append, 10)
        executor.add_node(robot)
        monitor.advertise('/goal', Float64)
        assert until(lambda: seen('/goal') and seen('/goal').publishers == ('sim_panel',))
        monitor.publish('/goal', Float64(data=7.0))
        assert until(lambda: heard, step=lambda: executor.spin_once(timeout_sec=0.05))
        assert heard[0].data == 7.0
    finally:
        monitor.close()


def test_one_failure_does_not_silence_the_other_topics(robot):
    """Panelin dinledigi bir topice baska turde yayin yapilamaz; hata yalnizca o yayini dusurmeli"""
    monitor = TopicMonitor()
    try:
        monitor.listening = True
        monitor.open()
        reader, got = monitor.reader('/imu'), []
        assert until(lambda: got.extend(reader.take()) or got)
        assert until(lambda: any(t.name == '/model' and t.age for t in monitor.topics()))
        monitor.advertise('/model', Float64)
        assert until(lambda: not monitor._outgoing)
        time.sleep(0.3)
        reader.take()
        got.clear()
        assert until(lambda: got.extend(reader.take()) or got) and monitor._thread.is_alive()
        assert until(lambda: monitor.error == '')              # gecici sorun ekranda kalmaz
    finally:
        monitor.close()


def test_monitor_tries_again_when_ros_could_not_be_opened(monkeypatch):
    def broken(*_, **__):
        raise RuntimeError('DDS yok')

    monitor = TopicMonitor()
    with monkeypatch.context() as patch:
        patch.setattr(ros_topics, 'Node', broken)
        monitor.open()
        assert until(lambda: monitor.error == 'DDS yok' and not monitor._thread.is_alive())
    try:
        monitor.open()
        assert until(lambda: monitor.error == '') and monitor._thread.is_alive()
    finally:
        monitor.close()


def test_every_static_frame_reaches_a_late_reader(robot):
    """/tf_static'te her node cercevesini bir kez bildirir; biri surekli yinelese de digerleri kaybolmaz"""
    latched, monitor = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL), TopicMonitor()
    parts = [robot.create_publisher(TFMessage, '/tf_static', latched) for _ in range(25)]

    def tell(k, x=0.0):
        frame = TransformStamped(child_frame_id=f'parca{k}')
        frame.transform.translation.x = x
        parts[k].publish(TFMessage(transforms=[frame]))

    def frames(reader):
        return {t.child_frame_id: t.transform.translation.x for _, m in reader.take() for t in m.transforms}

    for k in range(25):
        tell(k)
    try:
        monitor.listening = True
        monitor.open()
        first, got = monitor.reader('/tf_static'), {}
        assert until(lambda: got.update(frames(first)) or len(got) == 25)
        for x in range(1, 40):
            tell(0, float(x))
        assert until(lambda: got.update(frames(first)) or got['parca0'] == 39.0)
        late = frames(monitor.reader('/tf_static'))
        assert len(late) == 25 and late['parca0'] == 39.0
        assert len(monitor._topics['/tf_static'].kept) == 25   # yinelenen yer kaplamaz
    finally:
        monitor.close()


def test_large_marker_arrays_do_not_push_out_what_came_before(qt, robot):
    """Her isaret mesaji oncekinin ustune eklenir: ekran guncellenmeden art arda gelenlerin hepsi islenmeli"""
    def cubes(space, count):
        header = Header(frame_id='odom')
        return MarkerArray(markers=[Marker(header=header, ns=space, id=i, type=Marker.CUBE) for i in range(count)])

    monitor = ros_topics.TopicMonitor()
    world = layers.World(monitor, Eye())
    world.fixed = world.root = 'odom'
    publisher = robot.create_publisher(MarkerArray, '/marks', 10)
    size = len(serialize_message(cubes('b', 1100)))
    assert size > ros_topics.LARGE
    try:
        layer = layers.MarkerLayer(world, '/marks')
        assert until(lambda: publisher.get_subscription_count() == 1)
        publisher.publish(cubes('eski', 1))
        assert until(lambda: layer.update() or layer.markers)
        publisher.publish(MarkerArray(markers=[Marker(action=Marker.DELETEALL)]))
        publisher.publish(cubes('a', 1000))
        publisher.publish(cubes('b', 1100))
        assert until(lambda: monitor._topics['/marks'].arrivals[-1][1] == size)
        layer.update()
        assert set(layer.markers) == {('a', i) for i in range(1000)} | {('b', i) for i in range(1100)}
        layer.close()
    finally:
        monitor.close()


# ---------------------------------------------------------------- alanlar
def test_fields_are_readable():
    half = math.sqrt(0.5)
    turned = read(Imu(orientation=Quaternion(z=half, w=half)))
    assert turned[('orientation', 'yön')].number == pytest.approx(90)
    assert turned[('linear_acceleration', 'z')].unit == 'm/s²'
    joints = read(JointState(name=['sol', 'sag'], velocity=[1.0, 2.0]))
    assert joints[('velocity', 'sag')].number == 2.0
    frames = TFMessage(transforms=[TransformStamped(child_frame_id=c) for c in ('a', 'b')])
    assert {p[0] for p in read(frames)} == {' → a', ' → b'}
    scan = read(LaserScan(ranges=array('f', [math.inf] + [2.0] * 20)))[('ranges',)]
    assert scan.number is None and '21 değer' in scan.text and '1 tanesi geçersiz' in scan.text


# ---------------------------------------------------------------- gorseller
def image(encoding, pixels, bigendian=0):
    h, w = pixels.shape[:2]
    return Image(height=h, width=w, encoding=encoding, step=pixels.nbytes // h, is_bigendian=bigendian,
                 data=array('B', pixels.tobytes()))


def fix(latitude, longitude, status=0):
    message = NavSatFix(latitude=latitude, longitude=longitude)
    message.status.status = status
    return message


def test_images_keep_their_colors_and_depths(qt):
    picture = views.Picture()
    for encoding, pixel in (('rgb8', (10, 20, 30)), ('bgr8', (30, 20, 10)), ('bgra8', (30, 20, 10, 255))):
        picture.read(image(encoding, np.full((4, 6, len(pixel)), pixel, np.uint8)))
        assert picture.image.pixelColor(5, 3).getRgb()[:3] == (10, 20, 30)
    picture.read(image('16UC1', np.full((4, 6), 1500, '>u2'), 1))
    assert picture.depth[0, 0] == pytest.approx(1.5) and picture.far == 2


def test_track_is_in_meters(qt):
    view = views.TrackView()
    for message in (fix(41.0, 29.0), fix(41.0001, 29.0), fix(math.nan, math.nan, -1)):
        view.feed(0.0, message)
    assert view.points[1] == pytest.approx((0.0, 11.13), abs=0.01) and math.isnan(view.points[2][0])


def odometry(x, y):
    message = Odometry()
    message.pose.pose.position.x, message.pose.pose.position.y = x, y
    return message


@pytest.mark.parametrize('kind, messages', (
    (views.ImageView, (image('yuv422', np.zeros((2, 4, 2), np.uint8)), Image(encoding='rgb8'),
                       image('32FC1', np.full((4, 6), np.nan, np.float32)))),
    (views.ScanView, (LaserScan(), LaserScan(range_max=20.0, ranges=array('f', [math.inf] * 360)),
                      LaserScan(range_max=20.0, angle_increment=0.1, ranges=array('f', [5.0] * 60)))),
    (views.TrackView, (fix(math.nan, math.nan, -1), fix(41.0, 29.0), Odometry())),
    (views.TrackView, (odometry(1.0, math.nan), odometry(1.0, 2.0), odometry(math.nan, 2.0), odometry(3.0, math.inf),
                       odometry(1.7e308, -1.7e308), odometry(4.0, 2.0))),       # iraksayan bir filtre
))
def test_views_survive_empty_and_broken_data(qt, no_errors, kind, messages):
    view = kind()
    view.mouse = QPointF(200, 100)
    view.resize(500, 300)
    view.grab()
    for i, message in enumerate(messages):
        view.feed(float(i), message)
        view.grab()


@pytest.mark.parametrize('values', ([], [1.0], [0.0] * 40, [math.nan] * 40, [math.inf, 1.0] * 20, [1e12, -1e12] * 20))
def test_chart_survives_any_numbers(qt, no_errors, values):
    chart = views.Chart('yön', '°')
    chart.resize(500, 130)
    chart.show_lines(10.0, [('x', 0, np.linspace(0, 10, len(values)), np.array(values, float))])
    chart.grab()


# ---------------------------------------------------------------- sayfa
IMU, SCAN, THRUST = '/imu/data', '/scan', '/thrust'


@pytest.fixture
def monitor():
    return FakeMonitor({IMU: Imu(), SCAN: LaserScan(range_max=20.0, ranges=array('f', [5.0] * 9)),
                        THRUST: Float64(data=3.0)})


@pytest.fixture
def page(qt, no_errors, monitor):
    page = topics.TopicsPage(monitor)
    page.resize(1100, 700)
    page.show()
    page._tick()
    yield page
    page.close()


def test_usual_panes_open_first(page):
    assert set(page.panes) == set(topics.USUAL)
    assert isinstance(page.panes[SCAN].view, views.ScanView) and not page.panes[SCAN].charts
    imu = page.panes[IMU]
    assert imu.view is None and len(imu.charts) == 4           # egim, yon, donus hizi, ivme
    assert 'yayında değil' in page.panes['/odom'].note.text()


def test_ticking_the_list_opens_and_closes_panes(page):
    row = page.list.rows[THRUST]
    row.setCheckState(0, Qt.Checked)
    page._tick()
    assert page.panes[THRUST].tree.ticks() == [('data',)]
    row.setCheckState(0, Qt.Unchecked)
    assert THRUST not in page.panes and THRUST not in page.desk.docks
    page.clear()
    assert not page.panes and not page.monitor.readers         # hicbir topic bosuna dinlenmez


def test_chart_colors_belong_to_fields(page):
    pane = page.panes[IMU]
    x, y = (('linear_acceleration', a) for a in 'xy')
    colors = pane.charts[(('linear_acceleration',), 'm/s²')][1]
    kept = colors[y]
    pane.tree.rows[x].setCheckState(0, Qt.Unchecked)
    assert x not in colors and colors[y] == kept               # digerinin rengi degismez


def test_layout_and_ticks_are_remembered(qt, page, monitor):
    page.open(THRUST)
    page.close_pane('/odom')
    pane = page.panes[IMU]
    pane.tree.rows[('linear_acceleration', 'x')].setCheckState(0, Qt.Unchecked)
    pane.show_fields(True)
    page.desk.docks[SCAN].setFloating(True)
    again = topics.TopicsPage(monitor, page.saved())
    again.show()
    again._tick()
    assert set(again.panes) == set(page.panes) and again.desk.docks[SCAN].isFloating()
    assert again.panes[IMU].wants_fields
    assert ('linear_acceleration', 'x') not in again.panes[IMU].tree.ticks()
    assert ('linear_acceleration', 'y') in again.panes[IMU].tree.ticks()
    again.close()


def test_pause_freezes_and_broken_message_is_reported(page, monitor):
    pane = page.panes[SCAN]
    pane.pause.setChecked(True)
    before = len(pane.history)
    monitor.say(SCAN, LaserScan())
    page._tick()
    assert len(pane.history) == before
    pane.pause.setChecked(False)
    page._tick()
    assert len(pane.history) == before + 1                     # bekleyen kaybolmadi
    pane.reader.waiting.append((time.monotonic(), object()))
    page._tick()
    page._refresh()
    assert 'gösterilemedi' in pane.note.text()


def test_search_narrows_the_list(page):
    page.search.setText('float')              # adin yani sira turde de arar
    assert list(page.list.rows) == [THRUST] and set(page.panes) == set(topics.USUAL)


def test_hidden_page_listens_only_for_floating_panes(page, monitor):
    page.desk.docks[SCAN].setFloating(True)
    page.hide()
    assert [r.name for r in monitor.readers] == [SCAN] and not monitor.listening and page.timer.isActive()
    page.desk.docks[SCAN].setFloating(False)
    assert not monitor.readers and not page.timer.isActive()
