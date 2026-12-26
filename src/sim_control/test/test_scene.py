"""3B gorunum: cerceveler, modeller, katmanlar ve sayfa (ekransiz, Gazebo olmadan)"""
import math
import os
import struct
import time
from array import array

import numpy as np
import pytest

pytest.importorskip('PyQt5.QtWidgets')
pytest.importorskip('tf2_py')
markers = pytest.importorskip('visualization_msgs.msg')

from builtin_interfaces.msg import Duration, Time                                              # noqa: E402
from conftest import SOURCES, FakeMonitor                                                      # noqa: E402
from geometry_msgs.msg import (Point, Pose, PoseWithCovarianceStamped, Quaternion,             # noqa: E402
                               TransformStamped, Vector3)
from nav_msgs.msg import OccupancyGrid, Odometry                                               # noqa: E402
from PyQt5.QtCore import QEvent, QPoint, QPointF, Qt                                           # noqa: E402
from PyQt5.QtGui import QMouseEvent, QWheelEvent                                               # noqa: E402
from sensor_msgs.msg import CameraInfo, Image, LaserScan, PointCloud2, PointField              # noqa: E402
from sim_control import meshes                                                                 # noqa: E402
from sim_control.frames import Frames, NotYet, NoTransform                                     # noqa: E402
from sim_control.panel import scene                                                            # noqa: E402
from sim_control.panel.gl import LINES, Eye, Renderer, Shape                                   # noqa: E402
from sim_control.robot import read_robot                                                       # noqa: E402
from std_msgs.msg import ColorRGBA, Header, String                                             # noqa: E402
from tf2_msgs.msg import TFMessage                                                             # noqa: E402

SHIP = os.path.join(SOURCES, 'sim_files', 'urdf', 'ship.urdf')
LEFT = Quaternion(z=math.sqrt(0.5), w=math.sqrt(0.5))          # sola 90 derece


def stamp(t):
    return Time(sec=int(t), nanosec=round(t % 1 * 1e9))


def link(parent, child, t=0.0, x=0.0, y=0.0, z=0.0, turn=None):
    out = TransformStamped(header=Header(frame_id=parent, stamp=stamp(t)), child_frame_id=child)
    out.transform.translation, out.transform.rotation = Vector3(x=x, y=y, z=z), turn or Quaternion(w=1.0)
    return out


# ---------------------------------------------------------------- cerceveler
@pytest.fixture
def frames():
    """Tekne (4, 2) noktasinda, kuzeye bakiyor; lidar 0,5 m onunde"""
    frames = Frames()
    frames.feed(TFMessage(transforms=[link('base_link', 'lidar', x=0.5)]), static=True)
    for t in (10.0, 11.0):
        frames.feed(TFMessage(transforms=[link('odom', 'base_link', t, x=t - 6.0, y=2.0, turn=LEFT)]))
    return frames


def test_transforms_follow_the_message_time(frames):
    assert frames.main() == frames.root('lidar') == 'odom'
    assert frames.transform('odom', '/lidar', stamp(10.5))[:3, 3] == pytest.approx([4.5, 2.5, 0.0])
    assert frames.transform('odom', 'lidar')[:3, 3] == pytest.approx([5.0, 2.5, 0.0])       # en yenisi
    with pytest.raises(NotYet):
        frames.transform('odom', 'lidar', stamp(11.1))
    with pytest.raises(NoTransform, match='kamera çerçevesi yok'):
        frames.transform('odom', 'kamera')


def test_restart_forgets_the_past_but_a_wrong_clock_does_not(frames):
    frames.feed(TFMessage(transforms=[link('base_link', 'kol', 1.8e9)]))                     # use_sim_time unutulmus
    frames.feed(TFMessage(transforms=[link('odom', 'base_link', 11.1)]))
    assert frames.restarts == 0
    frames.feed(TFMessage(transforms=[link('odom', 'base_link', 0.5, x=1.0)]))
    assert frames.restarts == 1
    assert frames.transform('odom', 'lidar', stamp(0.5))[:3, 3] == pytest.approx([1.5, 0.0, 0.0])


# ---------------------------------------------------------------- modeller
SQUARE = np.array([[[0, 0, 0], [2, 0, 0], [2, 1, 0]], [[0, 0, 0], [2, 1, 0], [0, 1, 0]]], np.float32)
FILES = {
    'binary.stl': b'\0' * 80 + struct.pack('<I', 2) + b''.join(b'\0' * 12 + t.tobytes() + b'\0\0' for t in SQUARE),
    'text.stl': '\n'.join(['solid s'] + [f'vertex {x} {y} {z}' for t in SQUARE for x, y, z in t]).encode(),
    'quad.obj': b'v 0 0 0\nv 2 0 0\nv 2 1 0\nv 0 1 0\nf 1/1/1 2/2/1 -2 -1\n',
    # santimetre, y yukari: karenin 1'lik kenari z eksenindeyken dosyada y'dedir
    'quad.dae': b'''<COLLADA xmlns="http://www.collada.org/2005/11/COLLADASchema"><asset><unit meter="0.01"/>
      <up_axis>Y_UP</up_axis></asset><library_geometries><geometry id="g"><mesh>
      <source id="p"><float_array id="a" count="12">0 0 0 100 0 0 100 0 -100 0 0 -100</float_array></source>
      <vertices id="v"><input semantic="POSITION" source="#p"/></vertices>
      <polylist count="1"><input semantic="VERTEX" source="#v" offset="0"/><vcount>4</vcount><p>0 1 2 3</p></polylist>
      </mesh></geometry></library_geometries><library_visual_scenes><visual_scene id="s"><node>
      <scale>2 1 1</scale><instance_geometry url="#g"/></node></visual_scene></library_visual_scenes></COLLADA>''',
}


@pytest.mark.parametrize('name', FILES)
def test_mesh_files_give_the_same_square(tmp_path, name):
    (tmp_path / name).write_bytes(FILES[name])
    vertices = meshes.load(f'file://{tmp_path / name}')
    assert vertices[:, :3] == pytest.approx(SQUARE.reshape(-1, 3), abs=1e-6)
    assert vertices[:, 3:] == pytest.approx(np.tile([0, 0, 1], (6, 1)), abs=1e-6)


def test_mesh_problems_are_explained(tmp_path):
    (tmp_path / 'bozuk.stl').write_bytes(b'\xff' * 200)
    for uri, message in (('package://yok_boyle_paket/a.stl', 'paketi bulunamadı'), ('/yok/a.stl', 'a.stl bulunamadı'),
                         ('/a.step', 'yalnızca'), (str(tmp_path / 'bozuk.stl'), 'okunamadı')):
        with pytest.raises(ValueError, match=message):
            meshes.load(uri)


def test_boat_model_is_complete():
    with open(SHIP) as f:
        text = f.read().replace('package://sim_files', os.path.join(SOURCES, 'sim_files'))
    parts, problems = read_robot(text)
    assert not problems and {p.frame for p in parts} >= {'base_link', 'leftmotor_link', 'rightmotor_link', 'gpu_lidar'}
    hull = next(p for p in parts if p.frame == 'base_link')
    size = np.ptp(hull.vertices[:, :3] @ hull.matrix[:3, :3].T, axis=0)
    assert 1.0 < size[0] < 1.6 and 0.6 < size[1] < 1.2         # m
    assert read_robot('<robot><link')[1]                       # yarim metin de aciklanir


# ---------------------------------------------------------------- bakis
@pytest.mark.parametrize('flat', (False, True))
def test_eye_ray_goes_through_the_projected_point(flat):
    eye = Eye()
    eye.flat = flat
    eye.ride((500000.0, 4500000.0, 0.0), 0.7)                  # UTM boyutunda koordinatlar
    point = eye.center() + (1.0, -2.0, 0.5)
    x, y = eye.project([point], 900, 600)[0]
    start, way = eye.ray(x, y, 900, 600)
    along = np.dot(point - start, way) / np.dot(way, way)
    assert np.linalg.norm(start + along * way - point) < 1e-3


def test_changing_the_anchor_keeps_the_picture():
    eye = Eye()
    before = eye.project([[1.0, 2.0, 0.0]], 900, 600)
    eye.ride((5.0, 5.0, 0.0), 1.0, still=True)
    assert eye.project([[1.0, 2.0, 0.0]], 900, 600) == pytest.approx(before)


# ---------------------------------------------------------------- sayfa ve katmanlar
class Boat(FakeMonitor):
    """Cerceveleri bilinen sahte tekne: (4, 2) noktasinda, kuzeye bakiyor, simulasyon saati 10 s"""

    def __init__(self):
        super().__init__({'/tf_static': TFMessage(transforms=[link('base_link', 'sensor', x=0.5)])})
        self.move(10.0, 4.0, 2.0)

    def move(self, t, x, y):
        self.say('/tf', TFMessage(transforms=[link('odom', 'base_link', t, x=x, y=y, turn=LEFT)]))
        self.say('/odom', Odometry(header=Header(frame_id='odom', stamp=stamp(t))))
        pose = self.last['/odom'][1].pose.pose
        pose.position, pose.orientation = Point(x=x, y=y), LEFT


HERE = Header(frame_id='sensor', stamp=stamp(10.0))


@pytest.fixture
def monitor():
    return Boat()


@pytest.fixture
def page(qt, no_errors, monitor):
    page = scene.ScenePage(monitor)
    page.resize(1100, 700)
    page.show()
    page._tick()
    yield page
    page.leave()
    page.close()


def points(page, name):
    """Katmanin cizdigi koselerin dunyadaki yeri"""
    out = [s.data['position'] @ s.placed()[:3, :3].T + s.placed()[:3, 3] for s in page.layers[name].shapes]
    return np.concatenate(out) if out else np.zeros((0, 3))


def show(page, name, message):
    page.monitor.say(name, message)
    page.toggle(name, True)
    page._tick()
    return page.layers[name]


def test_scan_lands_in_the_world(page):
    scan = LaserScan(header=HERE, angle_increment=math.pi / 2, range_min=0.1, range_max=20.0,
                     ranges=array('f', [3.0, 2.0, math.inf, 30.0]))
    show(page, '/scan', scan)
    assert points(page, '/scan') == pytest.approx(np.array([[4, 5.5, 0], [2, 2.5, 0]]), abs=1e-5)


def test_points_pile_up_only_when_asked(page, monitor):
    scan = LaserScan(header=HERE, range_max=20.0, ranges=array('f', [3.0]))
    layer = show(page, '/scan', scan)
    monitor.say('/scan', scan)
    page._tick()
    assert len(points(page, '/scan')) == 1
    layer.change('keep', 60.0)
    monitor.say('/scan', scan)
    page._tick()
    assert len(points(page, '/scan')) == 2
    page.wipe()
    page._tick()
    assert len(points(page, '/scan')) == 1                     # eldeki son tarama kalir


def test_cloud_keeps_its_own_colors(page):
    kind = np.dtype({'names': ['x', 'y', 'z', 'rgb'], 'formats': ['<f4'] * 3 + ['<u4'], 'offsets': [0, 4, 8, 16],
                     'itemsize': 20})
    data = np.zeros(3, kind)
    data['x'], data['rgb'] = (1.0, math.nan, 2.0), 0x0A141E
    cloud = PointCloud2(header=HERE, height=1, width=3, point_step=20, row_step=60, data=array('B', data.tobytes()),
                        fields=[PointField(name=n, offset=o, datatype=7, count=1)
                                for n, o in (('x', 0), ('y', 4), ('z', 8), ('rgb', 16))])
    layer = show(page, '/cloud', cloud)
    assert points(page, '/cloud') == pytest.approx(np.array([[4, 3.5, 0], [4, 4.5, 0]]))
    assert layer.shapes[0].data['color'][0].tolist() == [10, 20, 30, 255]


def test_depth_image_becomes_points(page, monitor):
    depth = np.full((4, 6), 5.0, np.float32)
    image = Image(header=HERE, height=4, width=6, step=24, encoding='32FC1', data=array('B', depth.tobytes()))
    layer = show(page, '/camera/depth/image_raw', image)
    assert 'camera_info' in layer.problem
    monitor.say('/camera/camera_info', CameraInfo(width=12, height=8, k=[10.0, 0, 6, 0, 10, 4, 0, 0, 1]))  # iki kat buyuk
    page._refresh()
    monitor.say('/camera/depth/image_raw', image)
    layer.change('step', 1)
    page._tick()
    page._tick()
    found = points(page, '/camera/depth/image_raw')
    assert len(found) == 24 and found[:, 1] == pytest.approx(7.5)                            # 5 m onunde duz duvar
    assert found[0] == pytest.approx([1.0, 7.5, 2.0])          # sol ust piksel: 3 m solda, 2 m yukarida


def test_depth_can_be_thinned_from_the_panel(page, monitor):
    depth = np.full((8, 8), 5.0, np.float32)
    image = Image(header=HERE, height=8, width=8, step=32, encoding='32FC1', data=array('B', depth.tobytes()))
    monitor.say('/camera/camera_info', CameraInfo(width=8, height=8, k=[10.0, 0, 4, 0, 10, 4, 0, 0, 1]))
    layer = show(page, '/camera/depth/image_raw', image)
    page._refresh()
    label = next(p.label for p in layer.options() if p.key == 'step')
    grid = page.box.body.layout()
    row = next(r for r in range(grid.rowCount()) if grid.itemAtPosition(r, 0).widget().text() == label)
    for step, left in ((2, 16), (3, 9)):
        grid.itemAtPosition(row, 1).widget().spin.setValue(step)
        assert len(points(page, '/camera/depth/image_raw')) == left
    monitor.say('/camera/depth/image_raw', image)
    page._tick()
    assert not layer.problem and len(points(page, '/camera/depth/image_raw')) == 9


@pytest.mark.parametrize('info', ('/camera/camera_info', '/raw/camera/camera_info', '/camera_info'))
def test_untouched_camera_finds_its_info(page, monitor, info):
    """Kopru tek bir camera_info yayinlar; /raw/camera/... goruntusu de onu kullanir"""
    monitor.say(info, CameraInfo(width=6, height=4, k=[10.0, 0, 3, 0, 10, 2, 0, 0, 1]))
    image = Image(header=HERE, height=4, width=6, step=18, encoding='rgb8', data=array('B', bytes(72)))
    layer = show(page, '/raw/camera/image_raw', image)
    assert not layer.problem and layer.shapes


def test_map_stays_after_wiping(page):
    grid = OccupancyGrid(header=Header(frame_id='odom'), data=array('b', [0, 100, -1, 0, 0, 0]))
    grid.info.width, grid.info.height, grid.info.resolution = 3, 2, 0.5
    grid.info.origin = Pose(position=Point(x=-1.0, y=3.0), orientation=LEFT)
    layer = show(page, '/map', grid)
    assert points(page, '/map').min(axis=0) == pytest.approx([-2.0, 3.0, 0.0])
    assert points(page, '/map').max(axis=0) == pytest.approx([-1.0, 4.5, 0.0])
    assert [layer.shapes[0].picture.pixelColor(x, 0).alpha() for x in range(3)] == [255, 255, 0]
    page.wipe()
    page._tick()
    assert layer.shapes


def marker(number, kind, frame='odom', **more):
    return markers.Marker(header=Header(frame_id=frame, stamp=stamp(10.0)), id=number, type=kind,
                          scale=Vector3(x=1.0, y=1.0, z=1.0), color=ColorRGBA(r=1.0, a=1.0), **more)


def test_markers_live_move_and_die(page, monitor):
    kinds = markers.Marker
    follows = marker(0, kinds.CUBE, 'base_link', frame_locked=True, pose=Pose(position=Point(x=2.0)))
    array_ = markers.MarkerArray(markers=[
        follows, marker(1, kinds.SPHERE, lifetime=Duration(nanosec=50_000_000)), marker(2, kinds.CUBE),
        marker(3, kinds.TEXT_VIEW_FACING, text='Kapı'), marker(4, kinds.MESH_RESOURCE, mesh_resource='/yok/a.stl')])
    layer = show(page, '/marks', array_)
    assert len(layer.shapes) == 3 and layer.labels[0][1] == 'Kapı' and 'a.stl' in layer.problem
    assert points(page, '/marks')[:36].mean(axis=0) == pytest.approx([4.0, 4.0, 0.0], abs=1e-6)
    monitor.move(10.1, 7.0, 2.0)
    time.sleep(0.06)
    page._tick()
    assert len(layer.shapes) == 2 and points(page, '/marks')[:36].mean(axis=0) == pytest.approx([7, 4, 0], abs=1e-6)
    monitor.say('/marks', markers.MarkerArray(markers=[marker(2, 0, action=kinds.DELETE)]))
    page._tick()
    assert len(layer.shapes) == 1
    monitor.say('/marks', markers.MarkerArray(markers=[marker(0, 0, action=kinds.DELETEALL)]))
    page._tick()
    assert not layer.shapes and not layer.labels


def test_no_marker_of_a_large_array_is_lost(page, monitor):
    kinds = markers.Marker
    layer = show(page, '/marks', marker(9999, kinds.CUBE))
    everything = [marker(0, 0, action=kinds.DELETEALL), *(marker(i, kinds.CUBE) for i in range(300))]
    monitor.say('/marks', markers.MarkerArray(markers=everything))
    page._tick()
    assert {number for _, number in layer.markers} == set(range(300)) and len(layer.shapes) == 300


@pytest.mark.parametrize('action', (markers.Marker.DELETE, markers.Marker.DELETEALL))
def test_deleted_marker_does_not_come_back(page, monitor, action):
    early = [marker(i, markers.Marker.CUBE, 'base_link') for i in (1, 2)]
    for m in early:
        m.header.stamp = stamp(10.05)
    layer = show(page, '/marks', markers.MarkerArray(markers=early))
    assert not layer.shapes                   # o anin konumu henuz gelmedi
    monitor.say('/marks', marker(1, 0, action=action))
    page._tick()
    monitor.move(10.1, 4.0, 2.0)
    page._tick()
    left = {2} if action == markers.Marker.DELETE else set()
    assert {number for _, number in layer.markers} == left


def test_late_marker_does_not_replace_a_newer_one(page, monitor):
    old, new = marker(1, markers.Marker.CUBE, 'base_link'), marker(1, markers.Marker.SPHERE)
    old.header.stamp = stamp(10.05)
    layer = show(page, '/marks', old)
    monitor.say('/marks', new)
    page._tick()
    monitor.move(10.1, 4.0, 2.0)
    page._tick()
    assert [m[0].type for m in layer.markers.values()] == [markers.Marker.SPHERE]


def test_locked_text_moves_with_its_frame(page, monitor):
    name = marker(0, markers.Marker.TEXT_VIEW_FACING, 'base_link', frame_locked=True, text='Tekne',
                  pose=Pose(position=Point(x=2.0, z=1.0)))
    layer = show(page, '/marks', name)
    assert layer.labels[0][0] == pytest.approx([4, 4, 1])
    monitor.move(10.1, 9.0, 9.0)
    page._tick()
    (place, text), = layer.labels
    assert place == pytest.approx([9, 11, 1]) and text == 'Tekne'


def test_track_is_kept_while_hidden_and_cleared_on_restart(page, monitor):
    page.toggle('/odom', True)
    page.hide()
    for k in range(5):
        monitor.move(10.1 + k, 4.0 + k, 2.0)
        page._tick()
    layer = page.layers['/odom']
    assert layer.end - layer.start == 5 and points(page, '/odom')[0] == pytest.approx([4, 2, 0])
    page.wipe()
    page._tick()
    assert layer.end == layer.start                            # silinen yol, eldeki son mesajla geri gelmez
    for t in (0.5, 0.6):                      # simulasyon yeniden baslatildi
        monitor.move(t, 0.0, 0.0)
        page._tick()
    assert page.restarts == 1 and points(page, '/odom')[0] == pytest.approx([0, 0, 0])


def test_late_and_impossible_frames(page, monitor):
    layer = show(page, '/scan', LaserScan(header=Header(frame_id='sensor', stamp=stamp(10.05)), range_max=9.0,
                                          ranges=array('f', [1.0])))
    assert not layer.shapes                                    # o anin konumu henuz gelmedi
    monitor.move(10.1, 4.0, 2.0)
    page._tick()
    assert layer.shapes and not layer.problem
    monitor.say('/scan', LaserScan(header=Header(frame_id='sensor', stamp=stamp(1.8e9)), range_max=9.0,
                                   ranges=array('f', [1.0])))
    page._tick()
    assert 'use_sim_time' in layer.problem and layer.shapes
    monitor.say('/scan', LaserScan(header=Header(frame_id='map'), ranges=array('f', [1.0])))
    page._tick()
    page._refresh()
    assert 'map çerçevesi yok' in layer.problem and page.list.rows['/scan'].text(1) == 'sorun var'


def test_broken_message_does_not_stop_the_scene(page, monitor):
    monitor.say('/bad', PointCloud2(header=HERE, width=5, height=1, point_step=12, row_step=60, data=array('B', [0] * 7),
                                    fields=[PointField(name=n, datatype=7, count=1) for n in 'xyz']))
    page.toggle('/bad', True)
    show(page, '/scan', LaserScan(header=HERE, range_max=9.0, ranges=array('f', [1.0])))
    assert page.layers['/bad'].problem and page.layers['/scan'].shapes


def test_camera_is_not_listened_to_while_hidden(page, monitor):
    show(page, '/camera/image_raw', Image(header=HERE))
    page.hide()
    assert '/camera/image_raw' not in [r.name for r in monitor.readers]
    page.show()
    assert '/camera/image_raw' in [r.name for r in monitor.readers]


# ---------------------------------------------------------------- fare ve secenekler
def drag(view, start, end):
    held = Qt.LeftButton
    for kind, spot, button, buttons in ((QEvent.MouseButtonPress, start, held, held),
                                        (QEvent.MouseMove, end, Qt.NoButton, held),
                                        (QEvent.MouseButtonRelease, end, held, Qt.NoButton)):
        handler = {QEvent.MouseButtonPress: view.mousePressEvent, QEvent.MouseMove: view.mouseMoveEvent,
                   QEvent.MouseButtonRelease: view.mouseReleaseEvent}[kind]
        handler(QMouseEvent(kind, spot, button, buttons, Qt.NoModifier))


def pixel(view, point):
    return QPointF(*view.eye.project([point], view.width(), view.height())[0])


def test_follows_the_boat_until_told_otherwise(page, monitor):
    assert page.eye.center() == pytest.approx([4, 2, 0])
    page.follow.setChecked(False)
    monitor.move(10.1, 6.0, 2.0)
    page._tick()
    assert page.eye.center() == pytest.approx([4, 2, 0])
    page.follow.setChecked(True)
    assert page.eye.center() == pytest.approx([6, 2, 0])
    page.fixed = 'base_link'
    page._refresh()
    page._move_eye(still=True)
    assert page.world.seen_from_fixed((6.0, 5.0, 0.0)) == pytest.approx([3, 0, 0])           # 3 m onunde


def test_measuring_and_dragging(page):
    view = page.view
    page.flat.setChecked(True)
    page.tools[scene.MEASURE].click()
    for point in ((4.0, 2.0, 0.0), (7.0, 6.0, 0.0)):
        drag(view, pixel(view, point), pixel(view, point))
    assert view._text(view._measure_ends()) == '5.00 m'
    page.tools[scene.MEASURE].click()
    held = view.ground(QPointF(300, 200))
    drag(view, QPointF(300, 200), QPointF(380, 240))
    assert view.ground(QPointF(380, 240)) == pytest.approx(held)                             # tutulan yer fareyle gelir


def test_wheel_zooms_from_above_even_when_the_center_is_under_water(page):
    view, spot = page.view, QPointF(300, 200)
    page.eye.look_at((4.0, 2.0, -3.8))        # perspektifte Shift ile asagi kaydirilmis
    page.flat.setChecked(True)
    held = view.ground(spot)
    for _ in range(20):
        view.wheelEvent(QWheelEvent(spot, spot, QPoint(), QPoint(0, 120), Qt.NoButton, Qt.NoModifier, Qt.NoScrollPhase,
                                    False))
        assert view.ground(spot)[:2] == pytest.approx(held[:2])                # farenin altindaki yer kaymaz
    assert page.eye.distance < 1.0


@pytest.mark.parametrize('end, expected', (((6.0, 7.0, 0.0), 90.0), (None, 45.0)))           # None: tekneden hedefe
def test_goal_is_published(page, monitor, end, expected):
    view, goal = page.view, (6.0, 4.0, 0.0)
    page.tools[scene.AIM].click()
    drag(view, pixel(view, goal), pixel(view, end or goal))
    (name, message), = monitor.sent
    p, q = message.pose.position, message.pose.orientation
    assert name == '/goal_pose' and message.header.frame_id == 'odom' and message.header.stamp.sec == 10
    assert (p.x, p.y) == pytest.approx((6, 4)) and math.degrees(2 * math.atan2(q.z, q.w)) == pytest.approx(expected)
    assert view.tool == '' and not page.tools[scene.AIM].isChecked()


def test_goal_is_refused_when_the_topic_has_another_type(page, monitor):
    monitor.say(scene.GOAL, PoseWithCovarianceStamped())
    page._refresh()
    page.tools[scene.AIM].click()
    assert 'PoseWithCovarianceStamped' in page.view.note
    assert page.view.tool == '' and not page.tools[scene.AIM].isChecked()


@pytest.mark.parametrize('follow', (True, False))
def test_panned_view_is_remembered(qt, page, monitor, follow):
    page.follow.setChecked(follow)
    page.eye.look_at(page.eye.center() + (3.0, 4.0, 0.0))
    again = scene.ScenePage(monitor, page.saved())
    again.show()
    again._tick()
    assert again.follow.isChecked() == follow and again.eye.center() == pytest.approx(page.eye.center())
    again.leave()
    again.close()


def test_choices_are_remembered(qt, page, monitor):
    page.toggle('frames', True)
    page.box.findChildren(scene.Editor)[0].spin.setValue(0.8)
    page.toggle('grid', False)
    page.flat.setChecked(True)
    page.eye.distance = 40.0
    again = scene.ScenePage(monitor, page.saved())
    again.show()
    again._tick()
    assert again.layers['frames'].settings['size'] == 0.8 and 'grid' not in again.layers
    assert again.flat.isChecked() and again.eye.distance == 40.0
    again.leave()
    again.close()


def test_scene_is_drawn_or_the_reason_is_shown(qt, page, monitor, monkeypatch):
    show(page, '/marks', marker(0, markers.Marker.CUBE, pose=Pose(position=Point(x=4.0, y=2.0))))
    if page.view.renderer is not None:        # ekransiz makinede OpenGL olmayabilir
        color = page.view.grab().toImage().pixelColor(page.view.width() // 2, page.view.height() // 2)
        assert color.red() > 90 and color.green() < 10
    monkeypatch.setattr(scene, 'Renderer', lambda: (_ for _ in ()).throw(RuntimeError('OpenGL yok')))
    plain = scene.ScenePage(monitor)
    plain.show()
    plain._tick()
    plain.view.grab()
    assert 'OpenGL yok' in plain.view.problem and plain.layers
    plain.leave()
    plain.close()


def test_graphics_memory_is_released(qt):
    try:
        renderer = Renderer()
    except RuntimeError:
        pytest.skip('OpenGL yok')
    for _ in range(3):
        shapes = [Shape(LINES, np.random.rand(20, 3)) for _ in range(4)]
        renderer.render(200, 100, Eye(), shapes, '#000000')
        assert set(renderer.loaded) == set(shapes)
    renderer.close()
    assert not renderer.loaded


def test_robot_model_moves_with_its_frames(page, monitor):
    text = '''<robot name="r"><material name="m"><color rgba="1 0 0 0.5"/></material><link name="base_link"><visual>
      <origin xyz="1 0 0"/><geometry><box size="2 1 1"/></geometry><material name="m"/></visual></link></robot>'''
    layer = show(page, '/robot_description', String(data=text))
    box = points(page, '/robot_description')
    assert box.min(axis=0) == pytest.approx([3.5, 2.0, -0.5]) and box.max(axis=0) == pytest.approx([4.5, 4.0, 0.5])
    assert layer.shapes[0].color[3] == 0.5
    monitor.move(10.1, 0.0, 0.0)
    page._tick()
    assert points(page, '/robot_description').mean(axis=0) == pytest.approx([0, 1, 0], abs=1e-6)
