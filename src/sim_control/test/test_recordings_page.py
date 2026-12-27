"""Kayitlar sayfasi: kaydetme dugmesi, liste, izleyici (ekransiz, Gazebo olmadan)"""
import math
import os
import time

import numpy as np
import pytest

pytest.importorskip('rclpy')
pytest.importorskip('rosbag2_py')
pytest.importorskip('PyQt5.QtWidgets')

from conftest import FakeMonitor, until, write_log                                             # noqa: E402
from geometry_msgs.msg import TransformStamped                                                 # noqa: E402
from nav_msgs.msg import Odometry                                                              # noqa: E402
from PyQt5.QtCore import QEvent, QPointF, Qt                                                   # noqa: E402
from PyQt5.QtGui import QMouseEvent                                                            # noqa: E402
from PyQt5.QtWidgets import QMessageBox                                                        # noqa: E402
from sensor_msgs.msg import CompressedImage, Imu, LaserScan                                    # noqa: E402
from sim_control import images                                                                 # noqa: E402
from sim_control.config import SimulationConfig                                                # noqa: E402
from sim_control.launcher import SETTINGS                                                      # noqa: E402
from sim_control.panel import app, player, recordings, views                                   # noqa: E402
from std_msgs.msg import Float64                                                               # noqa: E402
from tf2_msgs.msg import TFMessage                                                             # noqa: E402

SPEED = ('/odom', 'twist', 'twist', 'linear', 'x')


def odometry(t):
    message = Odometry()
    message.header.frame_id, message.child_frame_id = 'odom', 'base_link'
    message.header.stamp.sec, message.header.stamp.nanosec = int(t), int(t % 1 * 1e9)
    message.pose.pose.position.x, message.twist.twist.linear.x = t, math.sin(t)
    return message


def transform(t):
    part = TransformStamped(child_frame_id='base_link')
    part.header.frame_id, part.transform.translation.x = 'odom', t
    part.header.stamp.sec, part.header.stamp.nanosec = int(t), int(t % 1 * 1e9)
    return TFMessage(transforms=[part])


@pytest.fixture
def folder(tmp_path):
    """60 s'lik bir kayit: tekne +x yonunde 1 m/s gider"""
    photo = CompressedImage(format='jpeg', data=images.jpeg(np.full((48, 64, 3), 90, np.uint8)))
    log = [(0.05 * i, '/odom', odometry(0.05 * i)) for i in range(1201)]
    log += [(0.05 * i, '/tf', transform(0.05 * i)) for i in range(1201)]
    log += [(0.1 * i, '/oak/rgb/compressed', photo) for i in range(600)]
    log += [(0.02 * i, '/imu/data', Imu()) for i in range(3000)] + [(1.0, '/thrust', Float64(data=30.0))]
    path = write_log(tmp_path / '2027-01-15_10-00-00', sorted(log, key=lambda m: m[0]))
    SimulationConfig({'world.course': True, 'waves.height': 0.3}).save(os.path.join(path, SETTINGS))
    write_log(tmp_path / 'havuz_denemesi', [(0.0, '/scan', LaserScan()), (1.0, '/scan', LaserScan())])
    (tmp_path / 'baska_bir_klasor').mkdir()
    return str(tmp_path)


@pytest.fixture
def page(qt, no_errors, folder):
    page = recordings.RecordingsPage(folder=folder)
    page.resize(1100, 700)
    page.show()
    yield page
    page.leave()
    page.close()


@pytest.fixture
def viewer(qt, page):
    page.list.setCurrentItem(next(page.list.topLevelItem(i) for i, r in enumerate(page.items) if r.name[:4] == '2027'))
    page.opener.click()
    assert until(lambda: page.viewer is not None, step=qt.processEvents)
    assert until(lambda: ready(page.viewer.charts), step=qt.processEvents)
    return page.viewer


def ready(charts):
    return charts.work is None and not charts.queue


def test_list_tells_the_recordings_apart(page):
    assert [recordings.title_of(r) for r in page.items] == ['havuz_denemesi', time.strftime(
        '%d.%m.%Y  %H:%M:%S', time.localtime(1_800_000_000))]                  # baska klasorler listede yok
    page.list.setCurrentItem(page.list.topLevelItem(1))
    assert 'TEKNOFEST' in page.about.text() and 'Yükseklik (Hs) 0.3 m' in page.about.text()
    rows = [page.contents.topLevelItem(i) for i in range(page.contents.topLevelItemCount())]
    assert {r.text(0): (r.text(1), r.text(2)) for r in rows}['/imu/data'] == ('3000', '50.0 Hz')


def test_deleting_asks_first(page, monkeypatch, folder):
    page.list.setCurrentItem(page.list.topLevelItem(0))
    monkeypatch.setattr(QMessageBox, 'question', lambda *_: QMessageBox.No)
    page.remover.click()
    assert len(page.items) == 2
    monkeypatch.setattr(QMessageBox, 'question', lambda *_: QMessageBox.Yes)
    page.remover.click()
    assert [r.name for r in page.items] == ['2027-01-15_10-00-00'] and not os.path.exists(folder + '/havuz_denemesi')


def test_charts_show_the_whole_recording(viewer):
    charts = viewer.charts
    (chart, colors), = [v for k, v in charts.charts.items() if k[0] == SPEED[:-1]]
    assert list(colors) == [SPEED] and len(chart.lines[0][2]) == 1201          # ilk acilista hiz kendiliginden cizilir
    assert (chart.now - chart.span, chart.now) == pytest.approx((0.0, 60.0))
    charts.zoom(10.0, 20.0)
    x = chart.LEFT + 0.25 * (chart.width() - chart.LEFT - chart.RIGHT)
    for kind in (QEvent.MouseButtonPress, QEvent.MouseButtonRelease):
        event = QMouseEvent(kind, QPointF(x, 60), Qt.LeftButton, Qt.LeftButton, Qt.NoModifier)
        (chart.mousePressEvent if kind == QEvent.MouseButtonPress else chart.mouseReleaseEvent)(event)
    assert viewer.player.position == pytest.approx(12.5, abs=0.05)             # tiklanan ana gidilir
    charts.zoom(-math.inf, math.inf)
    assert charts.window == pytest.approx((0.0, 60.0))
    charts.zoom(55.0, 65.0)
    assert charts.window == pytest.approx((50.0, 60.0))        # kaydin disina cikilmaz


def test_thinned_line_keeps_the_peaks_and_the_gaps(qt):
    values = np.zeros(100_000)
    values[[31_234, 77_777]] = 9.0, -9.0
    kept = views.thin(values, 500)
    assert len(kept) < 1500 and {31_234, 77_777} <= set(kept)
    chart = views.LogChart('x')
    stamps = np.linspace(0, 100, 100_000)
    stamps[60_000:] += 20.0                                    # 20 s veri yok
    chart.set_lines([('x', 0, stamps, values)])
    chart.show_window(0.0, 120.0, 5.0, None)
    (_, t, y), = chart._visible(500)
    hole, = np.flatnonzero(np.isnan(t))
    assert 59.8 < t[hole - 1] < 60.0 and 80.0 <= t[hole + 1] < 80.2


def test_live_pages_work_on_a_recording(qt, viewer):
    viewer.tabs.setCurrentWidget(viewer.topics)
    assert set(viewer.topics.panes) == {'/oak/rgb/compressed', '/imu/data', '/odom'}           # adi farkli kamera da bulunur
    viewer.player.seek(30.0)
    pane = viewer.topics.panes['/odom']
    assert until(lambda: pane.fields and pane.fields[SPEED[1:]][0] == pytest.approx(30.0, abs=0.06), step=qt.processEvents)
    assert pane.history[0][0] >= 9.9 and pane.view.points[0][0] == 0.0         # grafik son 20 s, yol bastan beri
    viewer.player.seek(5.0)
    assert until(lambda: pane.fields[SPEED[1:]][0] < 5.1, step=qt.processEvents)
    assert max(s for s, _ in pane.history) < 5.1               # geri sarinca ileridekiler kalmaz
    assert not np.isnan([p[0] for p in pane.view.points]).any()

    viewer.tabs.setCurrentWidget(viewer.scene)
    scene = viewer.scene
    assert until(lambda: '/odom' in scene.layers and scene.layers['/odom'].shapes, step=qt.processEvents)
    layer = scene.layers['/odom']
    viewer.player.seek(40.0)
    assert until(lambda: layer.end and layer.points[layer.end - 1][0] > 39.8, step=qt.processEvents)
    assert layer.points[layer.start][0] == 0.0 and np.diff(layer.points[layer.start:layer.end, 0]).max() < 0.2
    assert scene.world.place('base_link')[0, 3] == pytest.approx(40.0, abs=0.1) and not layer.problem
    viewer.player.seek(20.0)
    assert until(lambda: layer.end and layer.points[layer.end - 1][0] < 20.1, step=qt.processEvents)
    assert scene.world.place('base_link')[0, 3] == pytest.approx(20.0, abs=0.1)
    assert not scene.tools['aim'].isVisible()                  # gecmise hedef verilemez


def test_playing_moves_every_page(qt, viewer):
    viewer.speed.setCurrentIndex(player.SPEEDS.index(25.0))
    viewer.button.click()
    assert until(lambda: viewer.player.position > 5.0, step=qt.processEvents) and viewer.button.text() == 'Duraklat'
    viewer.charts.zoom(0.0, 1.0)
    assert until(lambda: viewer.charts.window[0] > 1.0, step=qt.processEvents)                 # goruntu oynatilan yeri izler
    assert until(lambda: viewer.button.text() == 'Oynat', step=qt.processEvents)
    assert viewer.player.position == viewer.recording.duration                 # sonunda kendiliginden durur


def test_look_is_remembered_for_the_next_recording(qt, page, viewer):
    viewer.charts.tree.rows[('/thrust', 'data')].setCheckState(0, Qt.Checked)
    assert until(lambda: ready(viewer.charts), step=qt.processEvents)
    viewer.topics.close_pane('/imu/data')
    viewer.tabs.setCurrentIndex(1)
    page.close_viewer()
    again = recordings.RecordingsPage(page.saved(), page.folder)
    again.open(next(r for r in page.items if r.name[:4] == '2027'))
    assert until(lambda: again.viewer is not None, step=qt.processEvents)
    assert ('/thrust', 'data') in again.viewer.charts.tree.ticks() and SPEED in again.viewer.charts.tree.ticks()
    assert set(again.viewer.topics.panes) == {'/oak/rgb/compressed', '/odom'} and again.viewer.tabs.currentIndex() == 1
    again.leave()


def test_export_button_writes_files(qt, viewer, monkeypatch):
    shown = []
    monkeypatch.setattr(player.QDesktopServices, 'openUrl', lambda url: shown.append(url.toLocalFile()))
    viewer.writer.click()
    assert until(lambda: shown, 30, step=qt.processEvents) and viewer.writer.isEnabled()
    assert {'odom.csv', 'imu_data.csv', 'oak_rgb.mp4'} <= set(os.listdir(shown[0]))


def test_panel_button_records_and_the_recording_can_be_opened(qt, no_errors):
    """Gercek kaydedici sureciyle"""
    from sim_control.ros_topics import TopicMonitor
    source, panel = TopicMonitor(), app.Panel(SimulationConfig(), monitor=FakeMonitor())
    panel.show()
    source.NODE = 'boat'                      # sim_panel adli node'un topicleri sayilmaz
    page = panel.recordings
    try:
        source.advertise('/thrust', Float64)
        panel.record_button.click()
        assert page.recorder.running and until(page.recorder.path, step=qt.processEvents)

        def push():
            source.publish('/thrust', Float64(data=5.0))
            qt.processEvents()
            time.sleep(0.02)

        assert not until(lambda: False, 4.0, push)
        assert panel.record_button.isChecked() and '0:0' in panel.record_button.text()
        panel.record_button.click()
        assert until(lambda: not page.recorder.running, 15, qt.processEvents)
        page.refresh()
        assert 'Kayıt bitti' in page.state.text() and not panel.record_button.isChecked()
        assert page.items[0].topics['/thrust'][1] > 20
    finally:
        source.close()
        panel.close()


def test_recording_follows_the_simulation(qt, page, monkeypatch):
    began, stopped = [], []
    monkeypatch.setattr(page.recorder, 'start', lambda *a: began.append(a))
    monkeypatch.setattr(page.recorder, 'stop', lambda: stopped.append(1))
    page.start(along_simulation=True)
    page.follow(True)
    assert began and not stopped
    page.follow(False)
    page.follow(False)
    assert stopped == [1]
