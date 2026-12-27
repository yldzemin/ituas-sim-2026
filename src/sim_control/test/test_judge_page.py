"""Hakem sayfasi, haritasi ve kayit sekmesi (ekransiz, Gazebo olmadan)"""
import math
import os

import numpy as np
import pytest

pytest.importorskip('rclpy')
pytest.importorskip('rosbag2_py')
pytest.importorskip('PyQt5.QtWidgets')
pytest.importorskip('ros_gz_interfaces')

from conftest import SOURCES, FakeMonitor, until, write_log                                    # noqa: E402
from nav_msgs.msg import Odometry                                                              # noqa: E402
from PyQt5.QtCore import QEvent, QPoint, QPointF, Qt                                           # noqa: E402
from PyQt5.QtGui import QMouseEvent, QWheelEvent                                               # noqa: E402
from PyQt5.QtWidgets import QMessageBox                                                        # noqa: E402
from ros_gz_interfaces.msg import Contact, Contacts                                            # noqa: E402
from sensor_msgs.msg import JointState                                                         # noqa: E402
from sim_control.config import SimulationConfig                                                # noqa: E402
from sim_control.launcher import SETTINGS                                                      # noqa: E402
from sim_control.panel import judge, player                                                    # noqa: E402
from sim_control.recording import Recording                                                    # noqa: E402
from sim_control.rules import referee                                                          # noqa: E402

FILES = os.path.join(SOURCES, 'sim_files')
WORLDS = os.path.join(FILES, 'worlds')
COURSES = [{'course': True}] + [{'course_norway': True, 'norway_task': t} for t in ('1', '2', '3.1', '3.2', '4.1', '4.2')] + [
    {'course_egypt': True, 'egypt_task': t} for t in ('9.2', '9.3', '9.4', '9.5')]
pytestmark = pytest.mark.skipif(not os.path.isdir(WORLDS), reason='sim_files kaynagi yok')


def config(**world):
    return SimulationConfig({f'world.{key}': value for key, value in world.items()})


def odometry(t, x, y, yaw):
    message = Odometry()
    message.header.stamp.sec, message.header.stamp.nanosec = int(t), int(t % 1 * 1e9)
    message.pose.pose.position.x, message.pose.pose.position.y = x, y
    message.pose.pose.orientation.z, message.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    return message


def voyage(touching=True):
    """TEKNOFEST'in ilk uc kapisindan gecis: (an, topic, mesaj). 1. kapidan sonra bir samandiraya degilir"""
    ref, log, t = referee(config(course=True), WORLDS), [], 0.0
    x, y = ref.course.start.x, ref.course.start.y
    log.append((t, '/raw/odom', odometry(t, x, y, 0.0)))
    log.append((t + 0.05, '/joint_states', JointState(name=['left_prop_joint'], velocity=[90.0])))
    for number, gate in enumerate(ref.judge.gates[:4]):
        away = math.atan2(gate.center[1] - y, gate.center[0] - x)
        for k in range(int(math.dist(gate.center, (x, y)) / 0.2)):
            t, x, y = t + 0.1, x + 0.2 * math.cos(away), y + 0.2 * math.sin(away)
            log.append((t, '/raw/odom', odometry(t, x, y, away)))
            if touching:
                contacts = Contacts(contacts=[Contact()] if number == 1 and 3 < k < 8 else [])
                contacts.header.stamp = log[-1][-1].header.stamp
                for contact in contacts.contacts:
                    contact.collision2.name = 'samandira_06_turuncu'
                log.append((t + 0.01, '/raw/contacts', contacts))
    return log


def result(judged):
    """Bir denemenin ekrana yazilan her seyi"""
    return ([(t.title, l.label, l.value, l.points) for t in judged.tables() for l in t.lines],
            [(round(e.time, 3), e.kind, e.text) for e in judged.events])


@pytest.fixture
def simulation(monkeypatch, tmp_path):
    """simulation(course=True) o ayarlarla bir simulasyon aciyormus gibi yapar, simulation() kapatir"""
    path = [None]
    monkeypatch.setattr(judge, 'current_settings', lambda: path[0])

    def run(**world):
        path[0] = str(tmp_path / f'{len(list(tmp_path.iterdir()))}.yaml') if world else None
        if world:
            config(**world).save(path[0])
    return run


class Link:
    """GazeboLink yerine: Gazebo'nun yaniti. None: dunya yok"""
    answer = 'data: true'

    def reset_command(self):
        return self.answer and ['echo', self.answer]


@pytest.fixture
def page(qt, no_errors):
    page = judge.JudgePage(FakeMonitor(), Link(), WORLDS)
    page.resize(1100, 760)
    page.show()
    yield page
    page.leave()
    page.close()


def play(qt, page, log):
    for _, name, message in log:
        page.monitor.say(name, message)
    assert until(lambda: not any(r.waiting for r in page.readers), step=qt.processEvents)
    page.view.refresh()


def column(tree, number):
    def rows(item):
        for i in range(item.childCount()):
            yield item.child(i).text(number)
            yield from rows(item.child(i))
    return list(rows(tree.invisibleRootItem()))


# ---------------------------------------------------------------- harita
@pytest.mark.parametrize('course', COURSES, ids=lambda c: next((v for v in c.values() if v is not True), 'teknofest'))
def test_map_fits_every_course(qt, no_errors, course):
    view = judge.JudgeView()
    view.set_referee(referee(config(**course), WORLDS))
    view.resize(1000, 700)
    view.show()
    qt.processEvents()
    m = view.map
    places = [b[:2] for b in m.buoys] + [corner for ring, _ in m.solids for corner in ring]
    assert places and (m.goal is not None) == (view.judge.goal is not None)
    for x, y in (m._screen(*p) for p in places):
        assert 0 < x < m.width() and 0 < y < m.height() - m.FOOT
    here = QPointF(*m._screen(*(m.buoys[0][:2] if m.buoys else np.mean(m.solids[0][0], axis=0))))
    m.mouseMoveEvent(QMouseEvent(QEvent.MouseMove, here, Qt.NoButton, Qt.NoButton, Qt.NoModifier))
    assert any(word in m._caption() for word in ('şamandıra', 'levhası', 'gemi'))
    qt.processEvents()                        # cizimdeki hatalari no_errors yakalar
    view.close()


def test_map_shows_the_gps_points(qt, page, simulation):
    simulation(course=True)
    page.follow()
    qt.processEvents()
    m = page.view.map
    assert [name for *_, name in m.points] == ['GN1', 'GN2', 'GN3', 'GN4', 'GN5']
    x, y, _ = m.points[0]
    m.mouse = m._world(x, y) + QPointF(0, 15)                  # samandiradan uzak, noktanin yaninda
    text = m._caption()
    lat, lon = (float(text.split(word)[1].split(',')[0]) for word in ('enlem ', 'boylam '))
    assert lat == pytest.approx(41.1018, abs=2e-4) and lon == pytest.approx(29.03136, abs=2e-4)


def test_map_zooms_around_the_mouse_and_slides(qt, page, simulation):
    simulation(course=True)
    page.follow()
    qt.processEvents()
    m, at = page.view.map, QPointF(200, 80)
    kept, whole = m._under(at), m._scale()
    m.wheelEvent(QWheelEvent(at, at, QPoint(), QPoint(0, 360), Qt.NoButton, Qt.NoModifier, Qt.NoScrollPhase, False))
    assert m._scale() == pytest.approx(1.2 ** 3 * whole) and m._under(at) == pytest.approx(kept)
    for kind, x in ((QEvent.MouseButtonPress, 200), (QEvent.MouseMove, 260)):
        event = QMouseEvent(kind, QPointF(x, 80), Qt.LeftButton, Qt.LeftButton, Qt.NoModifier)
        (m.mousePressEvent if kind == QEvent.MouseButtonPress else m.mouseMoveEvent)(event)
    assert m._under(QPointF(260, 80)) == pytest.approx(kept)
    m.mouseDoubleClickEvent(None)
    assert m._scale() == pytest.approx(whole) and m._under(at) == pytest.approx(kept)


# ---------------------------------------------------------------- canli
def test_page_judges_the_running_simulation(qt, page, simulation):
    page.follow()
    assert page.layers.currentWidget() is page.hint and not page.readers
    simulation(course=True)
    page.follow()
    assert page.layers.currentWidget() is page.view and 'motorlar dönünce' in page.view.state.text()
    log = voyage()
    play(qt, page, log)
    assert page.view.total.text().endswith('/ 255') and 'sürüyor' in page.view.state.text()
    assert column(page.view.events, 2)[:3] == ['Süre başladı', 'Parkur 1, 1. kapı geçildi', 'Çarpma: turuncu şamandıra 6']
    assert column(page.view.events, 1)[:3] == ['·', '✓', '✗']
    rows = dict(zip(column(page.view.score, 0), zip(column(page.view.score, 1), column(page.view.score, 2))))
    assert rows['Hareket'] == ('evet', '2 / 2') and rows['Hedefe temas'] == ('kırmızı', '0 / 100')
    assert page.view.notice.isHidden()

    play(qt, page, log)                       # dunya basa alindi
    assert page.view.attempts.count() == 2 and page.view.attempts.currentText() == '2. deneme'
    assert result(page.view.referee.attempts[0]) == result(page.view.referee.attempts[1])
    page.view.attempts.setCurrentIndex(0)
    page.view._choose(0)
    assert 'Yarıda kaldı' in page.view.state.text()
    play(qt, page, log)
    assert page.view.attempts.count() == 3 and page.view.judge is page.view.referee.attempts[0]    # secilen kalir

    page.view.attempts.setCurrentIndex(2)
    simulation()
    page.follow()
    assert not page.readers and 'simülasyon kapandı' in page.view.state.text() and page.view.isVisible()
    simulation(window=False)                  # parkursuz
    page.follow()
    assert page.layers.currentWidget() is page.hint and 'parkur yok' in page.hint.text() and not page.readers


def test_hidden_page_keeps_counting(qt, page, simulation):
    page.hide()
    simulation(course=True)
    page.follow()
    for _, name, message in voyage():
        page.monitor.say(name, message)
    assert until(lambda: len(page.view.referee.judge.done) >= 3, step=qt.processEvents)
    page.show()
    assert len(column(page.view.events, 2)) == len(page.view.referee.judge.events)


def test_missing_contacts_are_told(qt, page, simulation):
    simulation(course=True)
    page.follow()
    play(qt, page, voyage(touching=False))
    assert 'çarpmalar sayılamıyor' in page.view.notice.text() and page.view.notice.isVisible()
    assert 'bilinmiyor' in column(page.view.score, 1) and '– / 16' in column(page.view.score, 2)


def test_new_attempt_button_resets_the_world(qt, page, simulation, monkeypatch):
    told = []
    monkeypatch.setattr(QMessageBox, 'warning', lambda *a: told.append(a[-1]))
    simulation(course=True)
    page.follow()
    for answer, problems in (('data: true', 0), ('Service call timed out', 1), (None, 2)):
        page.link.answer = answer
        page.again.click()
        assert page.again.isEnabled() == (answer is None)      # yanit gelene kadar ikinci kez basilamaz
        assert until(page.again.isEnabled, step=qt.processEvents)
        assert len(told) == problems
    assert 'Gazebo yanıt vermedi' in told[0]


# ---------------------------------------------------------------- kayit
@pytest.fixture
def viewer(qt, no_errors, monkeypatch, tmp_path, request):
    """param: kayittaki ayarlar"""
    monkeypatch.setattr(judge, 'get_package_share_directory', lambda _: FILES)
    path = write_log(tmp_path / 'kayit', voyage())
    config(**request.param).save(os.path.join(path, SETTINGS))
    recording = Recording(path)
    list(recording.load())
    viewer = player.LogViewer(recording, 'deneme')
    viewer.resize(1100, 760)
    viewer.show()
    yield viewer
    viewer.leave()
    viewer.close()


@pytest.mark.parametrize('viewer', [{'course': True}], indirect=True)
def test_recording_is_judged_like_the_live_run(qt, viewer):
    tab = viewer.judge
    assert viewer.tabs.tabText(viewer.tabs.count() - 1) == 'Hakem'
    viewer.tabs.setCurrentWidget(tab)
    assert until(lambda: tab.work is None, step=qt.processEvents)
    live = referee(config(course=True), WORLDS)
    for at, name, message in voyage():
        live.feed(at, name, message)
    assert result(tab.judge) == result(live.judge) and len(live.judge.done) >= 3 and len(live.judge.hits) == 1
    assert 'kayıt bitti' in tab.state.text() and tab.notice.isHidden()

    row = next(i for i, e in enumerate(tab.judge.events) if e.kind == 'bad')
    tab.events.setCurrentItem(tab.events.topLevelItem(row))
    tab.events.itemClicked.emit(tab.events.topLevelItem(row), 0)
    event = tab.judge.events[row]
    assert viewer.player.position == pytest.approx(event.at) and tab.map.moment == viewer.player.position
    qt.processEvents()
    tab.map.grab()                            # teknenin o andaki yeri cizerken bulunur
    assert math.dist(tab.map.boat[:2], (event.x, event.y)) < 0.5


@pytest.mark.parametrize('viewer', [{'window': False}], indirect=True)
def test_recording_without_a_course_has_no_judge(viewer):
    assert viewer.judge is None and 'Hakem' not in [viewer.tabs.tabText(i) for i in range(viewer.tabs.count())]
