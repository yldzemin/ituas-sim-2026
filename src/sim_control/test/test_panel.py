"""Panel penceresi: menu, ayarlar, duzenin saklanmasi ve kapanis (ekransiz, Gazebo olmadan)"""
import json
import os
import signal
import subprocess
import sys
import time

import pytest

pytest.importorskip('PyQt5.QtWidgets')
app = pytest.importorskip('sim_control.panel.app')

from conftest import SOURCES                                                                   # noqa: E402
from sim_control.catalog import CATALOG                                                        # noqa: E402
from sim_control.config import SimulationConfig                                                # noqa: E402
from sim_control.panel import memory                                                           # noqa: E402

PACKAGE = os.path.join(SOURCES, 'sim_control')


@pytest.fixture(scope='module')
def panel(qt):
    panel = app.Panel(SimulationConfig())
    yield panel
    panel._leave()
    panel.deleteLater()
    qt.processEvents()


def test_every_setting_can_be_changed_in_the_panel(panel):
    reachable = set(panel.boxes) | {k for box in panel.boxes.values() for k in box.editors}
    assert {p.key for p in CATALOG} <= reachable


def test_ticks_and_numbers_reach_the_config(panel):
    panel.apply(SimulationConfig())
    panel.boxes['camera.drops.enabled'].setChecked(True)
    panel.boxes['waves.height'].editors['waves.height'].spin.setValue(0.42)
    assert panel.config.changed() == {'camera.drops.enabled': True, 'waves.height': 0.42}
    panel.apply(SimulationConfig({'wind.speed': 9.0, 'force.lift': False}))
    assert panel.boxes['wind.speed'].editors['wind.speed'].spin.value() == 9.0
    assert not panel.boxes['force.lift'].isChecked() and not panel.boxes['camera.drops.enabled'].isChecked()


def test_emergency_stop_button_follows_the_setting(panel):
    panel.kill_button.click()
    assert panel.config['fault.stop'] is True and panel.pending['fault.stop'] is True
    assert not panel.notice.isHidden() and 'Acil' in panel.notice.text()
    panel._changed('fault.stop', False)
    assert not panel.kill_button.isChecked() and panel.notice.isHidden()


def test_courses_have_three_headings_and_one_tick(panel):
    page = next(p for p in panel.pages if p.section.title == 'Parkurlar')
    assert [box.title() for box in page.boxes] == ['Mısır', 'Norveç', 'TEKNOFEST']
    panel.apply(SimulationConfig({'world.course': True}))
    for box in page.boxes:
        box.setChecked(True)
        assert [b for b in page.boxes if b.isChecked()] == [box]
        assert [b for b in page.boxes if panel.config[b.group.switch]] == [box]
        assert all(e.isEnabled() == (b is box) for b in page.boxes for e in b.editors.values())
    box.setChecked(False)
    assert not any(b.isChecked() for b in page.boxes)
    panel.apply(SimulationConfig())


def test_sim_menu_folds_and_pages_open(panel):
    menu, sim = panel.menu, panel.menu.topLevelItem(0)
    assert [menu.topLevelItem(i).text(0) for i in range(menu.topLevelItemCount())] == [
        '▾  Sim', 'Scripts', 'Topicler', '3B görünüm', 'Hakem', 'Kayıtlar']
    assert sim.childCount() == len(CATALOG.sections)
    menu.itemClicked.emit(sim, 0)
    assert not sim.isExpanded() and sim.text(0) == '▸  Sim' and panel.stack.currentWidget() in panel.pages
    for page in (panel.scripts, panel.topics, panel.scene, panel.judge, panel.recordings):
        menu.go(page)
        assert panel.stack.currentWidget() is page and panel.side.isHidden()
    panel.search.setText('sağanak')           # ayar aramasi ayarlara goturur, menuyu acar
    assert panel.stack.currentWidget().section.title == 'Rüzgâr' and sim.isExpanded() and not panel.side.isHidden()
    panel.search.clear()


@pytest.mark.parametrize('text', ('', '{', '[]', '{"topics": {"panes": 5}, "scene": {"eye": ["x"]}, "scripts": "x", "recordings": 3}'))
def test_damaged_layout_file_does_not_stop_the_panel(qt, no_errors, text):
    os.makedirs(memory.FOLDER, exist_ok=True)
    with open(memory.PATH, 'w') as f:
        f.write(text)
    panel = app.Panel(SimulationConfig())
    assert panel.topics.panes and panel.scene.on
    panel.close()
    with open(memory.PATH) as f:
        assert set(json.load(f)) == {'scripts', 'topics', 'scene', 'recordings'}


@pytest.fixture
def env(tmp_path):
    return dict(os.environ, HOME=str(tmp_path), PYTHONPATH=PACKAGE + os.pathsep + os.environ.get('PYTHONPATH', ''))


def test_ctrl_c_waits_for_the_lock_the_panel_holds(env):
    """Sinyal, arayuz topic kilidini tutarken gelir; ikinci bir Ctrl+C de kapanisi bozmamali"""
    code = '''
import os, signal, time
from PyQt5.QtCore import QTimer
from sim_control.panel import app
show = app.Panel.show
def start(p):
    show(p)
    p.menu.go(p.scene)
    def busy():
        with p.monitor.lock:
            time.sleep(1.0)                   # dinleyen is parcacigi da kilide takilsin
            for _ in range(2):
                os.kill(os.getpid(), signal.SIGINT)
                sum(range(1000))
    QTimer.singleShot(1000, busy)
app.Panel.show = start
app.main()'''
    done = subprocess.run([sys.executable, '-B', '-c', code], env=env, stdout=subprocess.PIPE,
                          stderr=subprocess.STDOUT, text=True, timeout=30)
    assert done.returncode == 0 and 'Error' not in done.stdout, done.stdout


def test_ctrl_c_closes_cleanly(env):
    # 3B gorunum acik, bir komut calisirken: ROS'u dinleyen is parcacigi, ekran karti ve komut da kapanmali
    sleep = f'sleep 61.{os.getpid()}'         # ayni anda calisan baska bir test bununkini gormesin
    code = '''
from sim_control.panel import app
show = app.Panel.show
def start(p):
    show(p)
    p.menu.go(p.scene)
    p.scripts.line.setText('SLEEP')
    p.scripts._run_line()
app.Panel.show = start
print("hazir", flush=True)
app.main()'''.replace('SLEEP', sleep)
    p = subprocess.Popen([sys.executable, '-B', '-c', code], env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                         text=True)
    assert p.stdout.readline().strip() == 'hazir'
    time.sleep(3.0)
    assert subprocess.run(['pgrep', '-f', sleep], capture_output=True).stdout
    p.send_signal(signal.SIGINT)
    out, _ = p.communicate(timeout=20)
    assert p.returncode == 0 and 'Error' not in out, out
    assert not subprocess.run(['pgrep', '-xf', sleep], capture_output=True).stdout
