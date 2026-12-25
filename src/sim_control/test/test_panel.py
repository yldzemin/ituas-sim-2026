"""Panel (ekransiz, Gazebo olmadan)"""
import os
import signal
import subprocess
import sys
import time

import pytest

os.environ['QT_QPA_PLATFORM'] = 'offscreen'
os.environ['GZ_PARTITION'] = f'ituas_test_{os.getpid()}'      # acik bir simulasyona karismasin
QtWidgets = pytest.importorskip('PyQt5.QtWidgets')
app = pytest.importorskip('sim_control.panel.app')

from conftest import SOURCES                                   # noqa: E402
from sim_control.catalog import CATALOG                        # noqa: E402
from sim_control.config import SimulationConfig                # noqa: E402

PACKAGE = os.path.join(SOURCES, 'sim_control')


@pytest.fixture(scope='module')
def panel():
    qt = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
    panel = app.Panel(SimulationConfig())
    yield panel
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


def test_ctrl_c_closes_cleanly(tmp_path):
    env = dict(os.environ, HOME=str(tmp_path), PYTHONPATH=PACKAGE + os.pathsep + os.environ.get('PYTHONPATH', ''))
    code = 'import sys; from sim_control.panel import app; print("hazir", flush=True); app.main()'
    p = subprocess.Popen([sys.executable, '-B', '-c', code], env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                         text=True)
    assert p.stdout.readline().strip() == 'hazir'
    time.sleep(2.0)
    p.send_signal(signal.SIGINT)
    out, _ = p.communicate(timeout=15)
    assert p.returncode == 0, out
