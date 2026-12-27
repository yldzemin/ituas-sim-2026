"""Simulasyon surecini baslatma ve kapatma (Gazebo yerine kucuk bir betikle)"""
import os
import subprocess
import sys
import time

import pytest

from sim_control import launcher
from sim_control.config import SimulationConfig

# Gazebo gibi: sinyalleri dinlemeyen bir cocugu kendi surec grubunda acar
STUBBORN = '''
import os, signal, subprocess, sys, time
subprocess.Popen([sys.executable, '-c', 'import signal,time; signal.signal(2, signal.SIG_IGN); time.sleep(60)'],
                 process_group=0)
{}
print('hazir', flush=True)
time.sleep(60)
'''


def alive(sid):
    return subprocess.run(['pgrep', '-s', str(sid)], capture_output=True, text=True).stdout.split()


@pytest.mark.parametrize('extra', ['', 'signal.signal(2, signal.SIG_IGN)'], ids=['kapanan', 'inatci'])
def test_nothing_is_left_behind(tmp_path, monkeypatch, extra):
    monkeypatch.setattr(launcher, 'LAST_CONFIG', str(tmp_path / 'a.yaml'))
    monkeypatch.setattr(launcher, 'LOG', str(tmp_path / 'a.log'))
    monkeypatch.setattr(launcher.SimulationProcess, 'PATIENCE', 1.0)
    monkeypatch.setattr(launcher.SimulationProcess, 'COMMAND', (sys.executable, '-c', STUBBORN.format(extra)))
    simulation = launcher.SimulationProcess()
    (tmp_path / 'a.log').write_text('onceki')
    simulation.start(SimulationConfig())
    end = time.monotonic() + 10
    while 'hazir' not in simulation.log_tail() and time.monotonic() < end:
        time.sleep(0.05)
    sid = simulation.process.pid
    assert simulation.running and len(alive(sid)) == 2 and os.path.exists(launcher.LAST_CONFIG)
    assert [p.read_text() for p in (tmp_path / 'gunlukler').iterdir()] == ['onceki']
    simulation.stop()
    simulation.wait()
    time.sleep(0.2)
    assert not simulation.running and not simulation.failed and alive(sid) == []
