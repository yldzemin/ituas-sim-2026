"""Toplu deneme ve ornek otonominin karar kismi (Gazebo olmadan)"""
import importlib.util
import json
import math
import os
from types import SimpleNamespace

import numpy as np
import pytest

from conftest import SOURCES
from sim_control import batch

SCRIPT = os.path.join(SOURCES, 'sim_files', 'basic_scripts', 'otonom.py')


def options(**changes):
    return SimpleNamespace(**{'config': '', 'set': '', 'speed': 2.0, **changes})


def test_every_attempt_has_its_own_seed():
    a, b = batch.settings(options(), 3), batch.settings(options(), 4)
    assert a['world.course'] and not a['world.window'] and a['world.speed'] == 2.0
    assert (a['world.course_seed'], a['world.sensor_seed'], a['waves.seed']) == (3, 3, 3)
    assert a.values != b.values and a.values == batch.settings(options(), 3).values
    assert batch.settings(options(), 0)['waves.seed'] == 1                     # 0: 2025 yerlesimi; dalganin tohumu en az 1


def test_given_settings_win():
    config = batch.settings(options(set='world.course_norway=true world.norway_task=2 world.course_seed=9'), 1)
    assert config['world.course_norway'] and not config['world.course'] and config['world.course_seed'] == 9


def test_summary_counts_only_open_tables():
    def row(points, hits, second):
        tables = [{'name': 'Parkur 1', 'points': 50.0, 'most': 55.0, 'counts': True},
                  {'name': 'Parkur 2', 'points': 80.0, 'most': 100.0, 'counts': second}]
        return {'points': points, 'most': 155.0, 'hits': hits, 'upset': False, 'tables': tables}
    text = batch.summary([row(130.0, 0, True), row(50.0, 2, False)])
    assert '2 deneme, ortalama 90.0' in text and 'Çarpmasız: 1, devrilen: 0' in text
    assert 'Parkur 1: 50.0 / 55' in text and 'Parkur 2: 40.0 / 100' in text


def test_broken_attempt_is_reported(tmp_path, monkeypatch):
    """Deneme sureci sonuc yazamadan kapanirsa oteki denemeler surer"""
    class Dead:
        def __init__(self, *_, **__):
            pass

        def wait(self):
            pass
    monkeypatch.setattr(batch.subprocess, 'Popen', Dead)
    args = options(folder=str(tmp_path), domain=120, limit=10.0, script='a.py')
    row = batch.launch(args, 7, 0, [])
    assert row['seed'] == 7 and row['result'] == 'Çalışmadı' and batch.summary([row])
    (tmp_path / '0007' / batch.RESULT).write_text(json.dumps({'points': 5.0}))
    assert batch.launch(args, 7, 0, [])['points'] == 5.0


# ---------------------------------------------------------------- otonom.py
@pytest.fixture(scope='module')
def otonom():
    pytest.importorskip('cv2')
    pytest.importorskip('scipy')
    spec = importlib.util.spec_from_file_location('otonom', SCRIPT)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def ring(x, y, radius, count=12):
    a = np.linspace(0, math.tau, count, endpoint=False)
    return np.column_stack((x + radius * np.cos(a), y + radius * np.sin(a)))


def seen(module, *buoys):
    """Uc kez gorulmus samandiralar: (x, y, renk)"""
    out = module.BuoyMap()
    for _ in range(3):
        for buoy, (_, _, color) in zip(sorted(out.update(np.concatenate([ring(x, y, 0.15) for x, y, _ in buoys])),
                                              key=lambda b: tuple(b.at)), sorted(buoys)):
            buoy.votes[color] = buoy.votes.get(color, 0) + 1
    return out


def pilot(module, buoys, at=(0.0, 0.0), yaw=0.0):
    self = SimpleNamespace(map=seen(module, *buoys), at=np.array(at), yaw=yaw, chosen=None)
    for name in ('GATE', 'SIDE', 'NEAR'):
        setattr(self, name, getattr(module.Pilot, name))
    return self


def test_buoys_are_told_from_the_shore(otonom):
    found = otonom.BuoyMap()
    wall = np.column_stack((np.full(60, 12.0), np.linspace(-6, 6, 60)))
    for _ in range(3):
        found.update(np.concatenate((ring(5, 2, 0.15), ring(5, -3, 0.32), wall)))
    assert len(found.buoys) == 2 and all(b.seen == 3 for b in found.buoys)
    assert np.allclose(sorted(b.at[1] for b in found.buoys), (-3, 2), atol=0.2)
    assert len(found.shore) and np.all(found.shore[:, 0] > 11.0)


def test_pilot_aims_between_the_next_buoys(otonom):
    gates = [(6, 5, 'turuncu'), (6, -4, 'turuncu'), (11, 6, 'turuncu'), (11, -3, 'turuncu'), (6, 0, 'sari')]
    goal = otonom.Pilot.gate(pilot(otonom, gates), np.array([60.0, 0.0]))
    assert np.allclose(goal, (6.0, 0.5), atol=0.2)
    assert np.allclose(otonom.Pilot.gate(pilot(otonom, gates[:1]), np.array([60.0, 0.0])), (60.0, 0.0))       # kapi yok


def test_pilot_sees_what_blocks_the_way(otonom):
    self = pilot(otonom, [(5, 0.3, 'sari')])
    assert otonom.Pilot.clear(self, 0.0, 9.0) == pytest.approx(5.0, abs=0.3)
    assert otonom.Pilot.clear(self, math.radians(30), 9.0) == 9.0
    self.chosen = self.map.buoys[0]                            # degilecek hedef engel sayilmaz
    assert otonom.Pilot.clear(self, 0.0, 9.0) == 9.0


def test_pilot_looks_around_for_the_target(otonom):
    """Hedef gorunmeden gorev bitmez: iki yana bakilir, ilerlenir; bir yone donulemezse arama takilmaz"""
    clock = [0.0]
    self = pilot(otonom, [(5, 0.3, 'sari')], yaw=1.0)            # burun rotadan sapmis: arama yine rotaya gore
    for name in ('SEARCH', 'LOOK'):
        setattr(self, name, getattr(otonom.Pilot, name))
    self.target, self.search, self.facing, self.began, self.settled = 'kirmizi', None, None, None, None
    self.now, self.get_logger = lambda: clock[0], lambda: SimpleNamespace(info=lambda *_: None)
    self.looked = lambda heading: otonom.Pilot.looked(self, heading)
    self.seek = lambda *ends: otonom.Pilot.seek(self, *ends)
    places, looks, far = [np.array([-20.0, 0.0]), np.zeros(2)], [], 0.0
    while clock[0] < 200.0:
        self.facing = None
        goal = otonom.Pilot.finish(self, places)
        if goal is None:
            break
        if self.facing is None:
            self.at = goal                                     # oraya vardi
        else:
            if not looks or looks[-1] != self.facing:
                looks.append(self.facing)
            if abs(self.facing) < 1.0:                         # 90 dereceye donemiyor
                self.yaw = self.facing
        far = max(far, self.at[0])
        clock[0] += 0.1
    assert goal is None and clock[0] < 60.0 and far == pytest.approx(14.0)
    assert np.allclose(np.degrees(looks), (45, -45, 45, -45, 45, 90, -45, -90))
    self.map, self.search = seen(otonom, (5, 9, 'kirmizi')), None
    assert np.allclose(otonom.Pilot.finish(self, places), (5, 9), atol=0.2) and self.search is None     # gorununce ona gider
