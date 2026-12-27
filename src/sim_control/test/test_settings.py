"""Ayar listesi, ayar dosyalari ve C++ tarafiyla uyum"""
import os
import re

import pytest

from conftest import SOURCES
from sim_control.catalog import CATALOG
from sim_control.config import SimulationConfig, presets

HEADER = os.path.join(SOURCES, 'water_physics', 'src', 'hydro', 'Settings.hh')


def cpp_settings():
    """Settings.hh -> {anahtar: varsayilan}, {anahtar: (alt, ust)}"""
    with open(HEADER, encoding='utf-8') as f:
        text = f.read()
    fields = {}
    for body, name in re.findall(r'struct \w+\s*\{(.*?)\n\s*\}\s*(\w+);', text, re.S):
        for kind, field, value in re.findall(r'(double|bool)\s+(\w+)\{([^}]*)\}', body):
            fields[f'{name}.{field}'] = value == 'true' if kind == 'bool' else float(value)
    limits = {m: (float(a), float(b)) for m, a, b in re.findall(r'lim\(([\w.]+), ([-\d.e]+), ([-\d.e]+)\)', text)}
    keys = dict(re.findall(r'f\("([\w.]+)", s\.([\w.]+)\);', text))
    return {k: fields[m] for k, m in keys.items()}, {k: limits[m] for k, m in keys.items() if m in limits}


@pytest.mark.skipif(not os.path.exists(HEADER), reason='water_physics kaynagi yok')
def test_physics_settings_match_cpp():
    defaults, limits = cpp_settings()
    ours = {k: CATALOG[k].default for k in CATALOG.keys('physics')}
    assert ours == defaults
    # C++ tarafi sinirlarsa panel ile simulasyon farkli deger gosterir
    for key, (low, high) in limits.items():
        assert low <= CATALOG[key].low and CATALOG[key].high <= high, key


def test_defaults_are_valid():
    for p in CATALOG:
        assert p.parse(p.default) == p.default, p.key
        if not isinstance(p.default, (bool, str)):
            assert p.low < p.high and p.step > 0, p.key


def test_parse():
    c = SimulationConfig()
    c.update_from_text('waves.height=0.3, world.course=evet force.lift=0 world.environment=acik_su')
    assert (c['waves.height'], c['world.course'], c['force.lift'], c['world.environment']) == (0.3, True, False, 'acik_su')
    assert c.changed() == {'waves.height': 0.3, 'world.course': True, 'force.lift': False,
                           'world.environment': 'acik_su'}


@pytest.mark.parametrize('text', ['waves.height=abc', 'waves.height=99', 'waves.height=nan', 'yok=1', 'waves.height',
                                  'world.environment=deniz', 'force.lift=belki'])
def test_bad_values_are_refused(text):
    with pytest.raises(ValueError):
        SimulationConfig().update_from_text(text)


def test_presets():
    assert len(presets()) >= 9
    for name, note in presets().items():
        assert note and 'okunamadı' not in note, name
        SimulationConfig.load(name)


def test_only_one_course_at_a_time():
    c = SimulationConfig({'world.course': True, 'world.course_norway': True})
    assert c['world.course_norway'] and not c['world.course']
    c['world.course_egypt'] = 'evet'
    assert c.changed() == {'world.course_egypt': True}
    c['world.course'] = False
    assert c['world.course_egypt']


def test_preset_with_a_course_keeps_the_chosen_course():
    mine = SimulationConfig({'world.course_norway': True, 'world.norway_task': '3.1'})
    new = mine.with_preset('yaris_gunu')
    assert (new['world.course_norway'], new['world.norway_task'], new['world.course']) == (True, '3.1', False)
    assert new['wind.speed'] == 4.0
    assert not mine.with_preset('sakin')['world.course_norway']      # parkursuz hazir ayar
    assert SimulationConfig().with_preset('yaris_gunu')['world.course']


def test_save_and_load(tmp_path):
    a = SimulationConfig({'wind.speed': 7.5, 'world.boat': 'boat_2025', 'camera.drops.count': 12, 'waves.enabled': False})
    path = str(tmp_path / 'x' / 'ayar.yaml')
    a.save(path, 'deneme: açıklama')
    assert SimulationConfig.load(path).values == a.values


def test_preset_keeps_the_boat():
    mine = SimulationConfig({'payload.mass': 15.0, 'world.window': False, 'force.wind_scale': 1.4, 'waves.height': 0.6})
    new = mine.with_preset('sisli')
    assert (new['payload.mass'], new['world.window'], new['force.wind_scale']) == (15.0, False, 1.4)
    assert new['waves.height'] == 0.0 and new['weather.fog.enabled']


@pytest.mark.parametrize('text', ['a: b: c', '- 1', 'ayarlar: 5', 'ayarlar:\n  yok.boyle: 1', '\x00'])
def test_broken_files_give_value_error(tmp_path, text):
    path = tmp_path / 'bozuk.yaml'
    path.write_text(text)
    with pytest.raises(ValueError):
        SimulationConfig.load(str(path))
