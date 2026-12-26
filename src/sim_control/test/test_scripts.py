"""Scripts sayfasi: dosyalarin bulunmasi, sozde terminal, konsol ve sayfa (ekransiz, Gazebo olmadan)"""
import os
import re
import shutil
import signal
import subprocess
import sys
import time

import pytest

pytest.importorskip('PyQt5.QtWidgets')

from conftest import until                                                                     # noqa: E402
from PyQt5.QtCore import QEvent, Qt                                                            # noqa: E402
from PyQt5.QtGui import QKeyEvent                                                              # noqa: E402
from sim_control import scripts                                                                # noqa: E402
from sim_control.panel.scripts import ScriptsPage                                              # noqa: E402
from sim_control.terminal import Screen, TerminalProcess                                       # noqa: E402


# ---------------------------------------------------------------- terminal ekrani
def shown(*chunks, rows=5, columns=20):
    screen = Screen(rows, columns)
    for chunk in chunks:
        screen.feed(chunk)
    return screen


@pytest.mark.parametrize('chunks, lines', (
    (('bir\r\niki',), ['bir', 'iki']),
    (('%10\r%20\r%100',), ['%100']),                           # yerinde yenilenen ilerleme satiri
    (('uzun satir\r\x1b[Kkisa',), ['kisa']),
    (('a\tb\x08c',), ['a       c']),
    (('ab\x1b', '[1', 'Dc'), ['ac']),                          # kod parca parca gelebilir
    (('1234567890' * 3,), ['12345678901234567890', '1234567890']),
    (('a\r\nb\r\nc\x1b[2A\x1b[1Gx',), ['x', 'b', 'c']),
    (('ana\x1b[?1049hnano\x1b[?1049l ekran',), ['ana ekran']),  # tam ekran programdan donus
    (('\x1b]0;baslik\x07metin',), ['metin']),
    (('a\r\nb\r\nc\r\n\x1b[2J\x1b[Hd',), ['d']),
))
def test_screen_shows_what_a_terminal_shows(chunks, lines):
    screen = shown(*chunks)
    text = [line.text.rstrip() for line in screen.lines[screen.top:]]
    while text and not text[-1]:
        text.pop()
    assert text == lines


def test_screen_colors_history_and_replies():
    screen = shown('\x1b[1;31mhata\x1b[0m tamam \x1b[38;2;1;2;3mx')
    (word, red), (_, plain), (_, exact) = screen.lines[0].runs()
    assert word == 'hata' and red.bold and red.color and plain == (None,) * 2 + (False,) * 5 and exact.color == '#010203'
    screen.feed('\r\n'.join(str(i) for i in range(6000)))
    assert len(screen.lines) < 1.2 * Screen.HISTORY and screen.dropped > 0 and screen.lines[-1].text == '5999'
    screen.feed('\x1b[6n')                                     # imlecin yerini soran programlar yanit bekler
    assert screen.reply == b'\x1b[5;5R'


# ---------------------------------------------------------------- calisan program
def run(code, *keys, stop=False):
    """(cikti, program); keys, program 'hazir' yazinca gonderilir"""
    process, output = TerminalProcess([sys.executable, '-u', '-c', code]), ''

    def finished():
        nonlocal output
        output += process.read()
        process.poll()
        return process.finished

    if keys or stop:
        until(lambda: finished() or 'hazir' in output)
        for key in keys:
            process.write(key)
        if stop:
            process.stop()
    assert until(finished)
    return output.replace('\r\n', '\n'), process


def test_program_sees_a_real_terminal():
    output, process = run('import sys, os; print(sys.stdin.isatty(), os.get_terminal_size()); print("hazir"); '
                          'print("gelen", input())', b'w\n')
    assert output.startswith('True os.terminal_size(columns=80, lines=24)') and 'gelen w' in output
    assert process.outcome() == (True, 'bitti')


@pytest.mark.parametrize('code, outcome', (
    ('raise SystemExit(3)', (False, 'hata ile bitti (kod 3)')),
    ('import os; os.abort()', (False, 'çöktü (SIGABRT)')),
))
def test_failures_are_named(code, outcome):
    assert run(code)[1].outcome() == outcome


@pytest.mark.parametrize('how', ({'stop': True}, {'keys': b'\x03'}), ids=['durdur', 'ctrl-c'])
def test_ctrl_c_lets_the_program_clean_up(how):
    code = '''
import subprocess, sys, time
subprocess.Popen([sys.executable, '-c', 'import signal, time; signal.signal(2, signal.SIG_IGN); time.sleep(60)'])
print('hazir')
try:
    time.sleep(60)
except KeyboardInterrupt:
    print('motorlar durdu')'''
    output, process = run(code, *([how['keys']] if 'keys' in how else []), stop='stop' in how)
    assert 'motorlar durdu' in output
    left = subprocess.run(['pgrep', '-s', str(process.process.pid)], capture_output=True, text=True).stdout
    assert not left                                            # Ctrl+C'yi dinlemeyen cocugu da kapanir


# ---------------------------------------------------------------- dosyalar
CPP = '''// Iki satirlik
// aciklama
#include <cstdio>
int main(int n, char** v) { std::printf("c++ %s\\n", n > 1 ? v[1] : "-"); return 4; }
'''


@pytest.fixture
def workspace(tmp_path):
    """install/ ve src/ klasorleri olan kucuk bir calisma alani"""
    home = tmp_path / 'src' / 'sim_files' / 'basic_scripts'
    home.mkdir(parents=True)
    (home.parent / 'package.xml').write_text('<package><name>sim_files</name></package>')
    (home / 'merhaba.py').write_text('#!/usr/bin/env python3\n"""Selam verir"""\nimport sys\nprint("selam", *sys.argv[1:])\n')
    (home / 'kabuk.sh').write_text('# Klasoru yazar\npwd\n')
    (home / 'hizli.cpp').write_text(CPP)
    (home / 'notlar.txt').write_text('listelenmez')
    program = tmp_path / 'install' / 'sim_files' / 'lib' / 'sim_files' / 'surucu'
    program.parent.mkdir(parents=True)
    program.write_text('#!/bin/sh\necho paket\n')
    program.chmod(0o755)
    built = tmp_path / 'build' / 'sim_files' / 'colcon_build.rc'
    built.parent.mkdir(parents=True)
    built.write_text('0\n')
    return scripts.Workspace(str(tmp_path / 'install' / 'sim_files'))


@pytest.fixture
def catalog(workspace):
    return scripts.ScriptCatalog(workspace)


def test_catalog_finds_and_describes_scripts(catalog):
    (title, folder, files), (_, _, programs) = catalog.groups()
    assert title == 'basic_scripts' and folder == catalog.home
    assert {s.name: s.about() for s in files} == {'merhaba.py': 'Selam verir', 'kabuk.sh': 'Klasoru yazar',
                                                 'hizli.cpp': 'Iki satirlik\naciklama'}
    assert [p.key for p in programs] == ['sim_files/surucu']


def test_new_script_starts_from_the_template(catalog):
    path = catalog.create('gorev')
    with open(path) as f:
        compile(f.read(), path, 'exec')
    assert os.path.basename(path) == 'gorev.py'
    for name in ('gorev.py', '../kacak', 'a b'):
        with pytest.raises(ValueError):
            catalog.create(name)


def test_commented_out_file_is_described_at_once(tmp_path):
    source = tmp_path / 'eski.py'
    source.write_text('# bir\n# iki\n\n' * 5000 + 'import os\n')
    # Ayri surecte: eslesme takilirsa testler de sonsuza kadar beklemesin
    code = 'import sys; from sim_control.scripts import PythonScript; print(PythonScript(sys.argv[1]).about()[:7])'
    done = subprocess.run([sys.executable, '-c', code, str(source)], capture_output=True, text=True, timeout=15,
                          env=dict(os.environ, PYTHONPATH=os.pathsep.join(sys.path)))
    assert done.stdout == 'bir\niki\n', done.stderr
    source.write_text("#!/usr/bin/env python3\n# yorum\n\n  # yorum\nr\'\'\'Asil\naciklama\'\'\'\n")
    assert scripts.PythonScript(source).about() == 'Asil\naciklama'


def test_unreadable_folder_does_not_hide_the_others(catalog, tmp_path):
    locked, gone = tmp_path / 'kilitli', tmp_path / 'silinmis'
    locked.mkdir()
    locked.chmod(0)
    try:
        if os.access(locked, os.R_OK):
            pytest.skip('root her klasoru okur')
        catalog.folders += [str(locked), str(gone)]
        titles = {title: len(files) for title, _, files in catalog.groups()}
    finally:
        locked.chmod(0o700)
    assert titles == {'basic_scripts': 3, 'kilitli (açılamıyor)': 0, 'silinmis (açılamıyor)': 0,
                      'Paketlerdeki programlar': 1}


def test_cpp_still_builds_after_the_package_moves(tmp_path, monkeypatch):
    source = tmp_path / 'a.cpp'
    source.write_text(CPP)
    for place in ('install', 'build'):        # colcon build ile colcon build --symlink-install
        shutil.copytree(scripts.TEMPLATES, tmp_path / place)
    for place in ('install', 'build'):
        monkeypatch.setattr(scripts, 'TEMPLATES', str(tmp_path / place))
        done = subprocess.run(scripts.CppScript(source).command(['x']), capture_output=True, text=True, timeout=60)
        assert done.returncode == 4 and 'c++ x' in done.stdout, done.stdout + done.stderr


@pytest.mark.parametrize('how', ('hata', 'ctrl-c'))
def test_new_script_always_stops_the_motors(catalog, how):
    rclpy = pytest.importorskip('rclpy')
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from std_msgs.msg import Float64
    path = catalog.create('gorev')
    with open(path) as f:
        text = f.read()
    head, tail = text.split("        if self.x is None:\n", 1)
    with open(path, 'w') as f:                # motorlar calisirken: bozuk bir satir ya da Durdur
        f.write(f'{head}        self.push(5, 5)\n        self.count = getattr(self, "count", 0) + 1\n'
                f'        1 / (self.count < 10 or {how != "hata"})\n        if self.x is None:\n{tail}')
    context = rclpy.context.Context()
    rclpy.init(context=context)
    node, executor = Node('gazebo', context=context), SingleThreadedExecutor(context=context)
    heard = {'left': [], 'right': []}
    for side, got in heard.items():
        node.create_subscription(Float64, f'/model/boat/joint/{side}_prop_joint/cmd_thrust',
                                 lambda m, got=got: got.append(m.data), 10)
    executor.add_node(node)

    def spin():
        executor.spin_once(timeout_sec=0.05)

    process = subprocess.Popen([sys.executable, path], stderr=subprocess.PIPE, text=True)
    try:
        assert until(lambda: all(5.0 in got for got in heard.values()), 20, spin)
        if how == 'ctrl-c':
            process.send_signal(signal.SIGINT)
        assert until(lambda: process.poll() is not None, 20, spin)
        assert until(lambda: all(got[-1] == 0.0 for got in heard.values()), 3, spin)
        assert process.returncode == (how == 'hata') and ('ZeroDivisionError' in process.stderr.read()) == (how == 'hata')
    finally:
        process.kill()
        process.communicate()
        node.destroy_node()
        rclpy.shutdown(context=context)


def test_cpp_packages_come_from_the_includes(tmp_path):
    source = tmp_path / 'a.cpp'
    source.write_text('#include <rclcpp/rclcpp.hpp>\n#include "std_msgs/msg/float64.hpp"\n#include <vector>\n'
                      '#include <Eigen/Dense>\n#include <boyle_paket_yok/x.hpp>\n')
    assert scripts.CppScript(source).packages() == ['rclcpp', 'std_msgs', 'Eigen']


def test_changed_package_is_rebuilt_before_running(workspace):
    program, = workspace.programs()
    assert program.command(['-v']) == [program.path, '-v']
    later = time.time() + 5
    os.utime(os.path.join(program.source, 'package.xml'), (later, later))
    assert 'colcon build' in ' '.join(program.command([]))


# ---------------------------------------------------------------- sayfa
@pytest.fixture
def page(qt, no_errors, catalog):
    page = ScriptsPage(catalog=catalog)
    page.resize(1000, 600)
    page.show()
    yield page
    page.stop_all()
    page.close()


def wait_for(qt, condition, seconds=30.0):
    return until(condition, seconds, lambda: (qt.processEvents(), time.sleep(0.005)))


def key(catalog, name):
    return os.path.join(catalog.home, name)


def output(page, name):
    return page.panes[name].toPlainText()


def test_running_with_arguments(qt, page, catalog):
    name = key(catalog, 'merhaba.py')
    page.list.select(name)
    assert page.about.text() == 'Selam verir'
    page.options.setText('"iki kelime" 3')
    page.options.textEdited.emit('"iki kelime" 3')
    page.run()
    assert wait_for(qt, lambda: '— bitti' in output(page, name))
    assert output(page, name).startswith('selam iki kelime 3')
    page.panes[name].again.click()                             # yeniden calistir: ayni argumanlar
    assert wait_for(qt, lambda: output(page, name).count('selam iki kelime 3') == 2)
    assert ScriptsPage(page.saved(), catalog).arguments == {name: '"iki kelime" 3'}


def test_cpp_file_is_built_and_run(qt, page, catalog):
    name = key(catalog, 'hizli.cpp')
    page.arguments[name] = 'arg'
    page.list.select(name)
    page.run()
    assert wait_for(qt, lambda: 'hata ile bitti (kod 4)' in output(page, name), 60)
    assert 'Derleniyor' in output(page, name) and 'c++ arg' in output(page, name)


def test_keys_reach_the_program_and_closing_stops_it(qt, page):
    page.line.setText('echo hazir; read -n1 a; echo; echo "tus:$a"; sleep 60')
    page.line.returnPressed.emit()
    (name, pane), = page.panes.items()
    assert wait_for(qt, lambda: 'hazir' in output(page, name)) and page.running() == [name]
    pane.keyPressEvent(QKeyEvent(QEvent.KeyPress, Qt.Key_W, Qt.NoModifier, 'w'))
    assert wait_for(qt, lambda: 'tus:w' in output(page, name))
    session = pane.process
    page.close_pane(name)
    assert not page.panes and wait_for(qt, lambda: not session.running)
    assert page.typed[0].startswith('echo hazir')


def test_detached_child_does_not_block_the_next_run(qt, page):
    # Cocuk kendi oturumuna gecer ve terminali acik tutar; gecmeden once kapansaydi panel onu da kapatirdi
    page.line.setText('setsid sleep 60 & sleep 0.5; echo "cocuk $!."')
    page.line.returnPressed.emit()
    (name, pane), = page.panes.items()
    children = []
    try:
        for count in (1, 2):
            assert wait_for(qt, lambda: output(page, name).count('— bitti') == count, 10)
            children = [int(n) for n in re.findall(r'cocuk (\d+)\.', output(page, name))]
            assert len(children) == count and not pane.busy
            os.kill(children[-1], 0)          # cocuk hala calisiyor, ona dokunulmadi
            page._show_states()
            assert not pane.again.isHidden()
            if count == 1:
                pane.again.click()
    finally:
        for child in children:
            os.kill(child, signal.SIGKILL)


def test_page_opens_with_an_unreadable_folder(qt, no_errors, workspace, tmp_path):
    locked = tmp_path / 'kilitli'
    locked.mkdir()
    locked.chmod(0)
    try:
        page = ScriptsPage(catalog=scripts.ScriptCatalog(workspace, [str(locked)]))
        assert len(page.list.rows) == 4
    finally:
        locked.chmod(0o700)


def test_script_that_cannot_start_is_reported(qt, page):
    page.line.setText('boyle_bir_komut_yok')
    page.line.returnPressed.emit()
    (name, pane), = page.panes.items()
    assert wait_for(qt, lambda: 'kod 127' in output(page, name))
    page._show_states()
    assert 'kod 127' in page.desk.docks[name].title.state.text()
