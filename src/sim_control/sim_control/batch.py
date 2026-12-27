"""Ayni gorevi penceresiz, art arda dener ve hakemin puanlarini toplar: ros2 run sim_control batch script.py

Her denemenin yerlesimi (TEKNOFEST), dalgasi ve sensor gurultusu kendi tohumundan gelir; ayni tohum ayni denemeyi verir.
Denemeler ayri ROS ve Gazebo aglarinda calisir: acik bir panelle ya da birbirleriyle karismazlar.
"""
import argparse
import csv
import json
import os
import signal
import statistics
import subprocess
import sys
import time
from concurrent.futures import ThreadPoolExecutor

FIELDS = 'seed', 'points', 'most', 'time', 'hits', 'upset', 'result'
SETTINGS, RESULT = 'ayarlar.yaml', 'sonuc.json'


def settings(args, seed):
    from .config import SimulationConfig
    config = SimulationConfig.load(args.config) if args.config else SimulationConfig()
    if not any(config[k] for k in ('world.course', 'world.course_norway', 'world.course_egypt')):
        config['world.course'] = True
    config.update({'world.window': False, 'world.trees': False, 'world.speed': args.speed, 'waves.seed': max(1, seed),
                   'world.sensor_seed': seed, 'world.course_seed': seed})
    config.update_from_text(args.set)
    return config


def attempt(folder, script, limit):
    """Bir deneme. Kendi surecinde calisir: agi ve klasoru ortam degiskenlerinden gelir"""
    from ament_index_python.packages import get_package_share_directory

    from .config import SimulationConfig
    from .launcher import Session
    from .ros_topics import TopicMonitor
    from .rules import referee
    from .scripts import KINDS

    class Monitor(TopicMonitor):
        DEPTH = 200                           # hizli simulasyonda mesajlar sik gelir

    config = SimulationConfig.load(os.path.join(folder, SETTINGS))
    judge = referee(config, os.path.join(get_package_share_directory('sim_files'), 'worlds'))

    def run(command, name):
        session = Session()
        with open(os.path.join(folder, name), 'w') as log:
            session._begin(subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL,
                                            start_new_session=True))
        return session

    asked = []
    for code in (signal.SIGINT, signal.SIGTERM):
        signal.signal(code, lambda *_: asked.append(True))
    simulation = run(['ros2', 'launch', 'sim_files', 'start_sim.launch.py',
                      'config:=' + os.path.join(folder, SETTINGS)], 'simulasyon.log')
    monitor, pilot, reason = Monitor(), None, ''
    readers = [monitor.reader(name, whole=True) for name in judge.handlers]
    began, moved, left = time.monotonic(), time.monotonic(), None              # basladi; saat son ilerledi; script bitti
    command = KINDS[os.path.splitext(script)[1]](script).command(['--ros-args', '-p', 'use_sim_time:=true'])
    while not reason and not asked:
        time.sleep(0.02)
        before = judge.judge.now
        news = [(stamp, r.name, message) for r in readers for stamp, message in r.take()]
        for stamp, name, message in sorted(news, key=lambda n: n[0]):
            judge.feed(stamp, name, message)
        now = judge.judge.now
        moved = time.monotonic() if now != before else moved
        if now is not None and pilot is None:
            pilot = run(command, 'script.log')
        if not simulation.running:
            reason = 'Simülasyon kapandı'
        elif time.monotonic() - moved > 60.0:
            reason = 'Simülasyon ilerlemiyor'
        elif judge.judge.ended is not None:
            reason = judge.judge.reason
        elif now is not None and now > limit:
            reason = 'Süre doldu'
        elif pilot is not None and not pilot.running:
            left = now if left is None else left
            if now - left > 5.0:              # script bitti, tekne durulsun
                code = pilot.process.returncode
                reason = 'Script bitti' if code == 0 else f'Script hata verdi ({code})'
    for session in filter(None, (pilot, simulation)):
        session.stop()
        session.wait()
    monitor.close()
    result = judge.judge
    tables = [{'name': t.title, 'points': t.points, 'most': t.most, 'counts': t.counts} for t in result.tables()]
    out = {
        'points': round(result.points, 1), 'most': result.most, 'time': round(result.elapsed, 1), 'upset': result.upset,
        'hits': sum(e.text.startswith('Çarpma') for e in result.events), 'result': reason or 'Durduruldu',
        'wall': round(time.monotonic() - began, 1), 'tables': tables,
        'events': [[round(e.time, 1), e.text] for e in result.events],
        'track': [[round(float(v), 2) for v in row[:4]] for row in result.track],              # an, x, y, yon
    }
    with open(os.path.join(folder, RESULT), 'w', encoding='utf-8') as f:
        json.dump(out, f, ensure_ascii=False, indent=1)


def launch(args, seed, worker, running):
    """Denemeyi ayri surecte baslatir, sonucunu verir"""
    folder = os.path.join(args.folder, f'{seed:04d}')
    os.makedirs(folder, exist_ok=True)
    settings(args, seed).save(os.path.join(folder, SETTINGS))
    env = {**os.environ, 'ROS_DOMAIN_ID': str(args.domain + worker), 'ITUAS_FOLDER': folder,
           'GZ_PARTITION': f'ituas_toplu_{os.getpid()}_{worker}'}
    process = subprocess.Popen([sys.executable, '-m', 'sim_control.batch', '--attempt', folder, '--limit', str(args.limit),
                                args.script], env=env, start_new_session=True)
    running.append(process)
    process.wait()
    running.remove(process)
    try:
        with open(os.path.join(folder, RESULT), encoding='utf-8') as f:
            return {'seed': seed, **json.load(f)}
    except (OSError, ValueError):
        return {'seed': seed, 'points': 0.0, 'most': 0.0, 'time': 0.0, 'hits': 0, 'upset': False, 'result': 'Çalışmadı'}


def summary(rows):
    points = [r['points'] for r in rows]
    tables = {}
    for row in rows:
        for t in row.get('tables', ()):
            tables.setdefault(t['name'], []).append((t['points'] if t['counts'] else 0.0, t['most']))
    spread = f' ± {statistics.stdev(points):.1f}' if len(points) > 1 else ''
    lines = [f'{len(rows)} deneme, ortalama {statistics.mean(points):.1f}{spread} / {max(r["most"] for r in rows):g} puan',
             f'En az {min(points):g}, ortanca {statistics.median(points):g}, en çok {max(points):g}',
             f'Çarpmasız: {sum(not r["hits"] for r in rows)}, devrilen: {sum(r["upset"] for r in rows)}']
    lines += [f'  {name}: {statistics.mean(p for p, _ in got):.1f} / {got[0][1]:g}' for name, got in tables.items()]
    return '\n'.join(lines)


def main():
    parser = argparse.ArgumentParser(prog='ros2 run sim_control batch', description='Bir scripti art arda dener, puanları toplar')
    parser.add_argument('script', help='tekneyi süren .py, .cpp ya da .sh dosyası')
    parser.add_argument('-n', '--count', type=int, default=10, help='deneme sayısı (%(default)s)')
    parser.add_argument('--seed', type=int, default=1, help='ilk tohum (%(default)s)')
    parser.add_argument('-j', '--workers', type=int, default=1, help='aynı anda çalışan deneme (%(default)s)')
    parser.add_argument('--speed', type=float, default=1.0, help='gerçek zamanın kaç katı; 0: en hızlı (%(default)s)')
    parser.add_argument('--limit', type=float, default=1200.0, help='bir denemenin simülasyon süresi, s (%(default)s)')
    parser.add_argument('--config', default='', help='hazır ayar adı ya da YAML dosyası')
    parser.add_argument('--set', default='', help='"waves.height=0.2 world.target=siyah" gibi ayarlar')
    parser.add_argument('--folder', default='', help='sonuçların klasörü')
    parser.add_argument('--domain', type=int, default=120, help='ilk ROS_DOMAIN_ID (%(default)s)')
    parser.add_argument('--attempt', default='', help=argparse.SUPPRESS)
    args = parser.parse_args()
    args.script = os.path.abspath(args.script)
    if args.attempt:
        return attempt(args.attempt, args.script, args.limit)
    if not os.path.isfile(args.script):
        parser.error(f'{args.script} yok')
    if not 1 <= args.workers <= 16 or args.count < 1:
        parser.error('-j 1 ile 16 arasında, -n en az 1 olmalı')
    try:
        settings(args, args.seed)
    except ValueError as e:
        parser.error(str(e))
    from .launcher import FOLDER
    args.folder = os.path.abspath(args.folder or os.path.join(FOLDER, 'toplu', time.strftime('%Y-%m-%d_%H-%M-%S')))
    os.makedirs(args.folder, exist_ok=True)
    running, rows, free = [], [], list(range(args.workers))

    def one(seed):
        worker = free.pop()
        try:
            return launch(args, seed, worker, running)
        finally:
            free.append(worker)

    pool = ThreadPoolExecutor(args.workers)
    try:
        for row in pool.map(one, range(args.seed, args.seed + args.count)):
            rows.append(row)
            print(f'{row["seed"]:4d}  {row["points"]:6.1f} / {row["most"]:g}  {row["time"]:5.0f} s  {row["hits"]} çarpma  '
                  f'{row["result"]}', flush=True)
            with open(os.path.join(args.folder, 'sonuclar.csv'), 'w', newline='', encoding='utf-8') as f:
                writer = csv.DictWriter(f, FIELDS, extrasaction='ignore')
                writer.writeheader()
                writer.writerows(rows)
    except KeyboardInterrupt:
        pool.shutdown(wait=False, cancel_futures=True)
        for process in list(running):
            process.send_signal(signal.SIGINT)
        for process in list(running):
            process.wait()
    if rows:
        print(f'\n{summary(rows)}\nAyrıntılar: {args.folder}')


if __name__ == '__main__':
    main()
