"""Hakem: gecis, carpma, cikis, sure ve puan. Tekne ROS'suz, elle surulur"""
import math
import os
from types import SimpleNamespace as Bag

import numpy as np
import pytest

from conftest import SOURCES
from sim_control import judge as core
from sim_control.config import SimulationConfig
from sim_control.course import COURSES
from sim_control.judge import DONE, Border, Corridor, Gate, Judge, Point
from sim_control.rules import JUDGES, referee
from sim_control.rules.njord import KNOT
from sim_control.rules.teknofest import falling
from sim_control.sdf import Pose

WORLDS = os.path.join(SOURCES, 'sim_files', 'worlds')
needs_courses = pytest.mark.skipif(not os.path.isdir(WORLDS), reason='sim_files kaynagi yok')


class Pilot:
    """Tekneyi verilen noktalardan gecirir; burnu gittigi yone bakar"""
    STEP = 0.1                                # s

    def __init__(self, judge, speed=1.0):
        self.judge, self.speed, self.t = judge, speed, 0.0
        start = judge.course.start if judge.course else Bag(x=0.0, y=0.0, yaw=0.0)
        self.at, self.yaw = (start.x, start.y), start.yaw
        judge.felt = True
        judge.move(self.t, *self.at, self.yaw)
        judge.power(self.t)

    def go(self, *points, back=False):
        for goal in points:
            (x, y), length = self.at, math.dist(self.at, goal)
            self.yaw = math.atan2(goal[1] - y, goal[0] - x) + (math.pi if back else 0.0) if length else self.yaw
            steps = max(1, math.ceil(length / (self.speed * self.STEP)))
            for i in range(1, steps + 1):
                self._step((x + (goal[0] - x) * i / steps, y + (goal[1] - y) * i / steps))
        return self

    def wait(self, seconds, up=1.0):
        for _ in range(round(seconds / self.STEP)):
            self._step(self.at, up)
        return self

    def _step(self, at, up=1.0):
        self.t, self.at = self.t + self.STEP, at
        self.judge.move(self.t, *at, self.yaw, up)

    def hit(self, name, seconds=0.0):
        """seconds boyunca o cisme degerek durur"""
        self.judge.touch(self.t, [name])
        for _ in range(round(seconds / self.STEP)):
            self._step(self.at)
            self.judge.touch(self.t, [name])
        return self


def judge_of(**values):
    return referee(SimulationConfig({f'world.{k}': v for k, v in values.items()}), WORLDS).judge


def texts(judge, kind):
    return [e.text for e in judge.events if e.kind == kind]


def score(judge):
    """{olcut: puan}"""
    return {line.label: line.points for table in judge.tables() for line in table.lines if line.most}


# ---------------------------------------------------------------- geometri
def test_gate_counts_only_the_right_direction():
    gate = Gate('kapı', (0.0, 2.0), (0.0, -2.0))               # +x yonunde giderken solda ve sagda
    assert gate.where((-1, 0.5), (1, 0.5)) == pytest.approx(0.5)
    assert gate.where((-1, -1.5), (1, -1.5)) == pytest.approx(-1.5)
    assert not gate.passed((1, 0), (-1, 0))                    # tersten
    assert not gate.passed((-1, 3), (1, 3)) and not gate.passed((-3, 0), (-1, 0))
    assert gate.passed((-1, 2.2), (1, 2.2))                    # samandira zincirinde biraz kaymis olabilir
    assert Point('nokta', (0.0, 0.0)).passed((-5, 1.9), (5, 1.9)) and not Point('nokta', (0.0, 0.0)).passed((-5, 2.1), (5, 2.1))


def test_distance_between_hulls():
    near = core.outline(0.0, 0.0, 0.0, (-1, -1, 1, 1))
    assert core.apart(near, core.outline(4.0, 0.0, 0.0, (-1, -1, 1, 1))) == pytest.approx(2.0)
    assert core.apart(near, core.outline(4.0, 0.0, math.pi / 4, (-1, -1, 1, 1))) == pytest.approx(3.0 - math.sqrt(2.0))
    assert core.apart(near, core.outline(0.2, 0.1, 0.3, (-0.2, -0.2, 0.2, 0.2))) == 0.0


def test_leaving_through_the_end_is_not_an_exit():
    border = Border([Corridor('koridor', [(0, 2), (10, 2)], [(0, -2), (10, -2)])], long=40.0)
    seen = [border.step(t, p) for t, p in enumerate([(-1, 0), (1, 0), (1, 2.2), (1, 0), (1, 3), (1, 5), (1, 1), (9, 0), (12, 0)])]
    assert [s and s[0] for s in seen] == [None, None, None, None, 'out', None, 'back', None, None]
    assert len(border.exits) == 1 and not border.exits[0].long
    border.step(100, (5, 0)), border.step(101, (5, 4))
    assert border.step(141, (5, 4)) is None and border.step(142, (5, 4))[0] == 'long' and border.step(200, (5, 4)) is None


# ---------------------------------------------------------------- ortak sayaclar
def test_touches_close_in_time_are_one_collision():
    pilot = Pilot(Judge(None))
    for gap in (0.6, 1.5, 3.0):               # dalgada tekne degip degip ayrilir
        pilot.hit('samandira_06_turuncu', 0.3).wait(gap)
    pilot.hit('samandira_06_turuncu').hit('iskele')
    assert len(pilot.judge.hits) == 3
    assert texts(pilot.judge, 'bad') == ['Çarpma: turuncu şamandıra 6'] * 2 + ['Çarpma: iskele']


def test_clock_starts_with_the_motors_and_stops_at_the_limit():
    judge = Judge(None)
    judge.LIMIT = 900.0
    judge.move(0.0, 0.0, 0.0, 0.0)
    judge.move(50.0, 0.0, 0.0, 0.0)
    judge.touch(50.0, ['iskele'])             # baslamadan once iskeleye degmek sayilmaz
    assert judge.elapsed == 0.0 and not judge.hits
    judge.power(50.0)
    judge.move(60.0, 0.0, 0.0, 0.0)
    assert judge.elapsed == 10.0
    judge.move(50.0 + judge.LIMIT, 0.0, 0.0, 0.0)
    assert not judge.running and judge.reason == 'Süre doldu'
    judge.move(5000.0, 1.0, 0.0, 0.0)
    assert judge.elapsed == judge.LIMIT


def test_capsized_boat_ends_the_attempt():
    pilot = Pilot(Judge(None)).wait(0.5, up=-0.2).wait(0.5)    # bir an yan yatip dogrulmus
    assert pilot.judge.running
    pilot.wait(2.0, up=-0.9)
    assert pilot.judge.upset and pilot.judge.reason == 'Tekne devrildi'


def test_speed_and_stops():
    pilot = Pilot(Judge(None), speed=2.0).go((10.0, 0.0)).wait(8.0).go((20.0, 0.0))
    assert pilot.judge.top == pytest.approx(2.0, abs=0.01) and pilot.judge.pause == pytest.approx(7.6, abs=0.3)


@needs_courses
def test_every_course_has_a_judge():
    assert set(JUDGES) == set(COURSES.values())
    assert referee(SimulationConfig(), WORLDS) is None


# ---------------------------------------------------------------- TEKNOFEST
def centers(stage, *numbers):
    return [stage.gates[n - 1].center for n in numbers or range(1, len(stage.gates) + 1)]


def test_official_scoring_example():
    """Sartname 5.5.3: KD1 = KD2 = ED2 = 5; ilk parkurda 2, ikincide 4 carpma"""
    assert falling(16.0, 2, 5) == pytest.approx(9.6)
    assert falling(30.0, 4, 5 + 5) == pytest.approx(18.0)
    assert falling(24.0, 5, 4) == 0.0


@needs_courses
def test_teknofest_perfect_run():
    judge = judge_of(course=True)
    pilot = Pilot(judge).go(*centers(judge.one), *centers(judge.two))
    assert judge.points == judge.most - 100.0 == 155.0 and not judge.border.exits
    pilot.hit('samandira_65_kirmizi')
    assert judge.points == judge.most == 255.0 and judge.reason == DONE
    assert len(texts(judge, 'good')) == 11 + 17 + 1 and not texts(judge, 'bad')


@needs_courses
def test_teknofest_deductions():
    judge = judge_of(course=True, target='siyah')
    one, two = judge.one, judge.two
    pilot = Pilot(judge).go(*centers(one, 1, 2, 3))
    pilot.hit('samandira_06_turuncu').hit('samandira_01_turuncu', 31.0)            # uzun temas iki carpmadir
    side = np.array(centers(one, 3)[0]) + 8.0 * np.array((-math.sin(judge.course.pose.yaw), math.cos(judge.course.pose.yaw)))
    pilot.go(tuple(side), centers(one, 3)[0])
    marks = score(judge)
    assert marks['Kapı geçişi'] == 0.0        # ayni adli son satir: 2. parkur
    first = {line.label: line for line in judge.tables()[0].lines}
    assert first['Kapı geçişi'].points == pytest.approx(10 * 3 / 11)
    assert first['Çarpma'].points == pytest.approx(16 * (1 - 3 / 11)) and first['Çarpma'].value == '3 kez'
    assert first['Parkurdan çıkma'].points == pytest.approx(24 * 3 / 4)
    pilot.go(tuple(side)).wait(45.0).go(centers(one, 3)[0])    # 40 saniyeden uzunu iki cikistir
    assert judge.tables()[0].lines[-1].points == pytest.approx(24 * 1 / 4)

    pilot.go(*centers(one, 4, 5))             # 5 / 11 gecis: 1. parkur tamam degil
    assert not judge.first_done and not judge.tables()[1].counts
    pilot.hit('samandira_66_siyah')
    assert judge.wrong == 0 and not judge.engaged and judge.running
    pilot.go(*centers(one, 6), *centers(two, 1, 16, 17))
    assert judge.first_done and judge.second_done and judge.tables()[1].counts
    pilot.hit('samandira_57_sari').hit('samandira_65_kirmizi').hit('samandira_66_siyah')
    second, third = judge.tables()[1:]
    assert second.lines[1].points == pytest.approx(30 * (1 - 1 / (17 + 12)))
    assert third.points == 50.0 and judge.reason == DONE       # once bir yanlis hedef
    assert judge.points == pytest.approx(sum(t.points for t in judge.tables()))


# ---------------------------------------------------------------- Njord
def follow(judge, skip=()):
    return [step.center for i, step in enumerate(judge.route) if i and i not in skip]


@needs_courses
def test_njord_manoeuvring():
    judge = judge_of(course_norway=True, norway_task='1')
    Pilot(judge).go(*follow(judge))
    assert judge.reason == DONE and len(judge.done) == 28 and len(judge.offsets) == 10
    assert score(judge) == dict.fromkeys(score(judge), 1.0) and judge.points == 6.0
    assert not texts(judge, 'bad') and not any('atlanan' in t for t in texts(judge, 'good'))


@needs_courses
@pytest.mark.parametrize('task', ['1', '2', '3.1', '3.2', '4.1', '4.2'])
def test_njord_clean_run_skips_nothing(task):
    judge = judge_of(course_norway=True, norway_task=task)
    pilot = Pilot(judge)
    for i, step in enumerate(judge.route[1:], 1):
        pilot.go(step.center)
        if 'yanaşma' in getattr(step, 'name', ''):
            pilot.yaw = step.side if task == '4.2' else pilot.yaw
            pilot.wait(7.0)
    way = np.subtract(judge.route[-1].center, judge.route[-3].center)
    pilot.go(tuple(np.add(judge.route[-1].center, way / np.hypot(*way))))      # son kapinin 1 m otesi
    assert judge.reason == DONE and len(judge.done) == len(judge.route) - 1
    assert not any('atlanan' in t for t in texts(judge, 'good'))


@needs_courses
def test_njord_measures_what_goes_wrong():
    judge = judge_of(course_norway=True, norway_task='1')
    pilot = Pilot(judge, speed=6 * KNOT).go(*follow(judge)[:3])
    away = tuple(np.array(judge.route[3].center) + (0.0, 6.0))
    pilot.go(away).wait(12.0).go(*follow(judge, skip={1, 2, 3, 4}))
    pilot.judge.touch(pilot.t, ['samandira_yesil_01'])         # bitince sayilmaz
    assert score(judge) == {'Kontrol kaybı yok': 1.0, 'Şamandıralara güvenli mesafe': 1.0, 'Güvenli hız': 0.0,
                            'Rotada kalma': 0.0, 'Yol aramadan ilerleme': 0.0, 'Kapıların ortasından geçme': 1.0}
    assert any(t.endswith('(atlanan: 1.4)') for t in texts(judge, 'good'))


@needs_courses
def test_njord_unfinished_task_earns_nothing():
    judge = judge_of(course_norway=True, norway_task='1')
    pilot = Pilot(judge).go(*follow(judge)[:5])
    assert set(score(judge).values()) == {None}                # henuz belli degil
    pilot.wait(judge.LIMIT)
    assert set(score(judge).values()) == {0.0}


@needs_courses
@pytest.mark.parametrize('shifts, wrong', [((0, 6, -3, 4), 0), ((4, 6, -3, 4), 0), ((0, -1, 5, -5), 3)])
def test_njord_cardinal_marks(shifts, wrong):
    """shifts: isaretlerin yanindan gecerken batiya kayma, m. Ilk ikili arasindan gecmek yasaktir"""
    judge = judge_of(course_norway=True, norway_task='2')
    pose, pilot = judge.course.pose, Pilot(judge)
    for mark, shift in zip(judge.marks, shifts):
        middle = next(v for v in (mark.low, mark.high) if math.isfinite(v)) if math.inf in (mark.high, -mark.low) else 0.0
        for x in (mark.x - 1.0, mark.x + 1.0):
            c, s = math.cos(pose.yaw), math.sin(pose.yaw)
            y = middle + shift
            pilot.go((pose.x + c * x - s * y, pose.y + s * x + c * y))
    assert list(judge.sided.values()).count(False) == wrong + (shifts[0] == 0)


@needs_courses
@pytest.mark.parametrize('delay, behind', [(0.0, False), (30.0, True)])
def test_njord_crossing(delay, behind):
    judge = judge_of(course_norway=True, norway_task='3.1', norway_seed=3)
    (a, b), at = (judge.route[i].center for i in (2, 3)), 0.0
    middle, along = np.add(a, b) / 2, np.subtract(b, a) / math.dist(a, b)
    side = np.array((along[1], -along[0]))    # sancak
    pilot = Pilot(judge).go(*follow(judge)[:2])
    ahead = math.dist(pilot.at, middle)
    for i in range(1200):                     # engel tekne, tekne kesisme yerine vardiktan delay kadar once orada
        at = 0.1 * i
        x, y = middle + side * (ahead + delay * 0 - at + (0 if behind else 10.0))
        judge.meet(pilot.t, x, y, math.atan2(-side[1], -side[0]))
        if at < delay:
            pilot.wait(0.1)
        else:
            pilot.go(tuple(np.array(pilot.at) + 0.1 * along))
        if judge.behind is not None:
            break
    assert judge.behind is behind
    pilot.go(*follow(judge)[2:])
    assert judge.reason == DONE and score(judge)['COLREG’e uyma'] == float(behind)


@needs_courses
def test_njord_docking():
    judge = judge_of(course_norway=True, norway_task='4.1')
    judge.meet(0.0, *judge.berths[0].center, 0.0)              # sol yer dolu
    berth, pilot = judge.berths[1], Pilot(judge)
    assert judge.berth is berth and judge.route[4] is berth
    pilot.go(*follow(judge)[:3])
    pilot.speed = 0.3
    pilot.go(berth.center).wait(7.0).go(judge.route[3].center, back=True)
    pilot.speed = 1.0
    pilot.go(*follow(judge)[4:])
    assert judge.reason == DONE and judge.points == judge.most == 5.0
    assert judge.pause < 1.0                  # yerde beklemek yol arama sayilmaz


@needs_courses
def test_njord_docking_faults():
    judge = judge_of(course_norway=True, norway_task='4.1')
    judge.meet(0.0, *judge.berths[0].center, 0.0)
    berth, pilot = judge.berths[1], Pilot(judge)
    pilot.go(*follow(judge)[:3], berth.center).hit('iskele_orta').wait(7.0)
    pilot.go(judge.route[3].center, *follow(judge)[4:])        # yerin icinde donup ileri cikar
    marks = score(judge)
    assert marks['Girerken iskeleye değmeme'] == 0.0 and marks['Çıkarken iskeleye değmeme'] == 1.0
    assert marks['Yerin içinde güvenli hız'] == marks['Geri gidebilme'] == 0.0 and marks['Yere dosdoğru girme'] == 1.0


@needs_courses
def test_njord_parallel_docking_needs_the_right_heading():
    judge = judge_of(course_norway=True, norway_task='4.2')
    pilot = Pilot(judge).go(*follow(judge)[:3], judge.berths[0].center).wait(8.0)
    assert judge.held is None                 # iskeleye dik duruyor
    pilot.yaw = judge.berths[0].side + math.radians(10.0)
    pilot.wait(8.0)
    assert judge.held is not None and judge.entries == 1


# ---------------------------------------------------------------- ICMTC
@needs_courses
@pytest.mark.parametrize('task, count', [('9.2', 2), ('9.3', 12)])
def test_icmtc_gates(task, count):
    judge = judge_of(course_egypt=True, egypt_task=task)
    Pilot(judge).go(*[g.center for g in judge.gates])
    assert judge.reason == DONE and len(judge.done) == count and not texts(judge, 'bad') and judge.most == 0.0
    judge = judge_of(course_egypt=True, egypt_task=task)
    Pilot(judge).go((judge.start[0] - 5.0, judge.start[1] + 3.0), *[g.center for g in judge.gates[-1:]])
    assert judge.reason == 'Kapı atlandı' or judge.running     # tersten gecerse saymaz


@needs_courses
def test_icmtc_channel_counts_yellow_buoys_and_exits():
    judge = judge_of(course_egypt=True, egypt_task='9.3')
    gates = [g.center for g in judge.gates]
    pilot = Pilot(judge).go(*gates[:3])
    pilot.hit('samandira_sari_01').hit('samandira_yesil_03')
    away = np.array(gates[2]) + 1.5 * (np.array(judge.gates[2].left) - gates[2])
    pilot.go(tuple(away), *gates[2:])
    assert [(line.label, line.value) for line in judge.tables()[0].lines] == [
        ('Kapı', '12 / 12'), ('Kırmızı ve yeşile çarpma', '1 kez'), ('Sarıya çarpma', '1 kez'), ('Kanaldan çıkma', '1 kez')]


@needs_courses
def test_icmtc_right_and_wrong_target():
    judge = judge_of(course_egypt=True, egypt_task='9.4', egypt_target='kirmizi_yildiz')
    places = judge.course.targets('boards')
    pilot = Pilot(judge)
    for name in ('siyah_carpi', 'kirmizi_yildiz'):
        front = places[name] * Pose(4.0)
        pilot.go((front.x, front.y))
        near = places[name] * Pose(0.3 + 0.9 + core.BOAT[2])   # levhanin yari eni, 0.9 m bosluk, teknenin burnu
        pilot.go((near.x, near.y))
    assert texts(judge, 'bad') == ['Yanlış hedefe yaklaştı: siyah çarpı levhası'] and judge.reason == DONE
    assert 0.9 <= judge.closest <= 1.0


@needs_courses
def test_icmtc_fire_reports_range_and_bearing():
    judge = judge_of(course_egypt=True, egypt_task='9.5')
    red = judge.course.targets('ships')['kirmizi']
    pilot = Pilot(judge).go((red.x, red.y - 4.0))
    pilot.yaw = math.pi / 2 - math.radians(20.0)               # gemi kuzeyde, burun 20 derece saginda
    pilot.wait(0.2)
    assert math.degrees(judge.aim) == pytest.approx(20.0) and 2.5 < judge.away < 3.2 and judge.running
    assert judge.tables()[0].lines[0].value.endswith('20° solda')


# ---------------------------------------------------------------- ROS mesajlari
def odometry(t, x, y, roll=0.0):
    return Bag(header=Bag(stamp=Bag(sec=int(t), nanosec=int(t % 1 * 1e9))), pose=Bag(pose=Bag(
        position=Bag(x=x, y=y, z=0.0), orientation=Bag(x=math.sin(roll / 2), y=0.0, z=0.0, w=math.cos(roll / 2)))))


@needs_courses
def test_referee_opens_a_new_attempt_after_a_reset():
    ref = referee(SimulationConfig({'world.course': True}), WORLDS)
    start = ref.course.start
    spinning = Bag(name=['left_prop_joint', 'right_prop_joint'], velocity=[-40.0, 0.0])
    still = Bag(name=['left_prop_joint', 'right_prop_joint'], velocity=[0.0, 0.0])
    ref.feed(10.0, '/raw/odom', odometry(0.0, start.x, start.y))
    ref.feed(10.0, '/joint_states', still)
    assert ref.judge.began is None
    ref.feed(12.0, '/raw/odom', odometry(2.0, start.x + 30.0, start.y))        # baslamadan tasindi: deneme sayilmaz
    assert len(ref.attempts) == 1
    ref.feed(12.0, '/joint_states', spinning)
    ref.feed(13.0, '/raw/odom', odometry(3.0, start.x + 30.5, start.y))
    assert ref.judge.elapsed == pytest.approx(1.0) and not ref.judge.felt
    touch = Bag(header=Bag(stamp=Bag(sec=3, nanosec=0)), contacts=[Bag(collision2=Bag(name='samandira_06_turuncu'))])
    ref.feed(13.5, '/raw/contacts', touch)
    assert ref.judge.felt and len(ref.judge.hits) == 1 and ref.judge.events[-1].at == 13.5
    ref.feed(20.0, '/raw/odom', odometry(0.0, start.x, start.y))               # dunya basa alindi
    assert len(ref.attempts) == 2 and ref.judge.began is None and ref.attempts[0].hits
    assert ref.attempts[0].reason == 'Yarıda kaldı' and ref.attempts[0].elapsed == pytest.approx(1.0)
    for i in range(20):
        ref.feed(21.0 + 0.1 * i, '/raw/odom', odometry(0.1 * i, start.x + 0.1 * i, start.y, roll=3.0))
    assert ref.judge.began is not None and not ref.judge.upset
    ref.feed(30.0, '/raw/odom', odometry(3.5, start.x + 3.0, start.y, roll=3.0))
    assert ref.judge.upset


def test_perfect_odometry_is_used_when_there_are_no_sensor_effects():
    course = Bag(config={'world.sensor_effects': False}, start=None)
    assert '/odom' in core.Referee(course, Judge).handlers
