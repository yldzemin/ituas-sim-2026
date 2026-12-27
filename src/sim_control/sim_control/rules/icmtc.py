"""ICMTC Autonomous Surface Vehicle Challenge, 2026 kurallari 9.2-9.5.

Kurallar saha gorevlerine toplam 1000 puan verir, ama gorevlere nasil dagildigini ve cezalarin kac puan oldugunu yazmaz.
Bu yuzden burada puan yoktur: gorevin bitip bitmedigi, carpmalar ve parkurdan cikmalar sayilir. Gorev suresini de
yazmaz, sure sinirsiz sayilir.
"""
import math

from ..judge import DONE, Border, Corridor, Gate, Judge, Line, Table, apart, called, many, metres, outline
from ..sdf import Pose


class GateJudge(Judge):
    """9.2 bogaz ve 9.3 kanal: kapilardan sirayla gecilir, sonuncusu gorevi bitirir"""

    def __init__(self, course):
        super().__init__(course)
        plan = course.data['judge']
        left, right = ([self._at(p) for p in course.data['buoys'][color]] for color in plan['sides'])
        self.gates = [Gate(f'{i}. kapı', *ends) for i, ends in enumerate(zip(left, right), 1)]
        if plan.get('channel'):
            self.border = Border([Corridor('Kanal', left, right)])

    def _at(self, point):
        p = self.course.pose * Pose(*point)
        return p.x, p.y

    def _moved(self, t, a, b):
        for gate in self.gates:
            if gate not in self.done and gate.passed(a, b):
                self.done.add(gate)
                self.note('good', gate.reached)
        what, _ = self.border.step(t, b) or ('', None)
        if what:
            self.note(*(('bad', 'Kanaldan çıktı') if what == 'out' else ('info', 'Kanala döndü')))
        if self.gates[-1] in self.done:
            missed = [g.name for g in self.gates if g not in self.done]
            self.note(*(('bad', f'Son kapıya geldi, atlanan: {", ".join(missed)}') if missed else ('good', DONE)))
            self.finish('Kapı atlandı' if missed else DONE)

    def tables(self):
        yellow = sum('sari' in h.name for h in self.hits)
        lines = [Line('Kapı', f'{len(self.done)} / {len(self.gates)}')]
        if self.border.corridors:
            lines += [Line('Kırmızı ve yeşile çarpma', self.touches(len(self.hits) - yellow)),
                      Line('Sarıya çarpma', self.touches(yellow), note='Sarılar korunan canlıları temsil eder'),
                      Line('Kanaldan çıkma', many(len(self.border.exits)))]
        else:
            lines.append(Line('Çarpma', self.touches(len(self.hits))))
        return [Table('Görev', tuple(lines))]


class SearchJudge(Judge):
    """9.4 ve 9.5: birbirine benzeyenler arasindan dogru hedefi bulma"""
    NEAR = 1.0                                # m, 9.4'te hedefe en cok bu kadar uzak durulur

    def __init__(self, course, goal):
        super().__init__(course)
        self.targets = {name: ((p.x, p.y), outline(p.x, p.y, p.yaw, (-long / 2, -wide / 2, long / 2, wide / 2)))
                        for name, p, (long, wide) in course.solids()}
        self.goal, self.wrong = goal, []
        self.away, self.closest = math.inf, math.inf           # dogru hedefe su anki ve en kisa mesafe, m

    def _moved(self, t, a, b):
        hull = outline(*b, self.yaw)
        for name, (center, ring) in self.targets.items():
            gap = apart(hull, ring) if name == self.goal or math.dist(center, b) < 5.0 else math.inf
            if name == self.goal:
                self.away, self.closest = gap, min(self.closest, gap)
            if gap <= self.NEAR:
                self._reached(name)

    def _reached(self, name):
        """Hedeflerden birine NEAR kadar yaklasildi"""


class ApproachJudge(SearchJudge):
    """9.4: isareti bul, 1 m ya da daha yakinina git"""

    def __init__(self, course):
        super().__init__(course, 'levha_' + course.config['world.egypt_target'])

    def _reached(self, name):
        if name == self.goal:
            self.note('good', f'Doğru hedefe yaklaştı: {called(name)}')
            self.finish(DONE)
        elif name not in self.wrong:
            self.wrong.append(name)
            self.note('bad', f'Yanlış hedefe yaklaştı: {called(name)}')

    def tables(self):
        return [Table('Görev', (
            Line('Hedef', called(self.goal)),
            Line('Hedefe en kısa mesafe', metres(self.closest), note='1 m ya da daha yakın olmalı'),
            Line('Yanlış hedefe yaklaşma', many(len(self.wrong))), Line('Çarpma', self.touches(len(self.hits)))))]


class FireJudge(SearchJudge):
    """9.5: kirmizi gemiyi bul, su jetini ona tut. Jet simulasyonda olmadigi icin gorevin bittigine takim karar verir"""

    def __init__(self, course):
        super().__init__(course, 'gemi_kirmizi')
        self.aim = None                       # teknenin burnuyla gemi arasindaki aci, rad; solda arti

    def _moved(self, t, a, b):
        super()._moved(t, a, b)
        (x, y), (u, v) = b, self.targets[self.goal][0]
        turn = math.atan2(v - y, u - x) - self.yaw
        self.aim = math.atan2(math.sin(turn), math.cos(turn))

    def tables(self):
        side = '' if self.aim is None else f'{abs(math.degrees(self.aim)):.0f}° {"solda" if self.aim > 0 else "sağda"}'
        return [Table('Görev', (
            Line('Kırmızı gemi', f'{metres(self.away)}, {side}' if side else '', note='Şu anki mesafesi ve burna göre yönü'),
            Line('En kısa mesafe', metres(self.closest)), Line('Çarpma', self.touches(len(self.hits))),
            Line('Su jeti', 'simülasyonda yok')))]


def judge_icmtc(course):
    return {'9.4': ApproachJudge, '9.5': FireJudge}.get(course.config['world.egypt_task'], GateJudge)(course)
