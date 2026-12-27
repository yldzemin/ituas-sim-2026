"""TEKNOFEST Insansiz Deniz Araci, 2026 sartnamesi 5.5.3 ve 5.5.4"""
import math

from ..judge import DONE, Border, Corridor, Gate, Judge, Line, Table, called, many


def falling(most, count, limit):
    """Carpma ve cikis puani: hic yoksa tam, limit kadarsa sifir, arasi dogrusal"""
    return max(0.0, most * (1.0 - count / limit))


class Stage:
    """Ilk iki parkurdan biri"""

    def __init__(self, number, plan, buoys, obstacles, points):
        """plan: solda ve sagda duranlarin, kapilarin sira numaralari; points: gecis, carpma ve cikis puani"""
        self.name, self.points = f'Parkur {number}', points
        at = {i: (buoys[i][2].x, buoys[i][2].y) for i in {*plan['left'], *plan['right']}}
        self.gates = [Gate(f'Parkur {number}, {n}. kapı', at[i], at[j]) for n, (i, j) in enumerate(plan['gates'], 1)]
        self.corridor = Corridor(self.name, [at[i] for i in plan['left']], [at[i] for i in plan['right']])
        self.names = {buoys[i][0] for i in (*at, *obstacles)}  # carpmasi bu parkura yazilanlar
        self.crashes = len(self.gates) + len(obstacles)        # bu kadar carpmada puan sifirlanir


class TeknofestJudge(Judge):
    """Rapor, dosya teslimi ve haberlesme cezalari gibi sularda olculemeyenler disarida kalir"""
    LIMIT = 1200.0
    LONG_TOUCH, LONG_ABSENCE = 30.0, 40.0     # s; bundan uzunu iki carpma, iki cikis sayilir
    EXITS = 4, 5                              # bu kadar cikista cikis puani sifirlanir

    def __init__(self, course):
        super().__init__(course)
        buoys, plans = list(course.buoys()), course.plan['stages']
        yellow = [i for i, b in enumerate(course.data['buoys']) if b['color'] == 'sari']
        self.one = Stage(1, plans[0], buoys, [], (10.0, 16.0, 24.0))
        self.two = Stage(2, plans[1], buoys, yellow, (40.0, 30.0, 30.0))
        self.two.names -= self.one.names      # aradaki kapi 1. parkurundur
        self.gates = self.one.gates + self.two.gates
        self.border = Border([self.one.corridor, self.two.corridor], self.LONG_ABSENCE)
        self.target = course.config['world.target']
        self.goal = next(name for name, _, _ in buoys if name.split('_', 2)[-1] == self.target)
        self.moved, self.wrong, self.engaged = False, 0, False

    # ------------------------------------------------------------ sayim
    def _moved(self, t, a, b):
        self.moved = self.moved or math.dist(self.start, b) > 0.5
        for gate in self.gates:
            if gate not in self.done and gate.passed(a, b):
                self.done.add(gate)
                self.note('good', gate.reached)
        what, where = self.border.step(t, b) or ('', None)
        if what == 'out':
            self.note('bad', f'{where.name}: parkurdan çıktı')
        elif what == 'back':
            self.note('info', 'Parkura döndü')
        elif what == 'long':
            self.note('bad', f'{self.LONG_ABSENCE:.0f} saniyedir parkur dışında, ikinci çıkış sayıldı')

    def _struck(self, hit):
        color = hit.name.split('_', 2)[-1]
        if color not in self.course.TARGETS:
            super()._struck(hit)
        elif not self.second_done:
            self.note('info', 'Hedefe değdi, ama Parkur 2 tamamlanmadığı için sayılmaz')
        elif color != self.target:
            self.wrong += 1
            self.note('bad', f'Yanlış hedefe temas: {called(hit.name)}')
        else:
            self.engaged = True
            self.note('good', f'Doğru hedefe temas: {called(hit.name)}')
            self.finish(DONE)

    def _crashes(self, stage):
        return sum(1 + (h.lasted >= self.LONG_TOUCH) for h in self.hits if h.name in stage.names)

    def _exits(self, stage):
        return sum(1 + e.long for e in self.border.exits if e.corridor is stage.corridor)

    def _passed(self, stage):
        return sum(gate in self.done for gate in stage.gates)

    # ------------------------------------------------------------ puan
    @property
    def first_done(self):
        """5.5.2.3: gecis puani en az 5"""
        return 2 * self._passed(self.one) >= len(self.one.gates)

    @property
    def second_done(self):
        """5.5.2.4: son kapi ve ondan once en az iki kapi"""
        return self.first_done and self.two.gates[-1] in self.done and self._passed(self.two) >= 3

    def _stage(self, stage, entered, exits):
        done, crashes, left = self._passed(stage), self._crashes(stage), self._exits(stage)
        most, safe, held = stage.points
        unhurt = 0.0 if not entered else falling(safe, crashes, stage.crashes) if self.felt else None
        return (Line('Kapı geçişi', f'{done} / {len(stage.gates)}', most * done / len(stage.gates), most),
                Line('Çarpma', self.touches(crashes), unhurt, safe,
                     f'Parkura girince verilir, {stage.crashes} çarpmada sıfırlanır. 30 saniyelik temas iki çarpmadır'),
                Line('Parkurdan çıkma', many(left), falling(held, left, exits) if entered else 0.0, held,
                     f'Parkura girince verilir, {exits} çıkışta sıfırlanır. 40 saniyeden uzunu iki çıkıştır'))

    def tables(self):
        entered = self.one.gates[0] in self.done
        reached = 0.0 if not self.engaged else {0: 100.0, 1: 50.0, 2: 5.0}.get(self.wrong, 2.0 if self.wrong <= 8 else 1.0)
        return [
            Table('Parkur 1', (
                Line('Hareket', 'evet' if self.moved else 'hayır', 2.0 * self.moved, 2.0, 'Motorlar çalıştı, tekne yola çıktı'),
                Line('Parkura giriş', 'evet' if entered else 'hayır', 3.0 * entered, 3.0, 'İlk kapıdan geçiş'),
                *self._stage(self.one, entered, self.EXITS[0]))),
            Table('Parkur 2', self._stage(self.two, self._passed(self.two) > 0, self.EXITS[1]), self.first_done,
                  'Parkur 1’de kapıların yarısı geçilmeden bu puan toplama girmez'),
            Table('Parkur 3', (
                Line('Hedefe temas', self.course.TARGETS[self.target], reached, 100.0,
                     'Parkur 2 tamamlanınca açılır. Önce 1 yanlış hedefe değilirse 50, 2 yanlışta 5, sonra 2 ve 1 puan'),
                Line('Yanlış hedefe temas', self.touches(self.wrong)),
                Line('Hedef rengini İHA ile bulma', 'simülasyonda yok', note='Yarışmada 45 puan'))),
        ]
