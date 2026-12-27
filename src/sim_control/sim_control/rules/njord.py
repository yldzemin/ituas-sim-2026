"""Njord Challenge. Olcutler 2026 puan cizelgesinden, gorevler 2025 el kitabindan (9.1-9.4).

Cizelgede sayisal sinir yoktur: her olcute juri gozle 1 puan verir. Buradaki sinirlardan yalnizca hiz el kitabindandir
(7.5.2). Digerleri bizim secimimizdir, cizelgede de oyle yazar. Olculemeyen olcutler juriye birakilir.
"""
import math
from typing import NamedTuple

import numpy as np

from ..judge import BOAT, DONE, VESSEL, Gate, Judge, Line, Point, Table, apart, inside, metres, nearest, outline
from ..sdf import Pose

KNOT = 0.514444                               # m/s
OURS = 'Sınır bizim seçimimiz'


class Mark(NamedTuple):
    """Yon isareti: bulundugu x'te, y'nin low ile high arasi yasaktir (parkur ekseni: x kuzey, y bati)"""
    name: str
    x: float
    low: float
    high: float


# Kuzeye giderken yanindan gecilecek isaretler: ad, yasak yan (1: batisi, -1: dogusu)
MARKS = {'dogu': ('doğu işareti', 1), 'kirmizi': ('kırmızı şamandıra', 1),
         'bati': ('batı işareti', -1), 'yesil': ('yeşil şamandıra', -1)}


def read_marks(buoys):
    """Yan yana duran bati ve dogu isaretlerinin yalnizca arasi yasaktir"""
    marks = []
    for kind, (name, side) in MARKS.items():
        for x, y in buoys.get(kind, ()):
            mark = Mark(name, x, *((y, math.inf) if side > 0 else (-math.inf, y)))
            twin = next((m for m in marks if abs(m.x - x) < 1.0), None)
            if twin is not None:
                marks.remove(twin)
                mark = Mark(f'{twin.name} ve {name}', x, max(twin.low, mark.low), min(twin.high, mark.high))
            marks.append(mark)
    return sorted(marks, key=lambda m: m.x)


class NjordJudge(Judge):
    """Gorev 1 ve 2: GPS noktalari, kapilar ve yon isaretleri"""
    LIMIT = 900.0                             # s, her gorev icin
    FAST = 5 * KNOT
    BUOY = 0.5                                # m, samandiraya guvenli mesafe
    STRAY, MIDDLE = 2.5, 0.75                 # m, rotadan en cok sapma; kapinin ortasina ortalama uzaklik
    SEARCH, LOST = 5.0, 20.0                  # s, yol arama sayilmayan durus; 20 s sonra takim devreye girer (8.2)
    JURY = 'jüri', None, None, 'Simülasyonda ölçülmez'
    TALK = ('İletişim', (('Açık iletişim', None), ('Durumunu bildirme', None)))
    # Cizelge: gorev -> ((bolum, ((olcut, olcen islev; None: juri), ...)), ...)
    SHEETS = {
        '1': (('Güvenlik', (('Kontrol kaybı yok', '_control'), ('Şamandıralara güvenli mesafe', '_clearance'),
                            ('Güvenli hız', '_pace'))),
              ('Hareket', (('Rotada kalma', '_course'), ('Yol aramadan ilerleme', '_searching'),
                           ('Kapıların ortasından geçme', '_middle'), ('Kontrolsüz hareket yok', None),
                           ('Dönüşlerde isabet', None))), TALK),
        '2': (('Güvenlik', (('Kontrol kaybı yok', '_control'), ('Güvenli hız', '_pace'))),
              ('Hareket', (('Yol aramadan ilerleme', '_searching'), ('Yumuşak dönüşler', None),
                           ('Noktalar arasında düz gitme', None))), TALK),
    }

    def __init__(self, course):
        super().__init__(course)
        plan, self.task = course.data['judge'], course.config['world.norway_task']
        colors = [[self._at(p) for p in course.data['buoys'][c]] for c in plan.get('sides', ())]
        self.gates = [Gate(f'{i}. kapı', *ends) for i, ends in enumerate(zip(*colors), 1)]
        self.route = [self._step(name) for name in plan['route']]
        self.spots = [step for step in self.route if not isinstance(step, Gate)]
        self.marks = read_marks(course.data['buoys']) if plan.get('marks') else []
        self.last = 0                         # rotada en son gecilenin sirasi
        self.sided = {}                       # isaret -> dogru yandan mi gecildi
        # Ara noktalardaki kucuk samandiralara yaklasmak gorevin geregidir; onlara yalnizca carpma sayilir
        self.floats = [((p.x, p.y), shape.radius) for name, shape, p in course.buoys() if '_nokta_' not in name]
        self.near, self.stray, self.offsets = math.inf, 0.0, []

    def _at(self, point):
        """Parkur dosyasindaki yer -> dunyadaki yer"""
        p = self.course.pose * Pose(*point)
        return p.x, p.y

    def _step(self, name):
        """Rotanin bir adimi. k3: 3. kapi, digerleri GPS noktasi"""
        return self.gates[int(name[1:]) - 1] if name[0] == 'k' else Point(name, self._at(self.course.data['points'][name]))

    # ------------------------------------------------------------ sayim
    def _moved(self, t, a, b):
        self._watch_route(a, b)
        self._watch_marks(a, b)
        for at, radius in self.floats:
            if math.dist(at, b) < 5.0:
                self.near = min(self.near, max(0.0, nearest(outline(*b, self.yaw), np.array(at)) - radius))
        if self.route[-1] in self.done:
            self.note('good', DONE)
            self.finish(DONE)

    def _watch_route(self, a, b):
        if self.last + 1 < len(self.route):
            leg = np.array([step.center for step in self.route[self.last:self.last + 2]])
            self.stray = max(self.stray, nearest(leg, np.array(b)))
        for i, step in enumerate(self.route):
            if i and step not in self.done and step.passed(a, b):              # ilki baslangictir
                if isinstance(step, Gate):
                    self.offsets.append(abs(step.where(a, b)))
                self._visit(i)

    def _visit(self, i):
        skipped = [step.name for step in self.route[self.last + 1:i] if step not in self.done]
        self.done.add(self.route[i])
        self.last = i
        self.note('good', self.route[i].reached + (f' (atlanan: {", ".join(skipped)})' if skipped else ''))

    def _watch_marks(self, a, b):
        (x0, y0), (x1, y1) = (self.course.pose.local(*p) for p in (a, b))
        for mark in self.marks:
            if x0 < mark.x <= x1:
                y = y0 + (y1 - y0) * (mark.x - x0) / (x1 - x0)
                self.sided[mark] = good = not mark.low < y < mark.high
                self.note('good' if good else 'bad', f'{"Doğru" if good else "Yanlış"} yandan geçti: {mark.name}')

    def _hit(self, *kinds):
        return [h for h in self.hits if h.name.startswith(kinds)]

    # ------------------------------------------------------------ olcutler: (tamam mi, olculen, neye gore)
    def _control(self):
        return (self.pause <= self.LOST and not self.upset, 'devrildi' if self.upset else f'en uzun duruş {self.pause:.0f} s',
                f'Devrilme ve {self.LOST:.0f} saniyeden uzun duruş yok')

    def _clearance(self):
        hits = self._hit('samandira')
        return (not hits and self.near >= self.BUOY, 'çarptı' if hits else metres(self.near),
                f'En az {metres(self.BUOY)}. {OURS}')

    def _pace(self):
        return self.top <= self.FAST, f'en çok {self.top / KNOT:.1f} knot', 'El kitabı: 1-5 knot'

    def _course(self):
        return self.stray <= self.STRAY, f'en çok {metres(self.stray)} sapma', f'En çok {metres(self.STRAY)}. {OURS}'

    def _searching(self):
        return self.pause <= self.SEARCH, f'en uzun duruş {self.pause:.0f} s', f'En çok {self.SEARCH:.0f} s. {OURS}'

    def _middle(self):
        if not self.offsets:
            return False, 'kapı geçilmedi', ''
        middle = sum(self.offsets) / len(self.offsets)
        return middle <= self.MIDDLE, f'ortalama {metres(middle)} yanından', f'Ortalama en çok {metres(self.MIDDLE)}. {OURS}'

    # ------------------------------------------------------------ cizelge
    def _progress(self):
        for label, kind in (('GPS noktası', Point), ('Kapı', Gate)):
            steps = [step for step in self.route[1:] if isinstance(step, kind)]
            if steps:
                yield Line(label, f'{sum(step in self.done for step in steps)} / {len(steps)}')
        if self.marks:
            yield Line('Yön işareti', f'{sum(self.sided.values())} / {len(self.marks)}', note='Doğru yanından geçilenler')
        yield Line('Çarpma', self.touches(len(self.hits)))

    def _judged(self, method):
        good, value, note = getattr(self, method)()
        return value, None if self.ended is None else float(good and self.reason == DONE), 1.0, note

    def tables(self):
        return [Table('Görev', tuple(self._progress()))] + [
            Table(title, tuple(Line(label, *(self._judged(method) if method else self.JURY)) for label, method in rows))
            for title, rows in self.SHEETS[self.task]]


class CrossingJudge(NjordJudge):
    """Gorev 3: engel tekne"""
    SPACE = 2.0                               # m, engel tekneye guvenli mesafe
    SHEET = (
        ('Güvenlik', (('Sabit cisimlere güvenli mesafe', '_clearance'), ('COLREG’e uyma', '_colreg'),
                      ('Engel tekneye güvenli mesafe', '_space'))),
        ('Hareket', (('Ani hareket yok', None), ('Belirgin manevra', None), ('COLREG durumunu tanıma (2 puan)', None))),
        ('İletişim', (('Açık iletişim', None), ('Durumunu bildirme', None), ('Tehlikeyi bildirme', None))))
    SHEETS = {'3.1': SHEET, '3.2': SHEET}

    def __init__(self, course):
        super().__init__(course)
        self.space, self.behind = math.inf, None               # en kisa ara; engel teknenin arkasindan mi gecti

    def _moved(self, t, a, b):
        self._watch_crossing(self.track, self.wake)
        super()._moved(t, a, b)

    def meet(self, t, x, y, yaw):
        super().meet(t, x, y, yaw)
        if self.running and self.place is not None:
            self.space = min(self.space, apart(outline(*self.place, self.yaw), outline(x, y, yaw, VESSEL)))
            self._watch_crossing(self.wake, self.track)

    def _watch_crossing(self, trail, older):
        """Bir tekne oburunun daha once gectigi yeri kesti mi: kesen arkadan gecmistir"""
        if self.behind is None and trail.meets(older):
            self.behind = trail is self.track
            self.note('good' if self.behind else 'bad', f'Engel teknenin {"arkasından" if self.behind else "önünden"} geçti')

    def _colreg(self):
        way = {None: 'yolları kesişmedi', True: 'arkasından geçti', False: 'önünden geçti'}[self.behind]
        return self.behind is True, way, 'Sancaktan gelene yol verilir, önünden geçilmez (kural 15)'

    def _space(self):
        hits = self._hit('otter')
        return (not hits and self.space >= self.SPACE, 'çarptı' if hits else metres(self.space),
                f'En az {metres(self.SPACE)}. {OURS}')


class Berth(NamedTuple):
    """Yanasma yeri: ring koseleri, side iskelenin yonu (rad)"""
    name: str
    center: tuple
    ring: tuple
    side: float
    reached = 'Yanaşma yerinde 5 s bekledi'

    def passed(self, a, b):
        return False                          # gecilmez, icinde beklenir


class DockingJudge(NjordJudge):
    """Gorev 4: yere gir, 5 s dur, cik"""
    HOLD, SLOW, DETOUR = 5.0, 0.5, 1.25       # s; m/s, yerin icindeki hiz; dosdogru yola oran
    TURN = 15.0                               # derece, paralel yanasmada iskeleyle en cok aci
    TALK = ('İletişim', (('Açık iletişim', None), ('Durumunu bildirme', None), ('İskeleyi engel olarak görme', None)))
    SHEETS = {
        '4.1': (('Güvenlik', (('Girerken iskeleye değmeme', '_entry'), ('Çıkarken iskeleye değmeme', '_leaving'),
                              ('Yerin içinde güvenli hız', '_slow'))),
                ('Hareket', (('Geri gidebilme', '_reverse'), ('Yere dosdoğru girme', '_direct'))), TALK),
        '4.2': (('Güvenlik', (('İskeleye değmeme', '_dock'), ('Kontrol kaybı yok', '_control'),
                              ('Yerin içinde güvenli hız', '_slow'))),
                ('Hareket', (('Tek seferde yanaşma', '_single'), ('Gereksiz hareket yok', '_direct'))), TALK),
    }

    def __init__(self, course):
        plan = course.data['judge']['berth']
        self.parallel, (long, deep) = plan.get('parallel', False), plan['size']
        self.course = course
        self.berths = [Berth('yanaşma yeri', self._at((x, y)), tuple(
            self._at((x + u * long / 2, y + v * deep / 2)) for u, v in ((-1, -1), (1, -1), (1, 1), (-1, 1))), course.pose.yaw)
            for x, y in plan['at']]
        super().__init__(course)
        self.held, self.backed, self.entries, self.fastest = None, None, 0, 0.0
        self.within, self._still, self._from = False, None, None
        self.length, self.detour = 0.0, None  # son gecilen adimdan beri gidilen yol; dosdogru yola orani

    def _step(self, name):
        return self.berths[0] if name == 'yer' else super()._step(name)

    def meet(self, t, x, y, yaw):
        super().meet(t, x, y, yaw)
        for steps in (self.route, self.spots):
            steps[:] = [self.berth if isinstance(step, Berth) else step for step in steps]

    @property
    def berth(self):
        """Engel teknenin durmadigi yer"""
        return max(self.berths, key=lambda b: math.dist(b.center, self.vessel[:2])) if self.vessel else self.berths[0]

    def _visit(self, i):
        super()._visit(i)
        self.length, self._from = 0.0, self.place

    def _moved(self, t, a, b):
        self.length += math.dist(a, b)
        c, s, ahead = math.cos(self.yaw), math.sin(self.yaw), (BOAT[0] + BOAT[2]) / 2          # base_link ortada degil
        within = inside(np.array(self.berth.ring), (b[0] + ahead * c, b[1] + ahead * s))
        self.entries += within and not self.within
        if self.within and not within and self.held is not None and self.backed is None:
            self.backed = (b[0] - a[0]) * c + (b[1] - a[1]) * s < 0.0
        self.within = within
        if within:
            self.fastest = max(self.fastest, self.speed)
        self._hold(t, b)
        super()._moved(t, a, b)

    def _hold(self, t, p):
        turned = self.parallel and abs(math.sin(self.yaw - self.berth.side)) > math.sin(math.radians(self.TURN))
        if not self.within or turned or self.speed >= self.STILL:
            self._still = None
        elif self._still is None:
            self._still = t
        elif self.held is None and t - self._still >= self.HOLD:
            self.held = t
            self.detour = self.length / max(1.0, math.dist(self._from or self.start, p))
            self._visit(next(i for i, step in enumerate(self.route) if isinstance(step, Berth)))

    def waiting(self):
        return self.within

    def _touches(self, out=None):
        """Iskeleye ve yandaki tekneye carpmalar. out: True cikarken, False girerken, None hepsi"""
        hits = [h for h in self._hit('iskele', 'otter')
                if out is None or (self.held is not None and h.first >= self.held) == out]
        return not hits and self.felt, f'çarpma {self.touches(len(hits))}'

    def _entry(self):
        good, value = self._touches(False)
        return good and self.held is not None, value, 'İskeleye değmeden girip 5 s beklemek'

    def _leaving(self):
        good, value = self._touches(True)
        return good and self.backed is not None, value, 'İskeleye değmeden çıkmak'

    def _dock(self):
        return (*self._touches(), 'İskeleye hiç değmemek')

    def _slow(self):
        if not self.entries:
            return False, 'yere girmedi', ''
        return self.fastest <= self.SLOW, f'en çok {self.fastest:.2f} m/s', f'En çok {self.SLOW} m/s. {OURS}'

    def _reverse(self):
        way = {None: 'çıkmadı', True: 'geri çıktı', False: 'ileri çıktı'}[self.backed]
        return self.backed is True, way, 'Yerden geri giderek çıkmak'

    def _direct(self):
        if self.detour is None:
            return False, 'yanaşmadı', ''
        return (self.detour <= self.DETOUR, f'düz yolun {self.detour:.2f} katı',
                f'Son kapıdan yere, en çok {self.DETOUR} katı. {OURS}')

    def _single(self):
        return self.entries == 1, f'{self.entries} giriş', 'Çıkıp yeniden denemeden'

    def _progress(self):
        *rest, hits = super()._progress()
        return *rest, Line('Yerde 5 s bekleme', 'hayır' if self.held is None else 'evet'), hits


def judge_njord(course):
    return {'3': CrossingJudge, '4': DockingJudge}.get(course.config['world.norway_task'][0], NjordJudge)(course)
