"""Hakem: teknenin izinden kapilari, carpmalari, duruslari ve sureyi sayar.

Buradaki siniflar her yarismada aynidir; puanlama rules/ klasorundedir. ROS mesajlarini Referee cevirir. Onu canlida
da kayitta da panel/judge.py besler, bu yuzden ikisinde ayni sonuc cikar.
"""
import math
from collections import deque
from dataclasses import dataclass

import numpy as np

from .geometry import euler

DONE = 'Görev tamamlandı'
BOAT = (-0.465, -0.397, 0.708, 0.385)         # m, ship.urdf'in su ustundeki dis olculeri: x0, y0, x1, y1 (base_link)
VESSEL = (-1.0, -0.54, 1.0, 0.54)             # m, engel teknenin (Otter) dis olculeri


# ---------------------------------------------------------------- geometri
def cross(a, b, c, d):
    """ab ile cd dogru parcalari kesisiyor mu"""
    def turn(p, q, r):
        return (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0])
    return turn(a, b, c) * turn(a, b, d) < 0.0 and turn(c, d, a) * turn(c, d, b) < 0.0


def nearest(line, p):
    """p noktasinin kirik cizgiye uzakligi. line: (n, 2)"""
    a, d = line[:-1], np.diff(line, axis=0)
    s = np.clip(((p - a) * d).sum(1) / np.maximum((d * d).sum(1), 1e-12), 0.0, 1.0)
    return float(np.sqrt(((a + s[:, None] * d - p) ** 2).sum(1).min()))


def inside(ring, p):
    """p noktasi cokgenin icinde mi. ring: (n, 2), son nokta ilkine baglanir"""
    a, b = ring, np.roll(ring, -1, axis=0)
    level = (a[:, 1] > p[1]) != (b[:, 1] > p[1])
    a, b = a[level], b[level]
    return bool(np.count_nonzero(p[0] < a[:, 0] + (p[1] - a[:, 1]) / (b[:, 1] - a[:, 1]) * (b[:, 0] - a[:, 0])) % 2)


def outline(x, y, yaw, box=BOAT):
    """Kutunun koseleri, kapali halka: (5, 2)"""
    c, s, (x0, y0, x1, y1) = math.cos(yaw), math.sin(yaw), box
    return np.array([(x + c * u - s * v, y + s * u + c * v) for u, v in ((x0, y0), (x1, y0), (x1, y1), (x0, y1), (x0, y0))])


def apart(a, b):
    """Iki kapali halkanin arasi, m; ic ice iseler 0"""
    if inside(a[:-1], b[0]) or inside(b[:-1], a[0]):
        return 0.0
    return min(min(nearest(a, p) for p in b), min(nearest(b, p) for p in a))


class Trail(list):
    """Bir teknenin izi. Satirlari: kaynaktaki an, x, y, yon, o sirada sure isliyor muydu"""
    STEP, EVERY = 0.2, 1.0                    # m; s, ize bundan sik eklenmez
    fresh = False                             # son bildirilen yer ize eklendi mi

    def add(self, at, x, y, yaw, counts):
        self.fresh = not self or math.dist(self[-1][1:3], (x, y)) > self.STEP or at - self[-1][0] > self.EVERY
        if self.fresh:
            self.append((at, x, y, yaw, counts))

    def meets(self, older):
        """Yeni bir adim atildiysa, o adim obur teknenin daha once gectigi yolu kesiyor mu"""
        if not self.fresh or len(self) < 2:
            return False
        a, b = (row[1:3] for row in self[-2:])
        return any(cross(a, b, c[1:3], d[1:3]) for c, d in zip(older, older[1:]))

    def until(self, moment):
        """Bir ana kadarki satirlar, (n, 5). None: hepsi"""
        rows = np.array(self, dtype=float).reshape(-1, 5)
        return rows if moment is None else rows[:np.searchsorted(rows[:, 0], moment, side='right')]


def many(count):
    return 'yok' if not count else f'{count} kez'


def metres(value):
    return f'{value:.1f} m' if value < 100 else 'uzak'


@dataclass(frozen=True)
class Gate:
    """Iki samandiranin arasi. left, right: dogru yonde giderken solda ve sagda kalanlar"""
    name: str
    left: tuple
    right: tuple
    SLACK = 0.3                               # m, samandiralar zincirinde bu kadar oynar

    @property
    def center(self):
        return (self.left[0] + self.right[0]) / 2, (self.left[1] + self.right[1]) / 2

    def where(self, a, b):
        """a'dan b'ye giden adim kapiyi dogru yonde kestiyse orta noktaya uzakligi (m, sola arti), yoksa None"""
        (lx, ly), wide = self.left, (self.right[0] - self.left[0], self.right[1] - self.left[1])
        before, after = (-wide[1] * (p[0] - lx) + wide[0] * (p[1] - ly) for p in (a, b))
        if not before < 0.0 <= after:
            return None
        s, width = before / (before - after), math.hypot(*wide)
        along = sum(w * (p + s * (q - p) - o) for w, p, q, o in zip(wide, a, b, self.left)) / width
        return width / 2 - along if -self.SLACK <= along <= width + self.SLACK else None

    def passed(self, a, b):
        return self.where(a, b) is not None

    @property
    def reached(self):
        return f'{self.name} geçildi'


@dataclass(frozen=True)
class Point:
    """GPS noktasi: NEAR kadar yakinindan gecince alinmis sayilir. Sinir bizim secimimiz, kurallar soylemez"""
    name: str
    center: tuple
    NEAR = 2.0                                # m

    def passed(self, a, b):
        return nearest(np.array((a, b), float), np.array(self.center)) <= self.NEAR

    @property
    def reached(self):
        return f'{self.name} noktasına ulaşıldı'


class Corridor:
    """Karsilikli iki samandira sirasinin arasi. left, right: gidis yonunde solda ve sagda sirayla duranlar"""

    def __init__(self, name, left, right):
        self.name, self.sides = name, [np.array(side, float) for side in (left, right)]
        self.ring = np.concatenate((self.sides[0], self.sides[1][::-1]))

    def through_side(self, a, b):
        """a'dan b'ye giden yanlardan birini mi kesti, yoksa ucundan mi cikti"""
        return any(cross(a, b, c, d) for side in self.sides for c, d in zip(side, side[1:]))


class Exit:
    """Parkurdan bir cikis"""

    def __init__(self, corridor, t):
        self.corridor, self.began, self.long = corridor, t, False


class Border:
    """Art arda gelen koridorlardan cikislari sayar"""
    EDGE = 0.3                                # m, siniri bu kadar asinca cikmis sayilir: samandiralar zincirinde oynar

    def __init__(self, corridors, long=math.inf):
        """long: s; bundan uzun suren cikis isaretlenir"""
        self.corridors, self.long = corridors, long
        self.exits, self.outside = [], False
        self._zone, self._last = None, None   # icinde bulunulan koridor ve icerideki son yer

    def step(self, t, p):
        """Teknenin yeni yeri. Bir sey olduysa ('out' | 'back' | 'long', koridor), yoksa None"""
        zone = next((c for c in self.corridors if inside(c.ring, p)), None)
        if zone is not None:
            back, self.outside = self.outside, False
            self._zone, self._last = zone, p
            return ('back', zone) if back else None
        if self.outside:
            exit_ = self.exits[-1]
            if not exit_.long and t - exit_.began > self.long:
                exit_.long = True
                return 'long', exit_.corridor
        elif self._zone is not None and min(nearest(s, np.array(p)) for s in self._zone.sides) > self.EDGE:
            left, self._zone = self._zone, None
            if left.through_side(self._last, p):               # ucundan cikmak parkuru bitirmek ya da geri donmektir
                self.exits.append(Exit(left, t))
                self.outside = True
                return 'out', left
        return None


# ---------------------------------------------------------------- sonuc
@dataclass(frozen=True)
class Event:
    time: float                               # s, denemenin basindan
    at: float                                 # s, verinin geldigi kaynagin saati: kayitta o ana gidilebilir
    kind: str                                 # 'good', 'bad' ya da 'info'
    text: str
    x: float
    y: float


@dataclass(frozen=True)
class Line:
    """Puan cizelgesinin bir satiri"""
    label: str
    value: str = ''                           # olculen
    points: float = None                      # None: henuz belli degil
    most: float = None                        # None: puani juri verir ya da kurallar bir puan soylemez
    note: str = ''                            # neye gore olculdu


@dataclass(frozen=True)
class Table:
    """Cizelgenin bir bolumu"""
    title: str
    lines: tuple
    counts: bool = True                       # puani toplama giriyor mu
    note: str = ''

    @property
    def points(self):
        return sum(line.points or 0.0 for line in self.lines)

    @property
    def most(self):
        return sum(line.most or 0.0 for line in self.lines)


# ---------------------------------------------------------------- hakem
COLORS = {'yesil': 'yeşil', 'turuncu': 'turuncu', 'sari': 'sarı', 'kirmizi': 'kırmızı', 'siyah': 'siyah', 'koyu_yesil': 'yeşil', 'dogu': 'doğu',
          'bati': 'batı', 'kuzey': 'kuzey', 'guney': 'güney', 'nokta': 'küçük'}
SIGNS = {'kirmizi_hilal': 'kırmızı hilal', 'kirmizi_yildiz': 'kırmızı yıldız', 'yesil_carpi': 'yeşil çarpı',
         'siyah_carpi': 'siyah çarpı'}
SOLIDS = {'iskele': 'iskele', 'otter': 'engel tekne', 'itu': 'kıyı', 'lake': 'dip'}


def called(name):
    """Gazebo modelinin okunur adi: samandira_06_yesil -> yeşil şamandıra 6"""
    head, *rest = name.split('_')
    kind = '_'.join(r for r in rest if not r.isdigit())
    if head == 'samandira':
        return f'{COLORS.get(kind, kind)} şamandıra {next((int(r) for r in rest if r.isdigit()), 0)}'
    if head == 'levha':
        return f'{SIGNS.get(kind, kind)} levhası'
    return f'{COLORS.get(kind, kind)} gemi' if head == 'gemi' else SOLIDS.get(head, name)


class Hit:
    """Bir cisme bir carpma. Dalgada tekne cisme degip degip ayrilir; GAP'ten kisa aralar ayni carpmanin icindedir"""
    GAP = 2.0                                 # s

    def __init__(self, name, t):
        self.name, self.first, self.last = name, t, t

    @property
    def lasted(self):
        return self.last - self.first


class Judge:
    """Bir denemenin hakemi. t: simulasyon saati (s), konumlar dunya ekseninde (m)"""
    LIMIT = math.inf                          # s, yarismanin verdigi sure
    STILL = 0.1                               # m/s, bundan yavassa duruyordur
    TIPPED = 1.0                              # s, bu kadar ters durursa devrilmistir

    def __init__(self, course):
        self.course = course
        self.began = self.ended = None        # motorlarin ilk dondugu ve denemenin bittigi an
        self.reason = ''                      # neden bitti
        self.now, self.at = None, 0.0         # son konumun ani; kaynaktaki ani
        self.start, self.place, self.yaw, self.speed = None, None, 0.0, 0.0
        self.track, self.wake = Trail(), Trail()               # teknenin ve engel teknenin izi
        self.events, self.hits = [], []       # olaylar; carpmalar
        self.top = self.pause = 0.0           # en yuksek hiz (m/s); en uzun durus (s)
        self.upset = False                    # devrildi mi
        self.felt = False                     # temas bilgisi geliyor mu; gelmiyorsa carpma sayilamaz
        self.vessel = None                    # engel teknenin yeri: x, y, yaw
        # Alt siniflarin doldurduklari; harita da bunlari cizer
        self.gates, self.spots, self.done = [], [], set()      # kapilar; noktalar ve yanasma yerleri; gecilenler
        self.border = Border(())
        self.goal = None                      # aranan hedefin model adi
        self._recent, self._stopped, self._over_since = deque(), None, None

    # ------------------------------------------------------------ girdiler
    def move(self, t, x, y, yaw, up=1.0):
        """up: teknenin yukari ekseninin dunyadaki dusey bileseni; eksiyse tekne ters"""
        old, self.now, self.place, self.yaw = self.place, t, (x, y), yaw
        self.start = self.start or (x, y)
        self._recent.append((t, x, y))
        while t - self._recent[0][0] > 0.5:
            self._recent.popleft()
        t0, x0, y0 = self._recent[0]
        self.speed = math.hypot(x - x0, y - y0) / (t - t0) if t > t0 else 0.0
        if self.began is None and math.dist(self.start, (x, y)) > 1.0:
            self.power(t)                     # motor bilgisi gelmese de yola cikmis
        self.track.add(self.at, x, y, yaw, self.running)
        if not self.running or old is None:
            return
        self.top = max(self.top, self.speed)
        self._watch_stops(t)
        self._moved(t, old, (x, y))
        self._watch_tilt(t, up)
        if self.running and self.elapsed >= self.LIMIT:
            self.note('info', 'Süre doldu')
            self.finish('Süre doldu')

    def _watch_tilt(self, t, up):
        if up > 0.0:
            self._over_since = None
        elif self._over_since is None:
            self._over_since = t
        elif self.running and t - self._over_since > self.TIPPED:
            self.upset = True
            self.note('bad', 'Tekne devrildi')
            self.finish('Tekne devrildi')

    def _watch_stops(self, t):
        if self.speed >= self.STILL or self.waiting():
            self._stopped = None
        elif self._stopped is None:
            self._stopped = t
        else:
            self.pause = max(self.pause, t - self._stopped)

    def power(self, t):
        """Pervaneler donuyor: sure ilkinde baslar"""
        if self.began is None:
            self.began = t
            self.note('info', 'Süre başladı')

    def touch(self, t, names):
        """names: o an degdigi modeller. Temas surdukce arada bir yinelenmelidir"""
        if not self.running:
            return
        for name in names:
            hit = next((h for h in reversed(self.hits) if h.name == name and t - h.last <= Hit.GAP), None)
            if hit is None:
                hit = Hit(name, t)
                self.hits.append(hit)
                self._struck(hit)
            hit.last = max(hit.last, t)

    def meet(self, t, x, y, yaw):
        """Engel teknenin yeri"""
        self.vessel = x, y, yaw
        self.wake.add(self.at, x, y, yaw, self.running)

    # ------------------------------------------------------------ yarismalarin doldurdugu yerler
    def _moved(self, t, a, b):
        """Tekne a'dan b'ye geldi"""

    def _struck(self, hit):
        self.note('bad', f'Çarpma: {called(hit.name)}')

    def waiting(self):
        """Tekne su an gorevi geregi mi duruyor"""
        return False

    def tables(self):
        """Puan cizelgesi: [Table]"""
        return []

    # ------------------------------------------------------------ sonuc
    @property
    def running(self):
        return self.began is not None and self.ended is None

    @property
    def elapsed(self):
        if self.began is None:
            return 0.0
        return (self.now if self.ended is None else self.ended) - self.began

    @property
    def points(self):
        return sum(table.points for table in self.tables() if table.counts)

    @property
    def most(self):
        return sum(table.most for table in self.tables())

    def touches(self, count):
        """Cizelgeye yazilacak carpma sayisi"""
        return many(count) if self.felt else 'bilinmiyor'

    def note(self, kind, text):
        self.events.append(Event(self.elapsed, self.at, kind, text, *(self.place or (math.nan, math.nan))))

    def finish(self, reason):
        if self.ended is None:
            self.ended, self.reason = self.now, reason


class Referee:
    """ROS mesajlarini hakeme cevirir; tekne basa alininca yeni bir deneme acar"""
    JUMP = 3.0                                # m; iki konumun arasi, gecen her saniye icin de bu kadar artar
    TURNING = 1.0                             # rad/s, pervane bundan hizliysa donuyordur

    def __init__(self, course, make):
        """make: course -> Judge"""
        self.course, self.make = course, make
        self.attempts = [make(course)]        # sonuncusu suren deneme
        self.odom = '/raw/odom' if course.config['world.sensor_effects'] else '/odom'
        self.handlers = {self.odom: self._odom, '/raw/contacts': self._contacts, '/joint_states': self._joints,
                         '/raw/otter/odom': self._vessel}

    @property
    def judge(self):
        return self.attempts[-1]

    def feed(self, at, name, message):
        """at: mesajin kaynaktaki ani"""
        self.judge.at = at
        self.handlers[name](message)

    def _odom(self, message):
        t, (x, y, yaw), q = seconds(message), place(message), message.pose.pose.orientation
        judge = self.judge
        if judge.now is not None and (t < judge.now or math.dist(judge.place, (x, y)) > self.JUMP * (1 + t - judge.now)):
            if judge.began is None:           # hic yola cikmamis: deneme sayilmaz
                self.attempts.pop()
            judge.finish('Yarıda kaldı')
            self.attempts.append(self.make(self.course))
            self.judge.at = judge.at
        self.judge.move(t, x, y, yaw, 1.0 - 2.0 * (q.x ** 2 + q.y ** 2))

    def _contacts(self, message):
        self.judge.felt = True
        self.judge.touch(seconds(message), [c.collision2.name for c in message.contacts])

    def _joints(self, message):
        speeds = [abs(v) for name, v in zip(message.name, message.velocity) if 'prop' in name]
        if max(speeds, default=0.0) > self.TURNING and self.judge.now is not None:
            self.judge.power(self.judge.now)

    def _vessel(self, message):
        self.judge.meet(seconds(message), *place(message))


def seconds(message):
    return message.header.stamp.sec + 1e-9 * message.header.stamp.nanosec


def place(message):
    pose = message.pose.pose
    return pose.position.x, pose.position.y, euler(pose.orientation)[2]
