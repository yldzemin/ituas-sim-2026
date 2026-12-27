"""Topiclerin gorsel hali: kamera goruntusu, lidar, gidilen yol ve zaman grafigi

Yeni bir mesaj turunu gostermek icin View'dan bir sinif turetip en alttaki VIEWS listesine ekleyin.
VIEWS'de olmayan turlerin de alanlari ve grafikleri gorunur.
"""
import math
from collections import deque

import numpy as np
from PyQt5.QtCore import QPointF, QRectF, Qt, pyqtSignal
from PyQt5.QtGui import QColor, QFont, QFontMetricsF, QImage, QLinearGradient, QPainter, QPen, QPolygonF
from PyQt5.QtWidgets import QPlainTextEdit, QWidget

from .. import images
from ..geometry import EARTH, euler
from .live import BOAT, FAINT, TEXT, draw_boat

SURFACE, GRID = QColor('#11161b'), QColor('#26313a')
# Bu sira koyu zeminde ve renk korlugunde komsu cizgileri ayirt ettirir; degistirirken yeniden sinayin
SERIES = [QColor(c) for c in ('#338ced', '#e76624', '#00a888', '#d28e05', '#e24d8b', '#0aac23', '#9887ef', '#eb6263')]
# Derinlik: yakin acik, uzak koyu, tek renk
DEPTH = ('#cce3fd', '#9dc8f7', '#6aabf1', '#338ced', '#2370cd', '#1757ac')
RAMP = np.array([[np.interp(i, np.linspace(0, 255, len(DEPTH)), [QColor(c).getRgb()[k] for c in DEPTH])
                  for k in range(3)] for i in range(256)]).astype(np.uint8)
ROUND = (1, 2, 5, 10, 20, 50, 100, 200, 500, 1000)            # m, olcek secenekleri
MOMENTS = (0.01, 0.02, 0.05, 0.1, 0.2, 0.5, 1, 2, 5, 10, 30, 60, 120, 300, 600, 1800, 3600)      # s, eksen araliklari


def nice(span, count):
    """span'i yaklasik count parcaya bolen yuvarlak adim (1, 2 ya da 5 x 10^n)"""
    raw = span / count
    power = 10.0 ** math.floor(math.log10(raw))
    return next(m for m in (1, 2, 5, 10) if m * power > raw * 0.999) * power


def marks(low, high, step):
    return step * np.arange(math.ceil(low / step - 1e-9), math.floor(high / step + 1e-9) + 1)


def label(value, step):
    if abs(value) >= 1e6 or step < 1e-4:
        return f'{value:.3g}'
    return f'{value + 0.0:.{max(0, -math.floor(math.log10(step) + 1e-9))}f}'


def lap(seconds, digits=0):
    """Gecen sure: 2:05, 1:02:05 ya da digits=1 ile 2:05.3"""
    whole, part = divmod(int(max(0.0, seconds) * 10 ** digits + 1e-6), 10 ** digits)
    minutes, text = whole // 60, f'{whole % 60:02d}' + (f'.{part:0{digits}d}' if digits else '')
    return f'{minutes // 60}:{minutes % 60:02d}:{text}' if minutes >= 60 else f'{minutes}:{text}'


def thin(values, room):
    """Cizilecek noktalarin siralari. Cok nokta varsa her dilimin en kucugu ve en buyugu: tepeler kaybolmaz"""
    size = len(values) // room + 1
    if size <= 2:
        return np.arange(len(values))
    whole = len(values) // size * size
    rows, first = values[:whole].reshape(-1, size), np.arange(0, whole, size)
    low = np.where(np.isnan(rows), np.inf, rows).argmin(axis=1)
    high = np.where(np.isnan(rows), -np.inf, rows).argmax(axis=1)
    return np.unique(np.concatenate((first + low, first + high, np.arange(whole, len(values)))))


def polygon(x, y):
    points = QPolygonF(len(x))
    memory = points.data()
    memory.setsize(16 * len(x))
    np.frombuffer(memory, np.float64)[:] = np.column_stack((x, y)).ravel()
    return points


def draw_line(g, color, x, y):
    """2 piksellik cizgi, gecersiz noktalarda kopar. Yan yana iki ince cizgi, tek kalin cizgiden 45 kat hizli cizilir"""
    good = np.isfinite(x) & np.isfinite(y)
    g.setPen(QPen(color, 1))
    for part in np.split(np.arange(len(x)), np.flatnonzero(good[1:] != good[:-1]) + 1):
        if part.size > 1 and good[part[0]]:
            for shift in (-0.35, 0.35):
                g.drawPolyline(polygon(x[part] + shift, y[part] + shift))


def draw_dot(g, color, x, y, radius=4.5):
    g.setPen(QPen(SURFACE, 2))
    g.setBrush(color)
    g.drawEllipse(QPointF(x, y), radius, radius)


class Canvas(QWidget):
    """Koyu zeminli cizim alani; farenin yerini bilir"""

    def __init__(self):
        super().__init__()
        self.mouse = None
        self.setMouseTracking(True)

    def mouseMoveEvent(self, event):
        self.mouse = event.localPos()
        self.update()

    def leaveEvent(self, event):
        self.mouse = None
        self.update()

    def paintEvent(self, event):
        g = QPainter(self)
        g.fillRect(self.rect(), SURFACE)
        g.setRenderHint(QPainter.Antialiasing)
        g.setFont(QFont(self.font().family(), 9))
        self.paint(g)

    def paint(self, g):
        raise NotImplementedError


class View(Canvas):
    """Bir mesaj turunun gorsel hali; altinda tek satir aciklama vardir"""
    FOOT = 26

    def __init__(self):
        super().__init__()
        self.setMinimumSize(160, 120)

    def feed(self, stamp, message):
        """Gelen her mesaj icin cagrilir; cizim ayri yapilir"""
        raise NotImplementedError

    def reset(self):
        """Kayitta baska bir ana atlandi: biriken varsa silinir"""

    def caption(self, g, text):
        g.setPen(TEXT)
        g.drawText(QRectF(10, self.height() - self.FOOT, self.width() - 20, self.FOOT), Qt.AlignVCenter, text)


class Picture:
    """Goruntu mesajini QImage'a cevirir; derinlik goruntusunun uzakliklarini da saklar"""

    def __init__(self):
        self.image, self.text = QImage(), ''  # image bossa text nedenini yazar
        self.depth, self.far = None, 1.0      # m; far: renk olceginin sonu

    def read(self, message):
        self.depth = None
        kind = getattr(message, 'encoding', None) or getattr(message, 'format', '')            # format: CompressedImage
        pixels = self._depth(message) if getattr(message, 'encoding', '') in images.DEPTHS else images.rgb(message)
        if pixels is None:
            self.image, self.text = QImage(), f'"{kind}" kodlaması gösterilemiyor'
            return
        pixels = np.ascontiguousarray(pixels)
        h, w = pixels.shape[:2]
        self.image = QImage(pixels.data, w, h, 3 * w, QImage.Format_RGB888).copy()
        self.text = f'{w} × {h}, {kind}'

    def _depth(self, message):
        self.depth = images.depth(message)
        good = np.isfinite(self.depth)
        some = self.depth[::4, ::4][good[::4, ::4]]            # olcegi tek tuk uzak piksel belirlemesin
        self.far = next((r for r in ROUND if r >= np.percentile(some, 95)), ROUND[-1]) if some.size else 1
        pixels = RAMP[np.clip(255 * np.where(good, self.depth, 0.0) / self.far, 0, 255).astype(np.uint8)]
        pixels[~good] = SURFACE.getRgb()[:3]
        return pixels


class ImageView(View):
    """Kamera ve derinlik goruntusu"""

    def __init__(self):
        super().__init__()
        self.picture = Picture()

    def feed(self, stamp, message):
        self.picture.read(message)

    def paint(self, g):
        image, depth, text = self.picture.image, self.picture.depth, self.picture.text
        if not image.isNull():
            w, h = image.width(), image.height()
            scale = min(self.width() / w, (self.height() - self.FOOT) / h)
            area = QRectF((self.width() - scale * w) / 2, 0, scale * w, scale * h)
            g.setRenderHint(QPainter.SmoothPixmapTransform)
            g.drawImage(area, image)
            if depth is not None:
                self._legend(g)
                if self.mouse is not None and area.contains(self.mouse):
                    value = depth[min(h - 1, int((self.mouse.y() - area.top()) / scale)),
                                  min(w - 1, int((self.mouse.x() - area.left()) / scale))]
                    text = f'{value:.2f} m' if np.isfinite(value) else 'ölçüm yok'
        self.caption(g, text)

    def _legend(self, g):
        bar = QRectF(self.width() - 180, self.height() - self.FOOT / 2 - 4, 120, 8)
        fill = QLinearGradient(bar.topLeft(), bar.topRight())
        for i, color in enumerate(DEPTH):
            fill.setColorAt(i / (len(DEPTH) - 1), QColor(color))
        g.fillRect(bar, fill)
        g.setPen(FAINT)
        g.drawText(QRectF(bar.left() - 48, bar.top() - 6, 40, 20), Qt.AlignRight | Qt.AlignVCenter, '0 m')
        g.drawText(QRectF(bar.right() + 8, bar.top() - 6, 52, 20), Qt.AlignLeft | Qt.AlignVCenter, f'{self.picture.far} m+')


class ScanView(View):
    """Lidara yukaridan bakis: teknenin onu yukarida. Fare tekerlegi olcegi degistirir"""

    def __init__(self):
        super().__init__()
        self.ranges = self.angles = np.zeros(0)
        self.total, self.level = 0, None                      # level: secilen olcegin ROUND icindeki sirasi

    def feed(self, stamp, message):
        ranges = np.array(message.ranges, np.float64)
        angles = message.angle_min + message.angle_increment * np.arange(ranges.size)
        good = np.isfinite(ranges) & (ranges >= message.range_min) & (ranges <= message.range_max)
        self.ranges, self.angles, self.total = ranges[good], angles[good], ranges.size
        if self.level is None:
            self.level = next((i for i, r in enumerate(ROUND) if r >= message.range_max), len(ROUND) - 1)

    def wheelEvent(self, event):
        if self.level is not None:
            self.level = max(0, min(len(ROUND) - 1, self.level + (-1 if event.angleDelta().y() > 0 else 1)))
            self.update()

    @staticmethod
    def bearing(angle):
        degrees = math.degrees(math.atan2(math.sin(angle), math.cos(angle)))
        return f'{abs(degrees):.0f}° {"solda" if degrees > 0 else "sağda"}'

    def paint(self, g):
        if self.level is None:
            return
        limit = ROUND[self.level]
        radius = min(self.width(), self.height() - self.FOOT) / 2 - 18
        c, scale = QPointF(self.width() / 2, (self.height() - self.FOOT) / 2), radius / limit
        g.setPen(QPen(GRID, 1))
        g.drawLine(c - QPointF(radius, 0), c + QPointF(radius, 0))
        g.drawLine(c - QPointF(0, radius), c + QPointF(0, radius))
        for ring in range(1, 5):
            r = ring * radius / 4
            g.setPen(QPen(GRID, 1))
            g.drawEllipse(c, r, r)
            if radius > 100 or ring % 2 == 0:                  # kucuk pencerede yazilar ust uste binmesin
                g.setPen(FAINT)
                g.drawText(QPointF(c.x() + 0.707 * r + 3, c.y() - 0.707 * r - 3), f'{ring * limit / 4:g} m')
        g.setPen(FAINT)
        for x, y, name in ((0, -1, 'ön'), (-1, 0, 'sol'), (1, 0, 'sağ')):
            g.drawText(QRectF(c.x() + x * (radius + 10) - 14, c.y() + y * (radius + 9) - 8, 28, 16), Qt.AlignCenter, name)
        near = self.ranges <= limit
        x = c.x() - scale * self.ranges[near] * np.sin(self.angles[near])
        y = c.y() - scale * self.ranges[near] * np.cos(self.angles[near])
        g.setPen(QPen(SERIES[0], 4, Qt.SolidLine, Qt.RoundCap))
        g.drawPoints(polygon(x, y))
        draw_boat(g, c, math.pi / 2)
        text = f'{self.total} ışının {self.ranges.size} tanesi bir şeye çarptı'
        if x.size:
            pointed = self.mouse is not None
            i = (np.argmin((x - self.mouse.x()) ** 2 + (y - self.mouse.y()) ** 2) if pointed
                 else np.argmin(self.ranges[near]))
            g.setPen(QPen(TEXT, 1.5))
            g.setBrush(Qt.NoBrush)
            g.drawEllipse(QPointF(x[i], y[i]), 7, 7)
            text = (f'{"Seçilen nokta" if pointed else text + ". En yakını"} {self.ranges[near][i]:.2f} m, '
                    f'{self.bearing(self.angles[near][i])}')
        self.caption(g, text)


class TrackView(View):
    """Gidilen yol, yukaridan: sag +x (dogu), yukari +y (kuzey)"""
    CLOSER, SILENCE = 0.1, 2.0                # m, bundan yakin nokta eklenmez; s, bundan uzun susmada cizgi kopar

    def __init__(self):
        super().__init__()
        self.reset()

    def reset(self):
        self.points = deque(maxlen=6000)
        self.origin, self.start, self.yaw, self.stamp, self.here = None, None, None, None, (math.nan, math.nan)

    def feed(self, stamp, message):
        if hasattr(message, 'latitude'):
            here = self._from_gps(message)
        else:
            pose = getattr(message.pose, 'pose', message.pose)
            here, self.yaw = (pose.position.x, pose.position.y), euler(pose.orientation)[2]
        if not all(abs(v) < 1e100 for v in here):              # nan, inf ya da cizilemeyecek kadar buyuk
            here = math.nan, math.nan
        if self.stamp is not None and stamp - self.stamp > self.SILENCE:
            self.points.append((math.nan, math.nan))
        self.stamp, self.here = stamp, here
        if self.start is None and math.isfinite(here[0]):
            self.start = here
        if not self.points or not math.dist(self.points[-1], here) < self.CLOSER:           # nan: her zaman ekler
            self.points.append(here)

    def _from_gps(self, fix):
        if fix.status.status < 0 or not math.isfinite(fix.latitude) or not math.isfinite(fix.longitude):
            return math.nan, math.nan
        if self.origin is None:
            self.origin = fix.latitude, fix.longitude
        north, east = (math.radians(v - o) * EARTH for v, o in zip((fix.latitude, fix.longitude), self.origin))
        return east * math.cos(math.radians(self.origin[0])), north

    def paint(self, g):
        if self.stamp is None:
            return
        h = self.height() - self.FOOT
        track = np.array([*self.points, self.here])
        good = track[np.isfinite(track[:, 0])]
        if not good.size:
            self.caption(g, 'Konum yok')
            return
        low, high = good.min(axis=0), good.max(axis=0)
        scale = min(self.width() / max(5.0, 1.25 * (high[0] - low[0])), h / max(5.0, 1.25 * (high[1] - low[1])))
        middle = (low + high) / 2
        x = self.width() / 2 + scale * (track[:, 0] - middle[0])
        y = h / 2 - scale * (track[:, 1] - middle[1])
        step = nice(self.width() / scale, self.width() / 90)
        for value in marks(middle[0] - self.width() / 2 / scale, middle[0] + self.width() / 2 / scale, step):
            px = self.width() / 2 + scale * (value - middle[0])
            g.setPen(QPen(GRID, 1))
            g.drawLine(QPointF(px, 0), QPointF(px, h))
            if px < self.width() - 50:
                g.setPen(FAINT)
                g.drawText(QPointF(px + 4, h - 5), f'{label(value, step)} m')
        for value in marks(middle[1] - h / 2 / scale, middle[1] + h / 2 / scale, step):
            py = h / 2 - scale * (value - middle[1])
            g.setPen(QPen(GRID, 1))
            g.drawLine(QPointF(0, py), QPointF(self.width(), py))
            if py < h - 24:                   # kosede yatay eksenin yazisiyla cakismasin
                g.setPen(FAINT)
                g.drawText(QPointF(6, py - 4), f'{label(value, step)} m')
        draw_line(g, SERIES[0], x, y)
        start = QPointF(self.width() / 2 + scale * (self.start[0] - middle[0]), h / 2 - scale * (self.start[1] - middle[1]))
        g.setPen(QPen(FAINT, 1.5))
        g.setBrush(SURFACE)
        g.drawEllipse(start, 4, 4)
        if not math.isfinite(self.here[0]):
            self.caption(g, 'Konum kayboldu')
            return
        if math.hypot(x[-1] - start.x(), y[-1] - start.y()) > 30:
            g.drawText(start + QPointF(9, 4), 'başlangıç')
        if self.yaw is None:
            draw_dot(g, SERIES[0], x[-1], y[-1])
            self.caption(g, f'İlk konuma göre {self.here[0]:+.2f} m doğu, {self.here[1]:+.2f} m kuzey')
        else:
            draw_boat(g, QPointF(x[-1], y[-1]), self.yaw)
            self.caption(g, f'x {self.here[0]:.2f} m, y {self.here[1]:.2f} m, yön {math.degrees(self.yaw):.0f}°')


class TextView(QPlainTextEdit):
    """Metin mesajinin tamami (robot_description, JSON durum mesajlari)"""

    def __init__(self):
        super().__init__(readOnly=True)
        self.setFont(QFont('monospace', 9))
        self.shown = None

    def feed(self, stamp, message):
        if message.data != self.shown:
            self.shown = message.data
            self.setPlainText(message.data)

    def reset(self):
        pass


class Chart(Canvas):
    """Ayni gruptaki alanlarin son 20 saniyesi. Fare ustundeyken basliktaki degerler o anindir"""
    SPAN, LEFT, RIGHT, FOOT = 20.0, 62, 14, 22

    def __init__(self, title, unit=''):
        super().__init__()
        self.title, self.unit, self.lines = f'{title} ({unit})' if unit else title, unit, []
        self.now, self.span = 0.0, self.SPAN                   # sag kenarin ani; cizilen sure, s
        self.setMinimumHeight(118)

    def show_lines(self, now, lines):
        """lines: (ad, SERIES sirasi, anlar, degerler)"""
        self.now, self.lines = now, lines
        self.update()

    def moment(self, x):
        """Ekrandaki x'in ani; cizimin disindaysa None"""
        right, width = self.width() - self.RIGHT, self.width() - self.LEFT - self.RIGHT
        return self.now - (right - x) * self.span / width if self.LEFT <= x <= right else None

    def _cursor(self):
        """Basliga degerleri yazilacak an: farenin en yakinindaki olcum. None: en son gelenler"""
        aim = self.moment(self.mouse.x()) if self.mouse is not None else None
        stamps = np.concatenate([t for _, _, t, _ in self.lines] or [np.zeros(0)])
        return None if aim is None or not stamps.size else stamps[np.argmin(np.abs(stamps - aim))]

    def _breaks(self, t, y):
        """Cizginin koptugu yerler: veri kesilmis ya da aci 180'den -180'e gecmis"""
        gap = np.diff(t)
        if not gap.size:
            return np.zeros(0, int)
        turned = (self.unit == '°') & (np.abs(np.diff(y)) > 180)
        return np.flatnonzero((gap > max(0.5, 4 * np.median(gap))) | turned) + 1

    def _visible(self, width):
        """Cizilecek cizgiler, kopan yerlerine nan konmus: (SERIES sirasi, anlar, degerler)"""
        out = []
        for _, k, t, y in self.lines:
            y = np.where(np.isfinite(y), y, math.nan)
            holes = self._breaks(t, y)
            out.append((k, np.insert(t, holes, math.nan), np.insert(y, holes, math.nan)))
        return out

    def paint(self, g):
        right, width = self.width() - self.RIGHT, self.width() - self.LEFT - self.RIGHT
        lines, cursor = self._visible(width), self._cursor()
        picked = [(name, SERIES[k], *self._at(t, y, cursor)) for name, k, t, y in self.lines]
        plot = QRectF(self.LEFT, self._header(g, picked), width, 0)
        plot.setBottom(self.height() - self.FOOT)
        values = np.concatenate([y[np.isfinite(y)] for _, _, y in lines] or [np.zeros(0)])
        low, high = (float(values.min()), float(values.max())) if values.size else (0.0, 1.0)
        span = max(high - low, 0.01 * abs(high))
        step = nice(span if span > 1e-12 else 1.0, max(2, plot.height() / 34))
        low, high = step * math.floor(low / step), step * math.ceil(high / step)
        if high - low < step:
            low, high = low - step, high + step
        sx, sy = width / self.span, plot.height() / (high - low)
        for value in marks(low, high, step):
            y = plot.bottom() - sy * (value - low)
            g.setPen(QPen(GRID, 1))
            g.drawLine(QPointF(plot.left(), y), QPointF(right, y))
            g.setPen(FAINT)
            g.drawText(QRectF(0, y - 8, self.LEFT - 7, 16), Qt.AlignRight | Qt.AlignVCenter, label(value, step))
        self._time_axis(g, plot, sx)
        g.setClipRect(plot.adjusted(0, -2, 1, 2))
        for k, t, y in lines:
            draw_line(g, SERIES[k], right - sx * (self.now - t), plot.bottom() - sy * (y - low))
        g.setClipping(False)
        if cursor is not None and self.now - self.span <= cursor <= self.now:
            x = right - sx * (self.now - cursor)
            g.setPen(QPen(FAINT, 1))
            g.drawLine(QPointF(x, plot.top()), QPointF(x, plot.bottom()))
            for _, color, stamp, value in picked:
                if math.isfinite(value):
                    draw_dot(g, color, right - sx * (self.now - stamp), plot.bottom() - sy * (value - low), 4)

    def _time_axis(self, g, plot, sx):
        """sx: bir saniyenin pikseli"""
        for ago in range(0, int(self.span) + 1, 5):
            box = QRectF(plot.right() - sx * ago - 40, plot.bottom() + 5, 80 if ago else 40 + self.RIGHT, 16)
            g.drawText(box, Qt.AlignCenter if ago else Qt.AlignRight, f'-{ago} s' if ago else 'şimdi')

    @staticmethod
    def _at(t, y, cursor):
        """Imlecin altindaki, imlec yoksa en son deger"""
        if not len(t):
            return math.nan, math.nan
        i = len(t) - 1 if cursor is None else np.argmin(np.abs(t - cursor))
        return t[i], y[i]

    def _header(self, g, picked):
        """Baslik ve renk anahtari; sigmayan alt satira iner. Cizimin ust sinirini verir"""
        bold, plain = QFont(g.font()), QFont(g.font())
        bold.setWeight(QFont.DemiBold)
        measure = QFontMetricsF(plain)
        g.setFont(bold)
        g.setPen(TEXT)
        g.drawText(QPointF(10, 17), self.title)
        x, y = 10 + QFontMetricsF(bold).horizontalAdvance(self.title) + 22, 17.0
        g.setFont(plain)
        for name, color, _, value in picked:
            number = f'{value:.4g}' if abs(value) < 1e4 else label(value, 1)
            wide = 22 + measure.horizontalAdvance(name) + 7 + max(measure.horizontalAdvance('-0.0000'),
                                                                 measure.horizontalAdvance(number)) + 18
            if x + wide > self.width() and x > 10:
                x, y = 10.0, y + 17
            g.setPen(QPen(color, 2))
            g.drawLine(QPointF(x, y - 4), QPointF(x + 15, y - 4))
            g.setPen(FAINT)
            g.drawText(QPointF(x + 22, y), name)
            g.setPen(TEXT)
            g.drawText(QPointF(x + 29 + measure.horizontalAdvance(name), y), number)
            x += wide
        return y + 12


class LogChart(Chart):
    """Kaydin bastan sona grafigi. Ayni kaydin grafiklerinin penceresi, konumu ve imleci ortaktir"""
    windowed = pyqtSignal(float, float)       # istenen pencerenin basi ve sonu, s
    sought, hovered = pyqtSignal(float), pyqtSignal(object)    # tiklanan an; farenin altindaki an ya da None

    def __init__(self, title, unit=''):
        super().__init__(title, unit)
        self.position, self.hover, self.holes = 0.0, None, []
        self.grip, self.dragged = None, False                  # basilan yer; basildigindan beri suruklendi mi

    def set_lines(self, lines):
        """lines: (ad, SERIES sirasi, anlar, degerler), kaydin tamami"""
        self.lines = [(name, k, t, np.where(np.isfinite(y), y, math.nan)) for name, k, t, y in lines]
        self.holes = [self._breaks(t, y) for _, _, t, y in self.lines]
        self.update()

    def show_window(self, start, end, position, hover):
        self.now, self.span, self.position, self.hover = end, end - start, position, hover
        self.update()

    def _cursor(self):
        return self.position if self.hover is None else self.hover

    def _visible(self, width):
        out = []
        for (_, k, t, y), holes in zip(self.lines, self.holes):
            a, b = np.searchsorted(t, (self.now - self.span, self.now))
            a, b = max(0, a - 1), min(len(t), b + 1)           # cizgi kenara kadar surer
            kept = a + thin(y[a:b], max(100, 2 * int(width)))
            cuts = np.unique(np.searchsorted(kept, holes[(holes > a) & (holes < b)]))
            out.append((k, np.insert(t[kept], cuts, math.nan), np.insert(y[kept], cuts, math.nan)))
        return out

    def _time_axis(self, g, plot, sx):
        step = next((s for s in MOMENTS if s * sx > 70), MOMENTS[-1])
        digits = max(0, -math.floor(math.log10(step) + 1e-9))
        for value in marks(self.now - self.span, self.now, step):
            x = plot.right() - sx * (self.now - value)
            if self.hover is None or abs(value - self.hover) * sx > 60:       # imlecin aniyla ust uste binmesin
                g.drawText(QRectF(x - 40, plot.bottom() + 5, 80, 16), Qt.AlignCenter, lap(value, digits))
        for value, color in ((self.position, BOAT), (self.hover, TEXT)):
            if value is None or not self.now - self.span <= value <= self.now:
                continue
            x = plot.right() - sx * (self.now - value)
            g.setPen(QPen(color, 1.5))
            if value is self.hover:
                box = QRectF(min(x - 40, self.width() - 80), plot.bottom() + 5, 80, 16)
                g.drawText(box, Qt.AlignCenter, lap(value, max(1, digits)))
            else:
                g.drawLine(QPointF(x, plot.top()), QPointF(x, plot.bottom()))

    # ------------------------------------------------------------ fare
    def mousePressEvent(self, event):
        self.grip, self.dragged = event.localPos().x(), False

    def mouseMoveEvent(self, event):
        super().mouseMoveEvent(event)
        x = event.localPos().x()
        if event.buttons() & Qt.LeftButton and self.grip is not None:
            if self.dragged or abs(x - self.grip) > 4:
                self.dragged = True
                shift = (self.grip - x) * self.span / (self.width() - self.LEFT - self.RIGHT)
                self.grip = x
                self.windowed.emit(self.now - self.span + shift, self.now + shift)
        self.hovered.emit(self.moment(x))

    def leaveEvent(self, event):
        super().leaveEvent(event)
        self.hovered.emit(None)

    def mouseReleaseEvent(self, event):
        moment = self.moment(event.localPos().x())
        if self.grip is not None and not self.dragged and moment is not None:
            self.sought.emit(moment)
        self.grip = None

    def mouseDoubleClickEvent(self, event):
        self.grip = None
        self.windowed.emit(-math.inf, math.inf)

    def wheelEvent(self, event):
        aim, factor = self.moment(event.posF().x()), 0.8 ** (event.angleDelta().y() / 120)
        if aim is not None:
            start, end = self.now - self.span, self.now
            self.windowed.emit(aim - (aim - start) * factor, aim + (end - aim) * factor)
        event.accept()


class Charts(dict):
    """Tiklenen alanlarin grafikleri: (ust yol, birim) -> (Chart, {yol: renk sirasi}).
    Ayni gruptaki ve ayni birimdeki alanlar tek grafikte toplanir"""

    def __init__(self, column, make=Chart):
        super().__init__()
        self.column, self.make = column, make                  # dizildikleri QVBoxLayout; (baslik, birim) -> Chart

    def arrange(self, units, title=''):
        """Grafikleri units'e ({yol: birim}) uydurur. Renk kalmadigi icin cizilemeyen yollari verir"""
        wanted, refused = {}, []
        for path, unit in units.items():
            wanted.setdefault((path[:-1], unit), []).append(path)
        for key in [k for k in self if k not in wanted]:
            chart, _ = self.pop(key)
            chart.setParent(None)
            chart.deleteLater()
        for key, paths in wanted.items():
            if key not in self:
                self[key] = self.make(' · '.join(key[0] or (title,)), key[1]), {}
                self.column.addWidget(self[key][0], 1)
            colors = self[key][1]
            for path in [p for p in colors if p not in paths]:
                del colors[path]
            for path in paths:                # renk alana aittir: digerlerinin tiki degisince degismez
                free = [k for k in range(len(SERIES)) if k not in colors.values()]
                if path not in colors and free:
                    colors[path] = free[0]
                elif path not in colors:
                    refused.append(path)
        return refused


VIEWS = {
    'sensor_msgs/msg/Image': ImageView, 'sensor_msgs/msg/CompressedImage': ImageView,
    'sensor_msgs/msg/LaserScan': ScanView, 'sensor_msgs/msg/NavSatFix': TrackView,
    'nav_msgs/msg/Odometry': TrackView, 'geometry_msgs/msg/PoseStamped': TrackView,
    'std_msgs/msg/String': TextView,
}
