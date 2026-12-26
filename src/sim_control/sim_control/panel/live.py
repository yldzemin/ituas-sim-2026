"""Canli gorunum: yon pusulasi, temel sayilar ve teknedeki kuvvetler"""
import math

from PyQt5.QtCore import QPointF, QRectF, Qt
from PyQt5.QtGui import QColor, QFont, QPainter, QPen, QPolygonF
from PyQt5.QtWidgets import QGridLayout, QLabel, QSizePolicy, QVBoxLayout, QWidget

TEXT, FAINT, LINE = QColor('#d7dee6'), QColor('#8593a1'), QColor('#39444f')
WIND, CURRENT, WAVES, BOAT = QColor('#7fd6c2'), QColor('#4f9dde'), QColor('#e6e2d3'), QColor('#f2b134')

FORCES = (
    ('thrust', 'İtki'), ('skin_friction', 'Yüzey sürtünmesi'), ('wave_making', 'Dalga yapma'),
    ('transom', 'Ayna kıç'), ('appendage', 'Takıntılar'), ('cross_flow', 'Yanal direnç'),
    ('lift', 'Gövde kaldırması'), ('wind', 'Hava'), ('pressure', 'Basınç ve dalga'),
    ('inertia', 'Eklenmiş kütle'), ('radiation', 'Dalga yayma'), ('slamming', 'Çarpma'), ('payload', 'Ek yük'),
)


def draw_boat(g, center, yaw):
    """Iki govdeli tekne simgesi; yaw = 0 saga bakar"""
    g.save()
    g.translate(center)
    g.rotate(-math.degrees(yaw))
    g.setPen(Qt.NoPen)
    g.setBrush(BOAT)
    for side in (-1, 1):
        g.drawPolygon(QPolygonF([QPointF(-15, side * 7 - 3), QPointF(9, side * 7 - 3), QPointF(18, side * 7),
                                 QPointF(9, side * 7 + 3), QPointF(-15, side * 7 + 3)]))
    g.drawRect(QRectF(-9, -7, 14, 14))
    g.restore()


class Compass(QWidget):
    """Dunyaya yukaridan bakis: sag +x (dogu), yukari +y (kuzey). Oklar gidilen yonu gosterir"""

    def __init__(self):
        super().__init__()
        self.setMinimumSize(230, 250)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Fixed)
        self.yaw, self.arrows = None, []

    def show_state(self, yaw, arrows):
        """arrows: (ad, renk, x, y, birim, tam boy degeri)"""
        self.yaw, self.arrows = yaw, arrows
        self.update()

    def paintEvent(self, event):
        g = QPainter(self)
        g.setRenderHint(QPainter.Antialiasing)
        radius = min(self.width(), self.height() - 46) / 2 - 14
        c = QPointF(self.width() / 2, radius + 16)
        g.setPen(QPen(LINE, 1.5))
        g.drawEllipse(c, radius, radius)
        g.drawEllipse(c, radius / 2, radius / 2)
        g.setFont(QFont(self.font().family(), 8))
        for angle, name in ((0, '+x'), (90, '+y'), (180, '-x'), (270, '-y')):
            a = math.radians(angle)
            p = c + QPointF(math.cos(a), -math.sin(a)) * (radius + 1)
            g.setPen(QPen(LINE, 1.5))
            g.drawLine(c + QPointF(math.cos(a), -math.sin(a)) * (radius - 7), p)
            g.setPen(FAINT)
            q = c + QPointF(math.cos(a), -math.sin(a)) * (radius - 18)
            g.drawText(QRectF(q.x() - 14, q.y() - 8, 28, 16), Qt.AlignCenter, name)
        if self.yaw is not None:
            draw_boat(g, c, self.yaw)
        for i, (_, color, x, y, _, full) in enumerate(self.arrows):
            size = math.hypot(x, y)
            if size > 1e-3:                   # ayni yone gidenler ust uste binmesin diye yan yana cizilir
                self._arrow(g, c, color, math.atan2(y, x), radius * (0.35 + 0.6 * min(1.0, size / full)), 13 * (i - 1))
        g.setFont(QFont(self.font().family(), 9))
        width = self.width() / max(1, len(self.arrows))
        for i, (name, color, x, y, unit, _) in enumerate(self.arrows):
            box = QRectF(i * width, self.height() - 30, width, 15)
            g.setPen(color)
            g.drawText(box, Qt.AlignCenter, name)
            g.setPen(TEXT)
            g.drawText(box.translated(0, 15), Qt.AlignCenter, f'{math.hypot(x, y):.2f} {unit}')

    @staticmethod
    def _arrow(g, c, color, angle, length, side):
        d = QPointF(math.cos(angle), -math.sin(angle))
        n = QPointF(-d.y(), d.x())
        c = c + n * side
        tip = c + d * length
        g.setPen(QPen(color, 2.5, Qt.SolidLine, Qt.RoundCap))
        g.drawLine(c + d * 24, tip - d * 8)
        g.setPen(Qt.NoPen)
        g.setBrush(color)
        g.drawPolygon(QPolygonF([tip, tip - d * 11 + n * 5, tip - d * 11 - n * 5]))


class ForceBars(QWidget):
    """Her kuvvetin ileri (+) / geri (-) ve sola (+) / saga (-) bileseni"""
    ROW = 19

    def __init__(self):
        super().__init__()
        self.values = {}
        self.setMinimumHeight((len(FORCES) + 2) * self.ROW)

    def show_forces(self, values):
        self.values = values
        self.update()

    def paintEvent(self, event):
        g = QPainter(self)
        g.setRenderHint(QPainter.Antialiasing)
        g.setFont(QFont(self.font().family(), 9))
        name, gap = 122, 8
        width = (self.width() - name - 2 * gap) / 2
        largest = max([1.0] + [abs(v) for f in self.values.values() for v in f[:2]])
        full = next(s for s in (1, 2, 5, 10, 20, 50, 100, 200, 500, 1000, 1e9) if s >= largest)
        g.setPen(FAINT)
        for k, title in enumerate(('geri  ·  ileri', 'sağa  ·  sola')):
            g.drawText(QRectF(name + gap + k * (width + gap), 0, width, self.ROW), Qt.AlignCenter, title)
        for i, (key, title) in enumerate(FORCES):
            y = (i + 1) * self.ROW
            force = self.values.get(key, (0.0, 0.0, 0.0))
            g.setPen(TEXT if self.values else FAINT)
            g.drawText(QRectF(0, y, name, self.ROW), Qt.AlignVCenter | Qt.AlignLeft, title)
            for k in range(2):
                left = name + gap + k * (width + gap)
                middle = left + width / 2
                # Pozitif sag tarafta: ileri ya da sola
                reach = max(-1.0, min(1.0, force[k] / full)) * width / 2
                g.fillRect(QRectF(left, y + 3, width, self.ROW - 6), QColor('#222b34'))
                g.fillRect(QRectF(min(middle, middle + reach), y + 3, abs(reach), self.ROW - 6),
                           QColor('#5fb98f') if force[k] > 0 else QColor('#d9775f'))
                g.setPen(LINE)
                g.drawLine(QPointF(middle, y + 2), QPointF(middle, y + self.ROW - 2))
                if abs(force[k]) >= 0.05:
                    g.setPen(TEXT)
                    side = Qt.AlignLeft if force[k] < 0 else Qt.AlignRight
                    g.drawText(QRectF(left + 3, y, width - 6, self.ROW), Qt.AlignVCenter | (
                        Qt.AlignRight if side == Qt.AlignLeft else Qt.AlignLeft), f'{force[k]:+.1f}')
        g.setPen(FAINT)
        g.drawText(QRectF(name + gap, (len(FORCES) + 1) * self.ROW, 2 * width + gap, self.ROW), Qt.AlignCenter,
                   f'çubuk boyu {full:g} N')


class LiveView(QWidget):
    NUMBERS = (('speed', 'Hız'), ('water', 'Suya göre hız'), ('draft', 'Batma'), ('wave', 'Su yüksekliği'),
               ('roll', 'Yalpa'), ('pitch', 'Baş-kıç eğimi'))
    MOTORS = (('left', 'Sol motor'), ('right', 'Sağ motor'))

    def __init__(self):
        super().__init__()
        column = QVBoxLayout(self)
        column.setContentsMargins(0, 0, 0, 0)
        self.compass, self.bars, self.labels = Compass(), ForceBars(), {}
        column.addWidget(self.compass)
        grid = QGridLayout()
        grid.setHorizontalSpacing(10)
        cells = [(key, title, i // 2, 2 * (i % 2), 1) for i, (key, title) in enumerate(self.NUMBERS)]
        cells += [(key, title, len(self.NUMBERS) // 2 + i, 0, 3) for i, (key, title) in enumerate(self.MOTORS)]
        for key, title, row, column_, span in cells:
            name, value = QLabel(title), QLabel('–')
            name.setObjectName('hint')
            value.setAlignment(Qt.AlignRight)
            self.labels[key] = value
            grid.addWidget(name, row, column_)
            grid.addWidget(value, row, column_ + 1, 1, span)
        column.addLayout(grid)
        title = QLabel('Tekneye etkiyen kuvvetler (N)')
        title.setObjectName('heading')
        column.addWidget(title)
        column.addWidget(self.bars)
        column.addStretch()

    def refresh(self, link):
        hydro, pose = link.hydro(), link.pose()
        if not hydro or not pose:
            self.compass.show_state(None, [])
            self.bars.show_forces({})
            for label in self.labels.values():
                label.setText('–')
            return
        height, heading = hydro['waves.height'], math.radians(hydro['waves.direction'])
        self.compass.show_state(pose['yaw'], [
            ('Rüzgâr', WIND, hydro['wind.x'], hydro['wind.y'], 'm/s', 12.0),
            ('Akıntı', CURRENT, hydro['current.x'], hydro['current.y'], 'm/s', 1.0),
            ('Dalga (Hs)', WAVES, height * math.cos(heading), height * math.sin(heading), 'm', 0.5)])
        self.bars.show_forces({k[6:]: v for k, v in hydro.items() if k.startswith('force.')})
        text = {
            'speed': f"{math.hypot(pose['speed'], pose['side']):.2f} m/s",
            'water': f"{hydro['speed_through_water']:.2f} m/s",
            'draft': f"{100 * hydro['draft']:.1f} cm",
            'wave': f"{100 * hydro['water_height']:+.1f} cm",
            'roll': f"{math.degrees(pose['roll']):+.1f}°",
            'pitch': f"{math.degrees(pose['pitch']):+.1f}°",
        }
        for side in ('left', 'right'):
            key = f'thruster.{side}_prop_joint.'
            wet = hydro.get(key + 'immersion', 1.0)          # pervane yuzeye cikinca hava emer, itkisi duser
            text[side] = (f"{hydro.get(key + 'thrust', 0.0):+.1f} N,  {hydro.get(key + 'rpm', 0.0):.0f} d/dk"
                          + (f',  hava emiyor (%{100 * wet:.0f} itki)' if wet < 0.98 else ''))
        for key, value in text.items():
            self.labels[key].setText(value)
