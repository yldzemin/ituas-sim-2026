"""Hakem sayfasi: parkurun haritasi, puan cizelgesi ve olaylar. Canlida (JudgePage) ve kayitta (JudgeTab) aynidir"""
import math
import os

import numpy as np
from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from PyQt5.QtCore import QPointF, QProcess, QRectF, Qt, QTimer, pyqtSignal
from PyQt5.QtGui import QColor, QPen, QPolygonF
from PyQt5.QtWidgets import (QComboBox, QHBoxLayout, QHeaderView, QLabel, QMessageBox, QPushButton, QSplitter,
                             QStackedLayout, QTreeWidget, QTreeWidgetItem, QVBoxLayout, QWidget)

from ..config import SimulationConfig
from ..geometry import gps
from ..judge import BOAT as HULL
from ..judge import DONE, VESSEL, called, outline
from ..launcher import current_settings
from ..rules import referee
from .live import BOAT, FAINT, TEXT, draw_boat
from .views import GRID, SERIES, SURFACE, Canvas, draw_line, lap
from .widgets import Work

GOOD, BAD = QColor('#0aac23'), QColor('#dc3c3d')
SIGNS = {'good': ('✓', GOOD), 'bad': ('✗', BAD), 'info': ('·', FAINT)}
PAINTS = {'yesil': '#0aac23', 'turuncu': '#f07820', 'koyu_yesil': '#0b6e2a', 'kirmizi': '#dc3c3d', 'sari': '#fbb315', 'nokta': '#e6e6e6'}
LETTERS = {'dogu': 'D', 'bati': 'B', 'kuzey': 'K', 'guney': 'G'}               # yon isaretleri renkleriyle ayirt edilemez


def number(value):
    return f'{value + 0.0:.1f}'.removesuffix('.0')


def course_judge(config, folder=None):
    """Ayarlardaki parkurun hakemi; parkur yoksa ya da dosyalari bulunamazsa None. folder: sim_files/worlds"""
    if config is None:
        return None
    try:
        return referee(config, folder or os.path.join(get_package_share_directory('sim_files'), 'worlds'))
    except (OSError, PackageNotFoundError, KeyError):          # sim_files kurulu degil ya da eski: colcon build gerekir
        return None


class CourseMap(Canvas):
    """Parkura yukaridan bakis; yarismanin cizimiyle ayni yonde. Tekerlek yakinlastirir, surukleyince kayar"""
    FOOT = 26

    def __init__(self):
        super().__init__()
        self.setMinimumSize(320, 180)
        self.judge, self.buoys = None, []
        self.moment = None                    # kayitta gosterilen an; None: en son yer
        self.picked = None                    # listeden secilen olay
        self.fit()

    def fit(self):
        self.zoom, self.middle, self.grabbed = 1.0, None, None
        self.update()

    def set_judge(self, judge):
        fresh = self.judge is None or judge is None or judge.course is not self.judge.course
        self.judge, self.picked = judge, None
        if fresh:
            self._read_course()
            self.fit()
        self.update()

    def _read_course(self):
        """Parkurun kendi eksenlerindeki yerler: cizim boylece yatay ve kural kitabindaki gibi durur"""
        if self.judge is None:
            return
        course = self.judge.course
        self.axes = course.pose
        self.buoys = [(*self.axes.local(p.x, p.y), shape.radius, *self._look(name), name)
                      for name, shape, p in course.buoys()]
        self.solids = [(self._ring(p.x, p.y, p.yaw, (-long / 2, -wide / 2, long / 2, wide / 2)), name)
                       for name, p, (long, wide) in course.solids()]
        spots = [(*b[:3], b[-1]) for b in self.buoys]
        spots += [(*np.mean(ring[:-1], axis=0), math.dist(ring[0], ring[2]) / 2, name) for ring, name in self.solids]
        self.goal = next((spot[:3] for spot in spots if spot[-1] == self.judge.goal), None)    # x, y, yaricap
        places = [b[:2] for b in self.buoys] + [c for ring, _ in self.solids for c in ring]
        shown = {spot.name for spot in self.judge.spots}      # hakemin aradigi noktalar zaten cizilir
        self.points = [(p.x, p.y, name) for name, p in course.points.items() if name not in shown]
        places += [self.axes.local(x, y) for x, y, _ in self.points]
        places += [self.axes.local(*p) for p in (*(spot.center for spot in self.judge.spots), (course.start.x, course.start.y))]
        self.low, self.high = np.min(places, axis=0), np.max(places, axis=0)

    @staticmethod
    def _look(name):
        """samandira_06_yesil -> (renk, harf)"""
        color = '_'.join(part for part in name.split('_')[1:] if not part.isdigit())
        return QColor(PAINTS.get(color, '#fbb315' if color in LETTERS else '#101010')), LETTERS.get(color, '')

    def _ring(self, x, y, yaw, box):
        return [self.axes.local(*corner) for corner in outline(x, y, yaw, box)]

    # ------------------------------------------------------------ gorunum
    def _scale(self):
        """Piksel / m"""
        wide, high = np.maximum(self.high - self.low, 4.0) * 1.12 + 1.0
        return self.zoom * min(self.width() / wide, (self.height() - self.FOOT) / high)

    def _center(self):
        return (self.low + self.high) / 2 if self.middle is None else self.middle

    def _screen(self, x, y):
        """Parkur ekseni -> ekran; x ve y dizi de olabilir"""
        s, (cx, cy) = self._scale(), self._center()
        return self.width() / 2 + s * (x - cx), (self.height() - self.FOOT) / 2 - s * (y - cy)

    def _world(self, x, y):
        """Dunya ekseni -> ekran"""
        return QPointF(*self._screen(*self.axes.local(x, y)))

    def _under(self, position):
        """Ekrandaki noktanin parkur eksenindeki yeri"""
        across, up = position.x() - self.width() / 2, (self.height() - self.FOOT) / 2 - position.y()
        return self._center() + np.array((across, up)) / self._scale()

    def wheelEvent(self, event):
        if self.judge is not None:
            before = self._under(event.position())
            self.zoom = min(60.0, max(1.0, self.zoom * 1.2 ** (event.angleDelta().y() / 120)))
            self.middle = None if self.zoom == 1.0 else self._center() + before - self._under(event.position())
            self.update()

    def mousePressEvent(self, event):
        self.grabbed = event.localPos()

    def mouseMoveEvent(self, event):
        if self.judge is not None and self.grabbed is not None and event.buttons() & Qt.LeftButton:
            self.middle = self._center() + self._under(self.grabbed) - self._under(event.localPos())
            self.grabbed = event.localPos()
        super().mouseMoveEvent(event)

    def mouseDoubleClickEvent(self, event):
        self.fit()

    # ------------------------------------------------------------ cizim
    def paint(self, g):
        if self.judge is None:
            return
        for draw in (self._paint_course, self._paint_steps, self._paint_buoys, self._paint_track, self._paint_boats,
                     self._paint_events, self._paint_names):
            draw(g)
        g.fillRect(QRectF(0, self.height() - self.FOOT, self.width(), self.FOOT), SURFACE)
        g.setPen(TEXT)
        g.drawText(QRectF(10, self.height() - self.FOOT, self.width() - 60, self.FOOT), Qt.AlignVCenter, self._caption())
        self._paint_north(g)

    def _paint_course(self, g):
        g.setPen(QPen(GRID.lighter(130), 1.5))
        for corridor in self.judge.border.corridors:
            for side in corridor.sides:
                g.drawPolyline(QPolygonF([self._world(*p) for p in side]))
        g.setPen(QPen(FAINT, 1))
        for ring, _ in self.solids:
            g.setBrush(GRID.lighter(130))
            g.drawPolygon(QPolygonF([QPointF(*self._screen(*p)) for p in ring]))

    def _paint_steps(self, g):
        """Kapilar, GPS noktalari ve yanasma yeri. Gecilen kalin ve dolu cizgiyle, kalan kesik cizgiyle"""
        g.setBrush(Qt.NoBrush)
        for gate in self.judge.gates:
            done = gate in self.judge.done
            g.setPen(QPen(GOOD if done else FAINT, 2 if done else 1, Qt.SolidLine if done else Qt.DashLine))
            g.drawLine(self._world(*gate.left), self._world(*gate.right))
        for spot in self.judge.spots:
            done, at = spot in self.judge.done, self._world(*spot.center)
            g.setPen(QPen(GOOD if done else FAINT, 2 if done else 1, Qt.SolidLine if done else Qt.DashLine))
            if hasattr(spot, 'ring'):
                g.drawPolygon(QPolygonF([self._world(*p) for p in spot.ring]))
            else:
                g.drawEllipse(at, 6, 6)

    def _paint_names(self, g):
        for x, y, name in self.points:        # yarismanin verdigi GPS noktalari; puani yoktur
            at = self._world(x, y)
            g.setPen(QPen(SERIES[2], 1.5))
            g.setBrush(Qt.NoBrush)
            g.drawPolygon(QPolygonF([at + QPointF(*d) for d in ((0, -5), (5, 0), (0, 5), (-5, 0))]))
            self._word(g, at + QPointF(9, -9), name, TEXT)
        for spot in self.judge.spots:
            if not hasattr(spot, 'ring'):
                self._word(g, self._world(*spot.center) + QPointF(10, -9), spot.name, FAINT)
        if self.goal is not None:
            at, size = QPointF(*self._screen(*self.goal[:2])), max(11.0, self._scale() * self.goal[2] + 5)
            g.setPen(QPen(TEXT, 1, Qt.DashLine))
            g.setBrush(Qt.NoBrush)
            g.drawEllipse(at, size, size)
            self._word(g, at - QPointF(size + 5, 0), 'hedef', TEXT, left=True)
        if self.vessel is not None:
            at = self._world(*self.vessel[:2])
            left = self.boat is not None and self._world(*self.boat[:2]).x() > at.x()              # tekne yaziyi ortmesin
            self._word(g, at + QPointF(-16 if left else 16, 0), 'engel tekne', TEXT, left)

    @staticmethod
    def _word(g, at, text, color, left=False):
        """at: yazinin basladigi, left ise bittigi yer"""
        g.setPen(color)
        g.drawText(QRectF(at.x() - (160 if left else 0), at.y() - 10, 160, 20),
                   Qt.AlignVCenter | (Qt.AlignRight if left else Qt.AlignLeft), text)

    def _paint_buoys(self, g):
        scale = self._scale()
        for x, y, radius, color, letter, _ in self.buoys:
            at = QPointF(*self._screen(x, y))
            g.setPen(QPen(FAINT if color.lightness() < 60 else SURFACE, 1))
            g.setBrush(color)
            size = max(3.5 if radius > 0.12 else 2.0, scale * radius)
            g.drawEllipse(at, size, size)
            if letter:
                self._word(g, at + QPointF(size + 3, 0), letter, TEXT)

    def _paint_track(self, g):
        """Iz yalnizca sure islerken cizilir; tekneler gosterilen andaki yerlerindedir"""
        judge, self.boat, self.vessel = self.judge, None, None
        if self.moment is None:
            self.boat = judge.place and (*judge.place, judge.yaw)
            self.vessel = judge.vessel
        for color, trail in ((SERIES[0], judge.track), (SERIES[1], judge.wake)):
            rows = trail.until(self.moment)
            if self.moment is not None and len(rows) and trail is judge.track:
                self.boat = rows[-1, 1:4]
            elif self.moment is not None and len(rows):
                self.vessel = rows[-1, 1:4]
            rows = rows[rows[:, 4] > 0]
            if len(rows):
                draw_line(g, color, *self._screen(*self.axes.local(rows[:, 1], rows[:, 2])))

    def _paint_boats(self, g):
        if self.vessel is not None:
            g.setPen(QPen(SURFACE, 1))
            g.setBrush(SERIES[1])
            g.drawPolygon(QPolygonF([QPointF(*self._screen(*p)) for p in self._ring(*self.vessel, VESSEL)]))
        if self.boat is None:
            return
        x, y, yaw = self.boat
        if self._scale() * (HULL[2] - HULL[0]) < 34:           # olcekli cizilse gorunmeyecek kadar kucuk
            draw_boat(g, self._world(x, y), yaw - self.axes.yaw)
        else:
            g.setPen(QPen(SURFACE, 1))
            g.setBrush(BOAT)
            c, s, (back, right, front, left) = math.cos(yaw), math.sin(yaw), HULL
            nose = 0.75 * front
            shape = ((back, right), (nose, right), (front, 0.6 * right), (front, 0.6 * left), (nose, left), (back, left))
            g.drawPolygon(QPolygonF([self._world(x + c * u - s * v, y + s * u + c * v) for u, v in shape]))

    def _paint_events(self, g):
        for event in self.judge.events:
            if event.kind == 'bad' and math.isfinite(event.x) and (self.moment is None or event.at <= self.moment):
                at = self._world(event.x, event.y)
                g.setPen(QPen(BAD, 2.5, Qt.SolidLine, Qt.RoundCap))
                for side in (-1, 1):
                    g.drawLine(at + QPointF(-5, -5 * side), at + QPointF(5, 5 * side))
        if self.picked is not None and math.isfinite(self.picked.x):
            g.setPen(QPen(TEXT, 2))
            g.setBrush(Qt.NoBrush)
            g.drawEllipse(self._world(self.picked.x, self.picked.y), 13, 13)

    def _paint_north(self, g):
        """Sag alt kosede kuzey oku"""
        turn = math.pi / 2 - self.axes.yaw
        along, c = QPointF(math.cos(turn), -math.sin(turn)), QPointF(self.width() - 24, self.height() - self.FOOT / 2)
        g.setPen(QPen(FAINT, 1.5, Qt.SolidLine, Qt.RoundCap))
        g.drawLine(c - along * 8, c + along * 8)
        for side in (2.6, -2.6):
            g.drawLine(c + along * 8, c + along * 8 + QPointF(math.cos(turn + side), -math.sin(turn + side)) * 5)
        g.drawText(QRectF(c.x() - 30, c.y() - 10, 14, 20), Qt.AlignCenter, 'K')

    def _caption(self):
        if self.mouse is None:
            return 'Tekerlek yakınlaştırır, sürükleyince kayar, çift tıklayınca tamamı görünür.'
        near = [(math.hypot(self.mouse.x() - x, self.mouse.y() - y), name)
                for x, y, name in ((*self._screen(*b[:2]), b[-1]) for b in self.buoys)]
        if near and min(near)[0] < 12:
            return called(min(near)[1])
        inside = (called(name) for ring, name in self.solids
                  if QPolygonF([QPointF(*self._screen(*p)) for p in ring]).containsPoint(self.mouse, Qt.OddEvenFill))
        x, y = self._under(self.mouse)
        c, s = math.cos(self.axes.yaw), math.sin(self.axes.yaw)
        east, north = self.axes.x + c * x - s * y, self.axes.y + s * x + c * y
        lat, lon = gps(self.judge.course.earth, east, north)
        return next(inside, None) or f'x {east:.1f} m, y {north:.1f} m     enlem {lat:.7f}, boylam {lon:.7f}'


class Score(QTreeWidget):
    """Puan cizelgesi. Satirin ustune gelince neye gore olculdugu yazar"""

    def __init__(self):
        super().__init__()
        self.setHeaderLabels(['Ölçüt', 'Ölçülen', 'Puan'])
        self.setRootIsDecorated(False)
        self.setIndentation(12)
        self.setSelectionMode(QTreeWidget.NoSelection)
        self.header().setStretchLastSection(False)
        self.header().setSectionResizeMode(0, QHeaderView.Stretch)
        for column in (1, 2):
            self.header().setSectionResizeMode(column, QHeaderView.ResizeToContents)
        self.shape, self.rows = None, []

    def show_tables(self, tables):
        shape = [(table.title, len(table.lines)) for table in tables]
        if shape != self.shape:
            self.shape, self.rows = shape, []
            self.clear()
            for table in tables:
                head = QTreeWidgetItem(self)
                head.setExpanded(True)
                self.rows.append((head, [QTreeWidgetItem(head) for _ in table.lines]))
        for table, (head, rows) in zip(tables, self.rows):
            total = f'{number(table.points)} / {number(table.most)}' if table.most else ''
            self._write(head, (table.title, '' if table.counts else 'sayılmıyor', total), '' if table.counts else table.note)
            for row, line in zip(rows, table.lines):
                points = '–' if line.points is None else number(line.points)
                self._write(row, (line.label, line.value, '' if line.most is None else f'{points} / {number(line.most)}'), line.note)

    @staticmethod
    def _write(row, texts, note):
        for column, text in enumerate(texts):
            if row.text(column) != text:
                row.setText(column, text)
            if row.toolTip(column) != note:
                row.setToolTip(column, note)
            if column == 2:
                row.setTextAlignment(column, Qt.AlignRight | Qt.AlignVCenter)


class EventList(QTreeWidget):
    """Olaylar, olus sirasiyla"""

    def __init__(self):
        super().__init__()
        self.setHeaderLabels(['Süre', '', 'Olay'])
        self.setRootIsDecorated(False)
        self.header().setSectionResizeMode(0, QHeaderView.ResizeToContents)
        self.header().setSectionResizeMode(1, QHeaderView.ResizeToContents)
        self.judge, self.shown = None, []

    def show_events(self, judge):
        if judge is not self.judge or len(judge.events) < len(self.shown):
            self.judge, self.shown = judge, []
            self.clear()
        fresh = judge.events[len(self.shown):]
        for event in fresh:
            sign, color = SIGNS[event.kind]
            row = QTreeWidgetItem(self, [lap(event.time, 1), sign, event.text])
            row.setForeground(1, color)
        self.shown += fresh
        if fresh:
            self.scrollToBottom()

    def picked(self):
        row = self.currentItem()
        return self.shown[self.indexOfTopLevelItem(row)] if row is not None else None


class JudgeView(QWidget):
    """Bir hakemin denemelerini gosterir"""
    chosen = pyqtSignal(object)               # listeden tiklanan olay

    def __init__(self):
        super().__init__()
        self.referee, self.over = None, ''    # over: veri burada bittiyse nedeni
        self._build()

    def _build(self):
        self.attempts, self.state, self.total = QComboBox(), QLabel(), QLabel()
        self.attempts.setMinimumWidth(150)
        self.attempts.setToolTip('Tekne başa her dönüşünde yeni bir deneme açılır')
        self.attempts.activated.connect(self._choose)
        self.total.setObjectName('score')
        self.head = QHBoxLayout()
        self.head.setSpacing(12)
        for w in (self.attempts, self.total, self.state):
            self.head.addWidget(w)
        self.head.addStretch()
        self.notice = QLabel(wordWrap=True)
        self.notice.setObjectName('notice')
        self.map, self.score, self.events = CourseMap(), Score(), EventList()
        self.events.itemClicked.connect(self._picked)
        low = QSplitter(Qt.Horizontal, childrenCollapsible=False)
        low.addWidget(self.score)
        low.addWidget(self.events)
        low.setSizes([560, 500])
        both = QSplitter(Qt.Vertical, childrenCollapsible=False)
        both.addWidget(self.map)
        both.addWidget(low)
        both.setSizes([380, 330])
        both.setStretchFactor(0, 1)
        column = QVBoxLayout(self)
        column.setContentsMargins(14, 8, 14, 10)
        column.setSpacing(8)
        column.addLayout(self.head)
        column.addWidget(self.notice)
        column.addWidget(both, 1)

    def set_referee(self, referee):
        self.referee, self.over = referee, ''
        self.attempts.clear()
        self.refresh()

    @property
    def judge(self):
        """Gosterilen deneme"""
        return self.referee.attempts[max(0, self.attempts.currentIndex())]

    def _choose(self, index):
        self.refresh()

    def _picked(self, row, column):
        self.map.picked = self.events.picked()
        self.map.update()
        self.chosen.emit(self.map.picked)

    def refresh(self):
        """Arada bir cagrilir. Yeni deneme acilinca, son denemeye bakiliyorsa ona gecilir"""
        tries, last = self.referee.attempts, self.attempts.currentIndex() == self.attempts.count() - 1
        while self.attempts.count() < len(tries):
            self.attempts.addItem(f'{self.attempts.count() + 1}. deneme')
        if last:
            self.attempts.setCurrentIndex(len(tries) - 1)
        judge = self.judge
        if self.map.judge is not judge:
            self.map.set_judge(judge)
        most = judge.most
        self.total.setText(f'{number(judge.points)} / {number(most)}' if most else '')
        self.total.setVisible(bool(most))
        self.state.setText(self._state(judge))
        self.notice.setText(self._problem(judge))
        self.notice.setVisible(bool(self.notice.text()))
        self.score.show_tables(judge.tables())
        self.events.show_events(judge)
        self.map.update()

    def _state(self, judge):
        if judge.began is None:
            return self.over or 'Süre, motorlar dönünce başlar'
        end = judge.reason or self.over or 'sürüyor'
        color = '#7fd6a2' if judge.reason == DONE else '#f6d58a' if judge.running and not self.over else '#d7dee6'
        return f'{lap(judge.elapsed, 1)}   <span style="color:{color}">{end}</span>'

    def _problem(self, judge):
        if judge.now is None:
            return f'{self.referee.odom} gelmiyor, teknenin yeri bilinmiyor.' if self.over else ''
        if not judge.felt and (self.over or judge.elapsed > 3.0):
            return 'Temas bilgisi (/raw/contacts) yok, çarpmalar sayılamıyor.'
        return ''


class JudgePage(QWidget):
    """Calisan simulasyonun hakemi. Sayfa gorunmezken de sayar"""
    TICK = 100                                # ms

    def __init__(self, monitor, link, folder=None):
        """folder: parkur dosyalari; verilmezse kurulu paketten"""
        super().__init__()
        self.monitor, self.link, self.folder = monitor, link, folder
        self.settings, self.readers = None, []                 # izlenen simulasyonun ayar dosyasi
        self.view, self.hint = JudgeView(), QLabel(alignment=Qt.AlignCenter, wordWrap=True)
        self.hint.setObjectName('hint')
        self.again = QPushButton('Yeni deneme')
        self.again.setToolTip('Dünyayı başa alır: tekne başlangıca döner, şamandıralar yerine geçer, saat sıfırlanır')
        self.again.clicked.connect(self.restart)
        self.order = QProcess(self)
        self.order.finished.connect(self._restarted)
        self.view.head.addWidget(self.again)
        self.layers = QStackedLayout(self)
        self.layers.addWidget(self.hint)
        self.layers.addWidget(self.view)
        self._say('Hakem, parkurlu bir simülasyon çalışırken kapıları, çarpmaları ve süreyi sayar.\n'
                  'Parkuru Sim > Parkurlar sayfasından seçip simülasyonu başlatın.')
        self.timer = QTimer(self, interval=self.TICK, timeout=self._tick)
        self.timer.start()

    def _say(self, text):
        self.hint.setText(text)
        self.layers.setCurrentWidget(self.hint)

    def follow(self):
        """Arada bir cagrilir: acilan ve kapanan simulasyonu izler"""
        path = current_settings()
        if path == self.settings:
            return
        self.settings = path
        self._drop()
        self.again.setEnabled(path is not None)
        if path is not None:
            self._begin(path)
        elif self.view.referee is not None:   # sonuc ekranda kalsin
            self.view.over = 'simülasyon kapandı'
            self.view.refresh()

    def _begin(self, path):
        self.view.referee = None
        try:
            found = course_judge(SimulationConfig.load(path), self.folder)
        except ValueError:                    # tam bu sirada kapandi
            return
        if found is None:
            self._say('Çalışan simülasyonda parkur yok.\n'
                      'Sim > Parkurlar sayfasından seçip simülasyonu yeniden başlatın.')
            return
        self.readers = [self.monitor.reader(name, whole=True) for name in found.handlers]
        self.view.set_referee(found)
        self.layers.setCurrentWidget(self.view)

    def _drop(self):
        for reader in self.readers:
            reader.close()
        self.readers = []

    def _tick(self):
        if self.readers:
            news = [(stamp, reader.name, message) for reader in self.readers for stamp, message in reader.take()]
            for stamp, name, message in sorted(news, key=lambda n: n[0]):
                self.view.referee.feed(stamp, name, message)
            if self.isVisible():
                self.view.refresh()

    def showEvent(self, event):
        if self.view.referee is not None:
            self.view.refresh()

    def restart(self):
        command = self.link.reset_command()
        if command:
            self.again.setEnabled(False)
            self.order.start(command[0], command[1:])
        else:
            self._restarted()

    def _restarted(self, *_):
        self.again.setEnabled(self.settings is not None)
        if b'true' not in self.order.readAllStandardOutput().data():
            QMessageBox.warning(self, 'Yeni deneme açılamadı', 'Gazebo yanıt vermedi. Simülasyon çalışıyor mu?')

    def leave(self):
        self.timer.stop()
        self._drop()
        self.order.blockSignals(True)
        self.order.kill()
        self.order.waitForFinished(500)


class JudgeTab(JudgeView):
    """Kaydin hakemi. Kaydi bastan sona okur; haritada oynatilan an gorunur"""
    TICK = 100                                # ms

    def __init__(self, player, referee):
        super().__init__()
        self.player, self.share = player, 0.0
        self.set_referee(referee)
        self.work = Work(self, self._read())
        self.work.advanced.connect(self._advanced)
        self.work.finished.connect(self._read_done)
        self.work.failed.connect(self._read_done)
        self.timer = QTimer(self, interval=self.TICK, timeout=self._tick)
        self.chosen.connect(self._go)

    def _read(self):
        channels = {name: channel for name, channel in self.player.recording.channels.items()
                    if name in self.referee.handlers and channel.message is not None}
        order = sorted((stamp, name, i) for name, channel in channels.items()
                       for i, stamp in enumerate(channel.stamps.tolist()))
        for done, (stamp, name, i) in enumerate(order):
            self.referee.feed(stamp, name, self.player.recording.message(channels[name], i))
            if done % 50 == 49:
                yield done / len(order)

    def _advanced(self, share):
        self.over = f'okunuyor… %{100 * (share or 0.0):.0f}'
        self.refresh()

    def _read_done(self, problem=''):
        self.work, self.over = None, f'okunamadı: {problem}' if problem else 'kayıt bitti'
        self.refresh()
        self._tick()

    def _tick(self):
        """Haritadaki tekne, kaydin gosterilen ani ile birlikte yurur"""
        if self.map.moment != self.player.position:
            self.map.moment = self.player.position
            self.map.update()

    def _go(self, event):
        self.player.seek(event.at)
        self._tick()

    def showEvent(self, event):
        self.timer.start()

    def hideEvent(self, event):
        self.timer.stop()

    def leave(self):
        self.timer.stop()
        if self.work is not None:
            self.work.stop()
