"""Topicler menusu: tiklenen her topic kendi penceresinde acilir. Duzen, panel kapanip acilinca kalir"""
from collections import deque

import numpy as np
from PyQt5.QtCore import Qt, QTimer, pyqtSignal
from PyQt5.QtWidgets import (QFrame, QHBoxLayout, QLabel, QLineEdit, QPushButton, QScrollArea, QSplitter, QTreeWidget,
                             QTreeWidgetItem, QVBoxLayout, QWidget)

from ..fields import read
from .desk import Desk
from .views import VIEWS, Chart, Charts
from .widgets import Row, TickList, ToolIcon

SENSORS, PERFECT, OTHER = GROUPS = ('Sensörler', 'Bozulmamış sensör verisi', 'Diğer')
# Ilk acilista grafigi kendiliginden cizilen alan gruplari
FIRST_TICKS = {'sensor_msgs/msg/Imu': ('eğim', 'yön', 'angular_velocity', 'linear_acceleration')}
# Varsayilan duzen: sol ust, sag ust, sol alt, sag alt. Bu adda topic yoksa (gercek tekne) turunun ilki acilir
USUAL = {
    '/camera/image_raw': ('sensor_msgs/msg/Image', 'sensor_msgs/msg/CompressedImage'),
    '/scan': ('sensor_msgs/msg/LaserScan',), '/imu/data': ('sensor_msgs/msg/Imu',),
    '/odom': ('nav_msgs/msg/Odometry', 'sensor_msgs/msg/NavSatFix'),
}


def group_of(topic):
    if topic.name.startswith('/raw/'):
        return PERFECT
    return SENSORS if topic.type.startswith('sensor_msgs/') or topic.type == 'nav_msgs/msg/Odometry' else OTHER


def pace(topic):
    """Yayin hizi, akmiyorsa nedeni"""
    if topic is None:
        return 'yayında değil'
    if not topic.readable:
        return 'tip kurulu değil'
    if topic.rate:
        return f'{topic.rate:.0f} Hz' if topic.rate >= 9.95 else f'{topic.rate:.1f} Hz'
    if topic.age is None:
        return 'mesaj yok' if topic.publishers else 'yayıncı yok'
    return f'{topic.age:.0f} sn önce' if topic.age < 60 else f'{topic.age / 60:.0f} dk önce'


def volume(rate):
    return f'{rate / 1e6:.1f} MB/s' if rate >= 1e6 else f'{rate / 1e3:.1f} KB/s'


def nodes(names):
    known = {'sim_panel': 'bu panel'}
    return ', '.join(known.get(n, 'terminal (ros2)' if n.startswith('_ros2cli') else n) for n in names) or 'yok'


class FieldTree(QTreeWidget):
    """Topicin son mesaji. Sayilarin yanindaki tik, alanin grafigini acar"""
    ticked = pyqtSignal()

    def __init__(self):
        super().__init__()
        self.setHeaderLabels(['Alan', 'Değer'])
        self.setColumnWidth(0, 210)
        self.setIndentation(16)
        self.rows = {}                        # yol -> satir, ara basliklar dahil
        self.itemChanged.connect(lambda _, column: column == 0 and self.ticked.emit())

    def show_fields(self, fields):
        self.blockSignals(True)
        for path in [p for p, row in self.rows.items() if row.childCount() == 0 and p not in fields]:
            self._remove(path)
        for path, field in fields.items():
            row = self.rows.get(path) or self._add(path)
            if field.number is not None and row.data(0, Qt.CheckStateRole) is None:
                row.setCheckState(0, Qt.Unchecked)
            if row.text(1) != field.text:
                row.setText(1, field.text)
        self.blockSignals(False)

    def _add(self, path):
        parent = (self.rows.get(path[:-1]) or self._add(path[:-1])) if len(path) > 1 else self.invisibleRootItem()
        row = self.rows[path] = QTreeWidgetItem(parent, [path[-1]])
        row.setExpanded(True)
        return row

    def _remove(self, path):
        row = self.rows.pop(path)
        parent = row.parent() or self.invisibleRootItem()
        parent.removeChild(row)
        if len(path) > 1 and parent.childCount() == 0:
            self._remove(path[:-1])

    def filter(self, words):
        """Aranan kelimeleri icermeyen alanlari gizler"""
        shown = {path[:i] for path, row in self.rows.items() if row.childCount() == 0
                 and all(w in ' '.join(path).casefold() for w in words) for i in range(1, len(path) + 1)}
        for path, row in self.rows.items():
            row.setHidden(path not in shown)
            if words and path in shown:
                row.setExpanded(True)

    def ticks(self):
        return [p for p, row in self.rows.items() if row.data(0, Qt.CheckStateRole) == Qt.Checked]

    def tick(self, paths, on=True):
        self.blockSignals(True)
        for path in paths:
            if path in self.rows:
                self.rows[path].setCheckState(0, Qt.Checked if on else Qt.Unchecked)
        self.blockSignals(False)


class TopicPane(QWidget):
    """Tek topicin canli hali: goruntusu ya da grafikleri, istenirse butun alanlari"""
    STALE = 5.0                               # s, yeni mesajlarda gecmeyen alan bu kadar sonra silinir

    def __init__(self, monitor, name, saved=None):
        super().__init__()
        saved = saved or {}
        self.monitor, self.name = monitor, name
        self.kind, self.view, self.reader, self.problem = '', None, None, ''
        self.fields, self.history = {}, deque()                # yol -> (an, Field); (an, {yol: sayi})
        self.epoch = monitor.epoch            # kayitta her atlayista artar
        self.ticks = [tuple(p) for p in saved['ticks']] if 'ticks' in saved else None    # None: henuz secilmedi
        self.wants_fields = saved.get('fields', False)
        self._build()
        self.describe(None)

    def _build(self):
        self.more = ToolIcon('fields', 'Bütün alanları gösterir. Sayıların yanındaki tik grafiğini çizer', checkable=True)
        self.pause = ToolIcon('pause', 'Görüntüyü dondurur; gelen veri kaybolmaz', checkable=True)
        self.more.clicked.connect(self.show_fields)
        self.pictures = QVBoxLayout()
        self.pictures.setContentsMargins(0, 0, 0, 0)
        self.pictures.setSpacing(6)
        self.charts = Charts(self.pictures)
        inside = QWidget()
        inside.setObjectName('page')
        inside.setLayout(self.pictures)
        self.plots = QScrollArea(widgetResizable=True)
        self.plots.setFrameShape(QFrame.NoFrame)
        self.plots.setWidget(inside)
        self.about, self.tree = QLabel(wordWrap=True), FieldTree()
        self.about.setObjectName('hint')
        self.about.setContentsMargins(6, 3, 6, 3)
        self.about.setTextInteractionFlags(Qt.TextSelectableByMouse)           # topic ve node adlari kopyalanabilsin
        self.tree.ticked.connect(self._ticks_changed)
        self.details = QWidget()
        column = QVBoxLayout(self.details)
        column.setContentsMargins(0, 0, 0, 0)
        column.setSpacing(0)
        column.addWidget(self.about)
        column.addWidget(self.tree, 1)
        self.halves = QSplitter(Qt.Vertical, childrenCollapsible=False)
        self.halves.addWidget(self.plots)
        self.halves.addWidget(self.details)
        self.halves.setSizes([300, 200])
        self.note = QLabel(wordWrap=True)
        self.note.setObjectName('hint')
        self.note.setMargin(8)
        self.note.setAlignment(Qt.AlignTop)
        column = QVBoxLayout(self)
        column.setContentsMargins(0, 0, 0, 0)
        column.setSpacing(0)
        column.addWidget(self.note)
        column.addWidget(self.halves, 1)

    def listen(self, on):
        if on and self.reader is None:
            self.reader = self.monitor.reader(self.name)
            if not self.monitor.live:
                self.epoch = None             # kaydin yeni okuyucusu gecmisi bastan verir
        elif not on and self.reader is not None:
            self.reader.close()
            self.reader = None

    def saved(self):
        out = {'fields': self.wants_fields}
        return out if self.ticks is None else {**out, 'ticks': [list(p) for p in self.ticks]}

    # ------------------------------------------------------------ grafik secimi
    def _first_ticks(self):
        """Ilk acilista grafigi cizilecek alanlar: az sayida ve hepsi sayiysa tamami"""
        body = {p: f.number for p, (_, f) in self.fields.items() if p[0] != 'header'}
        if self.kind in FIRST_TICKS:
            return [p for p in body if set(p) & set(FIRST_TICKS[self.kind])]
        return list(body) if self.view is None and len(body) <= 6 and None not in body.values() else []

    def _ticks_changed(self):
        self.ticks = self.tree.ticks()
        self.arrange()

    def shows_fields(self):
        """Gosterecek goruntu ya da grafik yoksa alanlar her zaman aciktir"""
        return self.wants_fields or self.view is None and not self.charts

    def show_fields(self, on):
        self.wants_fields = on
        self.arrange()

    def arrange(self):
        """Grafikleri tiklere uydurur"""
        units = {p: self.fields[p][1].unit for p in self.tree.ticks() if p in self.fields}
        self.tree.tick(self.charts.arrange(units, self.name), False)
        self.plots.setVisible(self.view is not None or bool(self.charts))
        self.details.setVisible(self.shows_fields())
        self.more.setChecked(self.shows_fields())
        self._draw_charts()

    # ------------------------------------------------------------ yenileme
    def tick(self, beat):
        if self.reader is None or self.pause.isChecked():
            return
        if self.epoch != self.monitor.epoch:
            self._forget()
        try:
            self._receive()
            self.problem = ''
        except Exception as e:                # bozuk tek bir mesaj paneli kapatmasin
            self.problem = f'Mesaj gösterilemedi: {e}'
        if beat % 4 == 0 and self.details.isVisible():
            self.tree.show_fields({p: f for p, (_, f) in self.fields.items()})
        if beat % 2 == 0:
            self._draw_charts()

    def _forget(self):
        """Kayitta baska bir ana atlandi: gosterilenler o anin degil"""
        self.epoch, self.fields = self.monitor.epoch, {}
        self.history.clear()
        if self.view is not None:
            self.view.reset()

    def _receive(self):
        messages = self.reader.take() if self.kind else []
        if not messages:
            return
        fresh, newest = not self.fields, messages[-1][0]
        for stamp, message in messages:
            if self.view is not None:
                self.view.feed(stamp, message)
            if stamp >= newest - Chart.SPAN:  # daha eskiler yalnizca gidilen yol icindir
                fields = read(message)
                self.fields.update((p, (stamp, f)) for p, f in fields.items())
                self.history.append((stamp, {p: f.number for p, f in fields.items() if f.number is not None}))
        while self.history[0][0] < newest - Chart.SPAN:
            self.history.popleft()
        self.fields = {p: v for p, v in self.fields.items() if v[0] >= newest - self.STALE}
        if self.view is not None:
            self.view.update()
        if fresh:
            self.tree.show_fields({p: f for p, (_, f) in self.fields.items()})
            self.tree.tick(self._first_ticks() if self.ticks is None else self.ticks)
            self.arrange()

    def _draw_charts(self):
        now = self.monitor.now()
        for chart, colors in self.charts.values():
            lines = []
            for path, k in colors.items():
                points = np.array([(s, row[path]) for s, row in self.history if path in row]).reshape(-1, 2)
                lines.append((path[-1], k, points[:, 0], points[:, 1]))
            chart.show_lines(now, lines)

    def describe(self, topic):
        """topic: TopicStatus, yayinda degilse None"""
        if topic is not None and topic.type != self.kind:
            self._prepare(topic.type)
        note, live = self.problem, self.monitor.live
        if topic is None:
            self.about.setText('Şu an yayında değil')
            if not self.fields:
                note = 'Bu topic şu an yayında değil. Yayın başlayınca burada görünür.' if live else 'Bu topic kayıtta yok.'
        else:
            parts = [topic.type, pace(topic)] + ([volume(topic.bandwidth)] if topic.rate else [])
            self.about.setText(', '.join(parts) + (f'\nYayınlayan: {nodes(topic.publishers)}     '
                                                   f'Dinleyen: {nodes(topic.subscribers)}' if live else ''))
            if not topic.readable:
                note = f'{topic.type} bu terminalde kurulu değil. Paketini derleyip source edince içeriği görünür.'
            elif not self.fields and not note:
                note = 'Henüz mesaj gelmedi.' if topic.publishers else 'Bu topice şu an kimse yayın yapmıyor.'
        self.note.setText(note)
        self.note.setVisible(bool(note))
        self.halves.setVisible(bool(self.fields))

    def _prepare(self, kind):
        """Mesaj turu ogrenilince (ya da degisince) uygun gorseli kurar"""
        self.kind, self.fields = kind, {}
        self.history.clear()
        if self.view is not None:
            self.view.setParent(None)
            self.view.deleteLater()
        self.view = VIEWS[kind]() if kind in VIEWS else None
        if self.view is not None:
            self.pictures.insertWidget(0, self.view, 3)
        self.arrange()


class TopicsPage(QWidget):
    """Solda topic listesi, sagda serbestce dizilen pencereler. Ekranda degilken yuk bindirmez"""
    TICK = 50                                 # ms

    def __init__(self, monitor, saved=None):
        super().__init__()
        self.monitor, self.beat, self.panes = monitor, 0, {}   # ad -> TopicPane
        self._build()
        self.timer = QTimer(self, interval=self.TICK, timeout=self._tick)
        self._restore(saved)

    def _build(self):
        self.search = QLineEdit(placeholderText='Topic ara…', clearButtonEnabled=True)
        self.search.textChanged.connect(lambda: self._refresh())
        self.list, self.empty = TickList(GROUPS), QLabel('Topicler aranıyor…', wordWrap=True)
        self.list.toggled.connect(lambda name, on: self.open(name) if on else self.close_pane(name))
        self.list.picked.connect(self.open)
        self.empty.setObjectName('hint')
        self.empty.setAlignment(Qt.AlignTop)
        usual, clear = QPushButton('Varsayılan düzen'), QPushButton('Hepsini kapat')
        usual.clicked.connect(self.usual_layout)
        clear.clicked.connect(self.clear)
        buttons = QHBoxLayout()
        buttons.addWidget(usual)
        buttons.addWidget(clear)
        left = QWidget()
        column = QVBoxLayout(left)
        column.setContentsMargins(14, 0, 8, 14)
        column.addWidget(self.search)
        column.addWidget(self.empty, 1)
        column.addWidget(self.list, 1)
        column.addLayout(buttons)

        self.desk = Desk('Soldan bir topic tikleyin, burada açılır.\n'
                         'Pencereleri başlığından sürükleyip istediğiniz gibi dizebilirsiniz.')
        self.desk.closing.connect(self.close_pane)
        self.desk.moved.connect(self._listen)
        right = QWidget()
        column = QVBoxLayout(right)
        column.setContentsMargins(0, 0, 10, 10)
        column.addWidget(self.desk)
        both = QSplitter(Qt.Horizontal, childrenCollapsible=False)
        both.addWidget(left)
        both.addWidget(right)
        both.setStretchFactor(1, 1)
        both.setSizes([330, 790])
        row = QHBoxLayout(self)
        row.setContentsMargins(0, 0, 0, 0)
        row.addWidget(both)

    # ------------------------------------------------------------ duzen
    def _add(self, name, saved=None, beside=None, split=Qt.Horizontal):
        pane = self.panes[name] = TopicPane(self.monitor, name, saved)
        return self.desk.add(name, pane, (pane.more, pane.pause), beside, split)

    def open(self, name):
        """Yeni pencere en genis pencereyi ikiye boler; zaten acik olan one gelir"""
        if name not in self.panes:
            self._add(name, None, *self.desk.widest())
            self._listen()
        self.desk.show_dock(name)
        self._refresh()

    def close_pane(self, name):
        self.panes.pop(name).listen(False)
        self.desk.remove(name)
        self._listen()
        self._refresh()

    def clear(self):
        for name in list(self.panes):
            self.close_pane(name)

    def _usual(self):
        """Varsayilan duzenin topicleri"""
        topics, out = self.monitor.topics(), []
        for name, kinds in USUAL.items():
            alike = [t.name for t in topics if t.type in kinds and group_of(t) != PERFECT and 'depth' not in t.name]
            if name in alike or not alike and self.monitor.live:               # canlida sonradan yayinlanabilir
                out.append(name)
            elif alike:
                out.append(alike[0])
        return out

    def usual_layout(self):
        self.clear()
        docks = []
        for i, name in enumerate(self._usual()):               # ilk ikisi yan yana, digerleri onlarin altina
            docks.append(self._add(name, None, docks[i - 2 if i > 1 else 0] if docks else None,
                                   Qt.Vertical if i > 1 else Qt.Horizontal))
        self._listen()
        self._refresh()

    def saved(self):
        return {'panes': {name: pane.saved() for name, pane in self.panes.items()}, 'layout': self.desk.layout_state()}

    def _restore(self, saved):
        if not saved:
            self.usual_layout()
            return
        for name, pane in saved['panes'].items():
            self._add(name, pane)
        self.desk.restore_layout(saved['layout'])
        self._listen()
        self._refresh()

    # ------------------------------------------------------------ yenileme
    def showEvent(self, event):
        self.beat = 0
        self._listen()

    def hideEvent(self, event):
        self._listen()

    def _listen(self):
        """Sayfa ekrandayken butun topicler, degilken yalnizca ayri pencerelerinkiler dinlenir"""
        here, floating = self.isVisible(), {n for n, d in self.desk.docks.items() if d.isFloating()}
        self.monitor.listening = here
        if here:
            self.monitor.open()
        for name, pane in self.panes.items():
            pane.listen(here or name in floating)
        busy = here or bool(floating)
        if busy != self.timer.isActive():
            self.timer.start() if busy else self.timer.stop()

    def _tick(self):
        self.beat += 1
        if self.beat % 10 == 1:
            self._refresh()
        for pane in self.panes.values():
            if pane.isVisible():              # arkadaki sekmeler cizilmez, one gelince birikeni islerler
                pane.tick(self.beat)

    def _refresh(self):
        topics = {t.name: t for t in self.monitor.topics()}
        words = self.search.text().casefold().split()
        self.list.show_rows([Row(t.name, group_of(t), t.name, pace(t), f'{t.name}\n{t.type}') for t in topics.values()
                             if all(w in f'{t.name} {t.type}'.casefold() for w in words)], self.panes)
        self.list.setVisible(bool(topics))
        self.empty.setVisible(not topics)
        if self.monitor.error:
            self.empty.setText(f'ROS 2 açılamadı: {self.monitor.error}')
        elif not self.monitor.live:
            self.empty.setText('Bu kayıtta hiç topic yok.')
        elif self.beat * self.TICK > 2000:
            self.empty.setText('Topic yok. Simülasyonu başlatınca burada listelenir.')
        for name, pane in self.panes.items():
            topic, title = topics.get(name), self.desk.docks[name].title
            pane.describe(topic)
            title.state.setText('donduruldu' if pane.pause.isChecked() else
                                pace(topic) if topic or self.monitor.live else 'kayıtta yok')
            title.setToolTip(f'{name}\n{topic.type}' if topic else name)
