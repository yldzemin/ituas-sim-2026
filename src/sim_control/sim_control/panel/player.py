"""Bir kaydi izleme: bastan sona grafikler, canlidakiyle ayni Topicler, 3B gorunum ve Hakem, altta zaman cubugu"""
import os

from PyQt5.QtCore import QPointF, QRectF, Qt, QTimer, QUrl, pyqtSignal
from PyQt5.QtGui import QDesktopServices, QKeySequence, QPen
from PyQt5.QtWidgets import (QComboBox, QFrame, QHBoxLayout, QLabel, QLineEdit, QMessageBox, QPushButton, QScrollArea,
                             QShortcut, QSplitter, QTabWidget, QVBoxLayout, QWidget)

from ..export import export
from ..fields import read
from ..recording import Player
from . import memory
from .judge import JudgeTab, course_judge
from .live import BOAT, TEXT
from .scene import ScenePage
from .topics import PERFECT, FieldTree, TopicsPage, group_of
from .views import GRID, Canvas, Charts, LogChart, lap
from .widgets import Work

SPEEDS = (0.1, 0.25, 0.5, 1.0, 2.0, 5.0, 10.0, 25.0)
# Ilk acilista grafigi cizilenler: hiz, yon ve egim
FIRST_TICKS = {
    'nav_msgs/msg/Odometry': (('twist', 'twist', 'linear', 'x'), ('pose', 'pose', 'orientation', 'yön')),
    'sensor_msgs/msg/Imu': (('orientation', 'eğim', 'yalpa'), ('orientation', 'eğim', 'baş-kıç')),
}


class TimeBar(Canvas):
    """Kaydin zaman cubugu: basilan ya da suruklenen ana gidilir"""
    sought = pyqtSignal(float)
    EDGE = 9                                  # piksel

    def __init__(self, player):
        super().__init__()
        self.player = player
        self.setFixedHeight(34)
        self.setCursor(Qt.PointingHandCursor)

    def _moment(self, x):
        share = (x - self.EDGE) / max(1, self.width() - 2 * self.EDGE)
        return min(max(0.0, share), 1.0) * self.player.recording.duration

    def mousePressEvent(self, event):
        self.sought.emit(self._moment(event.localPos().x()))

    def mouseMoveEvent(self, event):
        super().mouseMoveEvent(event)
        if event.buttons() & Qt.LeftButton:
            self.sought.emit(self._moment(event.localPos().x()))

    def paint(self, g):
        wide, y = self.width() - 2 * self.EDGE, 23
        x = self.EDGE + wide * self.player.position / max(self.player.recording.duration, 1e-9)
        for color, end in ((GRID, self.width() - self.EDGE), (BOAT.darker(170), x)):
            g.setPen(QPen(color, 4, Qt.SolidLine, Qt.RoundCap))
            g.drawLine(QPointF(self.EDGE, y), QPointF(end, y))
        g.setPen(Qt.NoPen)
        g.setBrush(BOAT)
        g.drawEllipse(QPointF(x, y), 6, 6)
        if self.mouse is not None:
            g.setPen(TEXT)
            left = min(max(0.0, self.mouse.x() - 40), self.width() - 80.0)
            g.drawText(QRectF(left, 0, 80, 15), Qt.AlignCenter, lap(self._moment(self.mouse.x()), 1))


class LogCharts(QWidget):
    """Solda kayittaki butun olcumler, sagda tiklenenlerin bastan sona grafigi"""
    sought = pyqtSignal(float)
    TICK = 50                                 # ms

    def __init__(self, player, saved=None):
        super().__init__()
        self.player, self.recording = player, player.recording
        self.window, self.hover, self.beat = (0.0, max(self.recording.duration, 0.1)), None, 0
        self.fields = {}                      # (topic, *alan yolu) -> Field, konumun anindaki
        self.queue, self.work = [], None      # okunmayi bekleyen topicler; su an okunan
        self._build()
        self.timer = QTimer(self, interval=self.TICK, timeout=self._tick)
        for name, channel in self.recording.channels.items():
            if channel.measured:
                self._read(name, 0)
        self.tree.show_fields(self.fields)
        ticks = [tuple(p) for p in saved['ticks']] if saved else []
        self.tree.tick([p for p in ticks if p in self.fields] or self._first_ticks())
        used = {p[0] for p in self.tree.ticks()}
        for path, row in self.tree.rows.items():
            if len(path) == 1:                # onlarca topicin hepsi acik olursa aranan bulunmaz
                row.setExpanded(path[0] in used)
        self.arrange()

    def _build(self):
        self.search = QLineEdit(placeholderText='Alan ara…', clearButtonEnabled=True)
        self.search.textChanged.connect(self._filter)
        self.tree = FieldTree()
        self.tree.setColumnWidth(0, 240)
        self.tree.ticked.connect(self.arrange)
        left = QWidget()
        column = QVBoxLayout(left)
        column.setContentsMargins(14, 8, 8, 8)
        column.addWidget(self.search)
        column.addWidget(self.tree, 1)

        self.note = QLabel()
        self.note.setObjectName('hint')
        whole = QPushButton('Tamamını göster')
        whole.clicked.connect(self.show_all)
        bar = QHBoxLayout()
        bar.addWidget(self.note, 1)
        bar.addWidget(whole)
        inside = QWidget()
        inside.setObjectName('page')
        plots = QVBoxLayout(inside)
        plots.setContentsMargins(0, 0, 0, 0)
        plots.setSpacing(6)
        self.charts = Charts(plots, self._chart)
        area = QScrollArea(widgetResizable=True)
        area.setFrameShape(QFrame.NoFrame)
        area.setWidget(inside)
        right = QWidget()
        column = QVBoxLayout(right)
        column.setContentsMargins(0, 8, 10, 8)
        column.addLayout(bar)
        column.addWidget(area, 1)
        both = QSplitter(Qt.Horizontal, childrenCollapsible=False)
        both.addWidget(left)
        both.addWidget(right)
        both.setStretchFactor(1, 1)
        both.setSizes([390, 730])
        row = QHBoxLayout(self)
        row.setContentsMargins(0, 0, 0, 0)
        row.addWidget(both)

    def _chart(self, title, unit):
        chart = LogChart(title, unit)
        chart.windowed.connect(self.zoom)
        chart.sought.connect(self.sought)
        chart.hovered.connect(self._hovered)
        return chart

    def _filter(self, text):
        self.tree.filter(text.casefold().split())

    # ------------------------------------------------------------ alanlar
    def _read(self, name, index):
        message = self.recording.message(self.recording.channels[name], index)
        self.fields.update({(name, *path): field for path, field in read(message).items()
                            if field.number is not None and path[0] != 'header'})

    def _first_ticks(self):
        out = []
        for kind, paths in FIRST_TICKS.items():
            name = next((t.name for t in self.player.topics() if t.type == kind and group_of(t) != PERFECT), None)
            out += [(name, *path) for path in paths]
        return out

    def arrange(self):
        """Grafikleri tiklere uydurur; henuz okunmamis topicleri okumaya baslar"""
        ticks, channels = self.tree.ticks(), self.recording.channels
        for name in dict.fromkeys(p[0] for p in ticks):
            if channels[name].series is None and name not in self.queue and name != self._reading():
                self.queue.append(name)
        ready = {p: channels[p[0]].series[p[1:]] for p in ticks if p[1:] in (channels[p[0]].series or ())}
        self.tree.tick(self.charts.arrange({p: unit for p, (unit, _) in ready.items()}), False)
        for chart, colors in self.charts.values():
            chart.set_lines([(p[-1], k, channels[p[0]].stamps, ready[p][1]) for p, k in colors.items()])
        self._read_next()
        self._draw()

    def _reading(self):
        return self.work.name if self.work is not None else None

    def _read_next(self):
        if self.work is None and self.queue:
            name = self.queue.pop(0)
            self.work = Work(self, self.recording.read_series(name))
            self.work.name, self.work.share = name, 0.0
            self.work.advanced.connect(self._reading_on)
            self.work.finished.connect(self._read_done)
            self.work.failed.connect(self._read_done)
        self._say()

    def _reading_on(self, share):
        self.work.share = share or self.work.share
        self._say()

    def _read_done(self, problem=''):
        name, self.work = self._reading(), None
        channel = self.recording.channels[name]
        channel.series = channel.series or {}                  # bozuk topic yeniden denenmesin
        self.arrange()
        if problem:
            self.note.setText(f'{name} okunamadı: {problem}')

    def _say(self):
        if self.work is not None:
            self.note.setText(f'{self.work.name} okunuyor… %{100 * self.work.share:.0f}')
        else:
            self.note.setText('Tıklanan ana gidilir. Tekerlek yakınlaştırır, sürükleyince kayar.' if self.charts else
                              'Grafiğini görmek istediğiniz alanları soldan tikleyin.')

    # ------------------------------------------------------------ pencere
    def zoom(self, start, end):
        whole = max(self.recording.duration, 0.1)
        span = min(max(end - start, 0.05), whole)
        start = min(max(0.0, start), whole - span)
        self.window = start, start + span
        self._draw()

    def show_all(self):
        self.zoom(0.0, self.recording.duration)

    def _hovered(self, moment):
        self.hover = moment
        self._draw()

    def _draw(self):
        for chart, _ in self.charts.values():
            chart.show_window(*self.window, self.player.position, self.hover)

    # ------------------------------------------------------------ yenileme
    def showEvent(self, event):
        self.timer.start()

    def hideEvent(self, event):
        self.timer.stop()

    def _tick(self):
        self.beat += 1
        (start, end), position = self.window, self.player.position
        if self.player.flowing and not start <= position <= end:               # oynatilan yer gorunumden cikmasin
            self.zoom(position - 0.05 * (end - start), position + 0.95 * (end - start))
        self._draw()
        if self.beat % 5 == 1:
            for path, row in self.tree.rows.items():
                if len(path) == 1 and row.isExpanded() and not row.isHidden():
                    self._read(path[0], max(0, self.recording.channels[path[0]].upto(position) - 1))
            self.tree.show_fields(self.fields)

    def saved(self):
        return {'ticks': [list(p) for p in self.tree.ticks()]}

    def leave(self):
        self.timer.stop()
        if self.work is not None:
            self.work.stop()


class LogViewer(QWidget):
    """Acilmis kayit"""
    closed = pyqtSignal()
    TICK = 33                                 # ms

    def __init__(self, recording, title, saved=None):
        super().__init__()
        saved = saved or {}
        self.recording, self.title, self.player, self.work = recording, title, Player(recording), None
        self.charts = memory.restored(lambda s: LogCharts(self.player, s), saved.get('charts'))
        self.topics = memory.restored(lambda s: TopicsPage(self.player, s), saved.get('topics'))
        self.scene = memory.restored(lambda s: ScenePage(self.player, s), saved.get('scene'))
        found = course_judge(recording.settings())             # None: parkursuz kayit ya da gercek tekne
        self.judge = JudgeTab(self.player, found) if found is not None else None
        self._build()
        self.tabs.setCurrentIndex(int(saved.get('tab', 0)))
        self.timer = QTimer(self, interval=self.TICK, timeout=self._tick)
        self.timer.start()
        self.player.seek(0.0)

    def _build(self):
        back, self.writer = QPushButton('‹ Kayıtlar'), QPushButton('Dışa aktar')
        back.clicked.connect(self.closed)
        self.writer.setToolTip('Ölçümleri CSV, kamera görüntüsünü MP4 olarak kaydın klasörüne yazar')
        self.writer.clicked.connect(self.export)
        title = QLabel(f'{self.title}   ·   {lap(self.recording.duration)}')
        title.setObjectName('heading')
        head = QHBoxLayout()
        head.setContentsMargins(14, 0, 10, 0)
        head.addWidget(back)
        head.addSpacing(8)
        head.addWidget(title, 1)
        head.addWidget(self.writer)
        self.tabs = QTabWidget()
        self.tabs.setDocumentMode(True)
        for name, page in (('Grafikler', self.charts), ('Topicler', self.topics), ('3B görünüm', self.scene)):
            self.tabs.addTab(page, name)
        if self.judge is not None:
            self.tabs.addTab(self.judge, 'Hakem')

        self.button = QPushButton('Oynat')
        self.button.setFixedWidth(92)
        self.button.clicked.connect(self.toggle)
        self.speed = QComboBox()
        self.speed.setToolTip('Oynatma hızı')
        for speed in SPEEDS:
            self.speed.addItem(f'{speed:g}×', speed)
        self.speed.setCurrentIndex(SPEEDS.index(1.0))
        self.speed.currentIndexChanged.connect(self._speed_changed)
        self.bar, self.clock = TimeBar(self.player), QLabel()
        self.bar.sought.connect(self.player.seek)
        self.charts.sought.connect(self.player.seek)
        self.clock.setMinimumWidth(190)
        self.clock.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
        self.clock.setToolTip('Kaydın başından beri geçen süre ve o anki sistem saati')
        foot = QHBoxLayout()
        foot.setContentsMargins(14, 0, 14, 10)
        foot.addWidget(self.button)
        foot.addWidget(self.speed)
        foot.addWidget(self.bar, 1)
        foot.addWidget(self.clock)
        column = QVBoxLayout(self)
        column.setContentsMargins(0, 10, 0, 0)
        column.addLayout(head)
        column.addWidget(self.tabs, 1)
        column.addLayout(foot)
        QShortcut(QKeySequence(Qt.Key_Space), self, self.toggle, context=Qt.WidgetWithChildrenShortcut)

    def toggle(self):
        self.player.play(not self.player.flowing)
        self._tick()

    def _speed_changed(self, index):
        self.player.speed = self.speed.itemData(index)

    def _tick(self):
        self.player.advance()
        self.button.setText('Duraklat' if self.player.flowing else 'Oynat')
        position = self.player.position
        self.clock.setText(f'{lap(position, 1)} / {lap(self.recording.duration)}   {self.recording.clock(position)}')
        self.bar.update()

    # ------------------------------------------------------------ disa aktarma
    def export(self):
        self.writer.setEnabled(False)
        self.folder = os.path.join(os.path.dirname(self.recording.files[0]), 'disa_aktarilan')
        self.work = Work(self, export(self.recording, self.folder))
        self.work.advanced.connect(self._exporting)
        self.work.finished.connect(self._exported)
        self.work.failed.connect(self._not_exported)

    def _exporting(self, news):
        if news is not None:
            self.writer.setText(f'{os.path.basename(news[0])} %{100 * news[1]:.0f}')

    def _export_over(self):
        self.work = None
        self.writer.setText('Dışa aktar')
        self.writer.setEnabled(True)

    def _exported(self):
        self._export_over()
        QDesktopServices.openUrl(QUrl.fromLocalFile(self.folder))

    def _not_exported(self, problem):
        self._export_over()
        QMessageBox.warning(self, 'Dışa aktarılamadı', problem)

    # ------------------------------------------------------------ kapanis
    def saved(self):
        return {'charts': self.charts.saved(), 'topics': self.topics.saved(), 'scene': self.scene.saved(),
                'tab': self.tabs.currentIndex()}

    def leave(self):
        self.timer.stop()
        if self.work is not None:
            self.work.stop()
        self.charts.leave()
        self.topics.timer.stop()
        self.scene.leave()
        if self.judge is not None:
            self.judge.leave()
