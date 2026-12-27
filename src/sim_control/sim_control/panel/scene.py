"""3B gorunum: tekne, lidar, gidilen yol, kamera ve isaretler tek sahnede, RViz gibi. Katmanlar layers.py'dedir"""
import math
import time
from contextlib import suppress

import numpy as np
from geometry_msgs.msg import PoseStamped
from PyQt5.QtCore import QPointF, QRectF, Qt, QTimer, pyqtSignal
from PyQt5.QtGui import QColor, QFontMetricsF, QPen
from PyQt5.QtWidgets import (QComboBox, QGridLayout, QHBoxLayout, QLabel, QPushButton, QSplitter, QVBoxLayout,
                             QWidget)

from ..frames import Frames, NoTransform
from .gl import Eye, Renderer
from .layers import GENERAL, GROUPS, FramesLayer, GridLayer, World, layer_for
from .live import BOAT, FAINT, TEXT
from .topics import pace
from .views import SURFACE, Canvas
from .widgets import Editor, Row, TickList

BASIC = {'grid': GridLayer, 'frames': FramesLayer}             # topice bagli olmayan katmanlar
USUAL = ('grid', '/robot_description', '/scan', '/odom')       # ilk acilista tikli olanlar
HULL, GOAL, GOAL_TYPE = 'base_link', '/goal_pose', 'geometry_msgs/msg/PoseStamped'
MEASURE, AIM = 'measure', 'aim'                                # fare araclari


def heading_of(matrix):
    return math.atan2(matrix[1, 0], matrix[0, 0])


class SceneView(Canvas):
    """Sahnenin goruntusu ve fare. Tuslar RViz'deki gibidir. aimed: hedef araciyla secilen (nokta, yon ya da None)"""
    aimed = pyqtSignal(object, object)
    HELP = '{}, tekerlek yakınlaştırır. Çift tıklanan yer ortaya gelir.'
    FOOT, DRAG = 26, 4                        # piksel: alt seridin boyu; bundan kisa hareket tiklama sayilir

    def __init__(self, world):
        super().__init__()
        self.world, self.eye = world, world.eye
        self.shapes, self.labels, self.cost = [], [], 0.0      # cost: son cizimin suresi, s
        self.tool, self.note = '', ''
        self.measured, self.goal = [], None   # olcumun noktalari; fare basiliyken hedefin yeri
        self.grip, self.dragged = None, False # farenin en son islenen yeri; basildigindan beri suruklendi mi
        self.setMinimumSize(240, 180)
        try:
            self.renderer, self.problem = Renderer(), ''
        except (RuntimeError, OSError) as e:  # OSError: libGL kurulu degil
            self.renderer, self.problem = None, f'3B görünüm açılamadı: {e}.\nEkran kartı sürücüsünü kontrol edin.'

    def show_scene(self, shapes, labels):
        self.shapes, self.labels = shapes, labels
        self.update()

    def set_tool(self, tool):
        self.tool, self.measured, self.goal, self.note = tool, [], None, ''
        self.setCursor(Qt.CrossCursor if tool else Qt.ArrowCursor)

    # ------------------------------------------------------------ fare
    def ground(self, spot):
        """Ekrandaki yerin su yuzeyindeki (z = 0) karsiligi; orada su gorunmuyorsa None"""
        start, way = self.eye.ray(spot.x(), spot.y(), self.width(), self.height())
        reach = -start[2] / way[2] if abs(way[2]) > 1e-9 else -1.0
        point = start + reach * way
        if self.eye.flat:                     # goz suyun altinda olsa da su cizilir
            return point
        return point if reach > 0 and np.linalg.norm(point - self.eye.center()) < 50 * self.eye.distance else None

    def mousePressEvent(self, event):
        self.grip, self.dragged = event.localPos(), False
        if self.tool == AIM and event.button() == Qt.LeftButton:
            self.goal = self.ground(self.grip)

    def mouseMoveEvent(self, event):
        if event.buttons() and self.grip is not None:
            step = event.localPos() - self.grip
            if self.dragged or step.manhattanLength() > self.DRAG:
                self.dragged = True
                if self.goal is None:
                    self._drag(event, step)
                    self.grip = event.localPos()
        self.mouse = event.localPos()         # yeniden cizimi sayfanin zamanlayicisi yapar

    def _drag(self, event, step):
        if event.buttons() & Qt.RightButton:
            self.eye.zoom(1.01 ** step.y())
        elif event.buttons() & Qt.MiddleButton or event.modifiers() & Qt.ShiftModifier or self.eye.flat:
            self.eye.slide(step.x(), step.y(), self.height())
        else:
            self.eye.turn(step.x(), step.y())

    def mouseReleaseEvent(self, event):
        if event.button() == Qt.LeftButton:
            if self.goal is not None:
                self.aimed.emit(self.goal, self._aimed_at(event.localPos()))
                self.goal = None
            elif self.tool == MEASURE and not self.dragged:
                point = self.ground(event.localPos())
                if point is not None:
                    self.measured = [*self.measured, point] if len(self.measured) == 1 else [point]
        self.update()

    def _aimed_at(self, spot):
        """Hedeften spot'a dogru yon; suruklenmediyse None"""
        there = self.ground(spot) if self.dragged else None
        return None if there is None else math.atan2(there[1] - self.goal[1], there[0] - self.goal[0])

    def mouseDoubleClickEvent(self, event):
        point = None if self.tool else self.ground(event.localPos())
        if point is not None:
            self.eye.look_at(point)

    def wheelEvent(self, event):
        spot, factor = event.posF(), 0.85 ** (event.angleDelta().y() / 120)
        before = self.ground(spot) if self.eye.flat else None
        self.eye.zoom(factor)
        if before is not None:                # ustten bakista farenin altindaki yer sabit kalir
            self.eye.look_at(self.eye.center() + before - self.ground(spot))
        self.update()

    # ------------------------------------------------------------ cizim
    def paint(self, g):
        if self.renderer is None:
            g.setPen(FAINT)
            g.drawText(self.rect().adjusted(20, 20, -20, -20), Qt.AlignCenter | Qt.TextWordWrap, self.problem)
            return
        start = time.perf_counter()
        g.drawImage(QPointF(0, 0), self.renderer.render(self.width(), self.height(), self.eye, self.shapes, SURFACE,
                                                        self.devicePixelRatioF()))
        self.cost = time.perf_counter() - start
        self._draw_labels(g)
        if self.goal is not None:
            yaw = self._aimed_at(self.mouse or self.grip)
            size = 0.12 * self.eye.distance
            ahead = self.goal + (np.zeros(3) if yaw is None else size * np.array([math.cos(yaw), math.sin(yaw), 0.0]))
            self._draw_segment(g, self.goal, ahead)
        ends = self._measure_ends()
        if ends:
            self._draw_segment(g, *ends)
        self._draw_foot(g, ends)

    def _spots(self, points):
        return [QPointF(x, y) if math.isfinite(x) else None for x, y in self.eye.project(points, self.width(), self.height())]

    def _draw_labels(self, g):
        """Ust uste binecek adlardan yalnizca ilki yazilir; yakinlasinca digerleri de gorunur"""
        measure, taken = QFontMetricsF(g.font()), []
        for (_, text), spot in zip(self.labels, self._spots([p for p, _ in self.labels])):
            if spot is None:
                continue
            box = QRectF(spot.x() + 6, spot.y() - 17, measure.horizontalAdvance(text) + 2, 16)
            if any(box.intersects(other) for other in taken):
                continue
            taken.append(box)
            g.setPen(SURFACE)
            g.drawText(box.translated(1, 1), Qt.AlignVCenter, text)
            g.setPen(TEXT)
            g.drawText(box, Qt.AlignVCenter, text)

    def _measure_ends(self):
        """Olculen iki nokta; ikincisi secilene kadar farenin altindaki yer"""
        if len(self.measured) == 1 and self.mouse is not None:
            here = self.ground(self.mouse)
            return None if here is None else (self.measured[0], here)
        return tuple(self.measured) if len(self.measured) == 2 else None

    def _draw_segment(self, g, start, end):
        a, b = self._spots([start, end])
        if a is not None and b is not None:
            g.setPen(QPen(BOAT, 2))
            g.drawLine(a, b)
            g.setBrush(BOAT)
            g.drawEllipse(a, 4, 4)
            g.drawEllipse(b, 2, 2)

    def _draw_foot(self, g, ends):
        g.fillRect(QRectF(0, self.height() - self.FOOT, self.width(), self.FOOT), QColor(17, 22, 27, 200))
        g.setPen(TEXT)
        box = QRectF(10, self.height() - self.FOOT, self.width() - 20, self.FOOT)
        g.drawText(box, Qt.AlignVCenter, self._text(ends))

    def _text(self, ends):
        if self.tool == AIM:
            return self.note or 'Hedefe basın, varışta bakılacak yöne sürükleyip bırakın'
        if self.tool == MEASURE:
            return (f'{np.linalg.norm(ends[1] - ends[0]):.2f} m' if ends else 'Ölçülecek iki noktaya sırayla tıklayın')
        here = self.ground(self.mouse) if self.mouse is not None else None
        if self.note or here is None:
            return self.note or self.HELP.format('Sol tuş kaydırır' if self.eye.flat else
                                                 'Sol tuş döndürür, Shift + sol tuş kaydırır')
        x, y, _ = self.world.seen_from_fixed(here)
        return f'x {x:.2f} m, y {y:.2f} m  ({self.world.fixed})' if self.world.fixed else f'x {x:.2f} m, y {y:.2f} m'

    def close_scene(self):
        if self.renderer is not None:
            self.renderer.close()


class LayerBox(QWidget):
    """Listeden secilen katmanin sorunu ve ayarlari"""

    def __init__(self):
        super().__init__()
        self.shown = None                     # ayarlari cizilen (katman, ayarlar)
        self.title, self.about = QLabel(), QLabel(wordWrap=True)
        self.title.setObjectName('heading')
        self.title.setIndent(0)
        self.about.setObjectName('hint')
        self.about.setTextInteractionFlags(Qt.TextSelectableByMouse)
        self.column = QVBoxLayout(self)
        self.column.setContentsMargins(0, 4, 0, 4)
        self.column.setSpacing(5)
        self.column.addWidget(self.title)
        self.column.addWidget(self.about)
        self.body = None

    def show_layer(self, title, about, layer):
        """layer: Layer, tikli degilse None"""
        self.title.setText(title)
        self.about.setText(about)
        self.about.setVisible(bool(about))
        options = layer.options() if layer else ()
        if self.shown == (layer, options):
            return
        self.shown = layer, options
        if self.body is not None:
            self.body.setParent(None)
            self.body.deleteLater()
        self.body = QWidget()
        grid = QGridLayout(self.body)
        grid.setContentsMargins(0, 0, 0, 0)
        grid.setColumnStretch(1, 1)
        for i, p in enumerate(options):
            label, editor = QLabel(p.label), Editor.of(p)
            label.setToolTip(p.hint)
            editor.set(layer.settings[p.key])
            editor.changed.connect(layer.change)
            grid.addWidget(label, i, 0)
            grid.addWidget(editor, i, 1)
        self.column.addWidget(self.body)


class ScenePage(QWidget):
    """Solda katmanlar, sagda sahne. Ekranda degilken cizmez ama yol gibi birikenleri toplamayi surdurur"""
    TICK, REST, SCAN = 33, 500, 0.5           # ms, ekrandayken; ms, degilken; s, listenin yenilenme araligi

    def __init__(self, monitor, saved=None):
        super().__init__()
        saved = saved or {}
        self.monitor, self.eye = monitor, Eye()
        self.world = World(monitor, self.eye)
        self.on = list(saved.get('on', USUAL))                 # tikliler; topici henuz yayinda olmayan da olabilir
        self.settings = dict(saved.get('settings', {}))        # anahtar -> ayarlar; tiki kalkinca da hatirlanir
        self.fixed = str(saved.get('fixed', ''))               # secilen sabit cerceve; bos: kendiliginden
        self.layers, self.chosen = {}, ''                      # tikli ve cizilebilir olanlar; ayarlari gorunen
        self.readers, self.restarts, self.epoch, self.due = (), 0, monitor.epoch, 0.0
        self._build()
        self.follow.setChecked(bool(saved.get('follow', True)))
        self.flat.setChecked(bool(saved.get('flat', False)))
        if 'eye' in saved:                    # dugmelerden sonra: 'Tekneyi izle' acilinca bakisi teknenin ustune alir
            x, y, z, self.eye.distance, self.eye.yaw, self.eye.pitch = map(float, saved['eye'])
            self.eye.focus = np.array([x, y, z])
        self.timer = QTimer(self, interval=self.TICK, timeout=self._tick)

    def _build(self):
        self.frame = QComboBox()
        self.frame.setToolTip('Sahnede sabit duran çerçeve (RViz: Fixed Frame).\n'
                              'base_link seçilirse dünya teknenin etrafında döner.')
        self.frame.activated.connect(self._fix)
        row = QHBoxLayout()
        row.addWidget(QLabel('Sabit çerçeve'))
        row.addWidget(self.frame, 1)
        self.list, self.box = TickList(GROUPS), LayerBox()
        self.list.setTextElideMode(Qt.ElideMiddle)             # /raw/... ile digerleri ayirt edilsin
        self.list.toggled.connect(self.toggle)
        self.list.picked.connect(self.choose)
        self.empty = QLabel(wordWrap=True)
        self.empty.setObjectName('hint')
        left = QWidget()
        column = QVBoxLayout(left)
        column.setContentsMargins(14, 0, 8, 14)
        column.addLayout(row)
        column.addWidget(self.list, 1)
        column.addWidget(self.empty)
        column.addWidget(self.box)

        self.view = SceneView(self.world)
        self.view.aimed.connect(self._send_goal)
        self.follow = self._button('Tekneyi izle', 'Görüntü tekneyle birlikte kayar', self._retrack)
        self.flat = self._button('Üstten', 'Harita gibi tam üstten, perspektifsiz bakış', self._flatten)
        self.tools = {MEASURE: self._button('Ölç', 'Su yüzeyindeki iki nokta arasındaki uzaklık',
                                            lambda on: self.use_tool(MEASURE if on else '')),
                      AIM: self._button('Hedef ver', f'Tıklanan yeri {GOAL} topicine yayınlar (RViz: 2D Goal Pose)',
                                        lambda on: self.use_tool(AIM if on else ''))}
        wipe, home = QPushButton('İzleri sil'), QPushButton('Görünümü sıfırla')
        wipe.setToolTip('Gidilen yolu ve biriken noktaları siler')
        wipe.clicked.connect(self.wipe)
        home.clicked.connect(self.reset_view)
        bar = QHBoxLayout()
        for w in (self.follow, self.flat, *self.tools.values()):
            bar.addWidget(w)
        bar.addStretch()
        bar.addWidget(wipe)
        bar.addWidget(home)
        for w in (self.tools[AIM], wipe):     # kayit izlenirken hedef verilemez, yol da kayittan gelir
            w.setVisible(self.monitor.live)
        right = QWidget()
        column = QVBoxLayout(right)
        column.setContentsMargins(0, 0, 10, 10)
        column.addLayout(bar)
        column.addWidget(self.view, 1)
        both = QSplitter(Qt.Horizontal, childrenCollapsible=False)
        both.addWidget(left)
        both.addWidget(right)
        both.setStretchFactor(1, 1)
        both.setSizes([330, 790])
        row = QHBoxLayout(self)
        row.setContentsMargins(0, 0, 0, 0)
        row.addWidget(both)

    @staticmethod
    def _button(text, hint, on_toggle):
        button = QPushButton(text, checkable=True)
        button.setToolTip(hint)
        button.toggled.connect(on_toggle)
        return button

    # ------------------------------------------------------------ katmanlar
    def toggle(self, key, on):
        if on and key not in self.on:
            self.on.append(key)
        elif not on and key in self.on:
            self.on.remove(key)
        self.choose(key)

    def choose(self, key):
        """Ayarlari gorunecek katman"""
        self.chosen = key
        self._refresh()

    def _match_layers(self):
        """Katmanlari tiklere ve yayindaki topiclere uydurur"""
        for key, layer in list(self.layers.items()):
            topic = self.world.topics.get(key)
            if key not in self.on or topic is not None and type(layer) is not layer_for(topic):
                self.settings[key] = layer.settings
                layer.close()
                del self.layers[key]
        for key in self.on:
            topic = self.world.topics.get(key)
            kind = BASIC.get(key) or topic and layer_for(topic)
            if key not in self.layers and kind:
                args = (self.world,) if key in BASIC else (self.world, key)
                try:
                    self.layers[key] = kind(*args, self.settings.get(key))
                except (ValueError, TypeError):                # kayitli ayar artik gecersiz
                    self.layers[key] = kind(*args)

    def _rows(self):
        rows = [Row(key, GENERAL, kind.TITLE) for key, kind in BASIC.items()]
        shown = {name: layer_for(t) for name, t in self.world.topics.items()}
        shown.update((k, type(layer)) for k, layer in self.layers.items() if k not in BASIC)
        for name, kind in sorted(shown.items()):
            if kind is not None:
                layer = self.layers.get(name)
                problem = layer.problem if layer else ''
                rows.append(Row(name, kind.GROUP, kind.TITLE if kind.GROUP == GENERAL else name, self._state(name, layer),
                                f'{kind.TITLE}: {name}' + (f'\n{problem}' if problem else ''), bool(problem)))
        return rows

    def _state(self, name, layer):
        """Yalnizca tikli topicler dinlenir, digerlerinin hizi bilinmez"""
        topic = self.world.topics.get(name)
        if layer is None:
            return '' if topic.publishers else 'yayıncı yok'
        return 'sorun var' if layer.problem else '' if layer.settled() else pace(topic)

    # ------------------------------------------------------------ bakis
    def _fix(self, index):
        self.fixed = self.frame.itemData(index) or ''
        self._refresh()
        self._move_eye(still=True)

    def _match_frame(self):
        """Sabit cerceveyi ve dunyayi (agacinin kokunu) belirler; dunya degisirse birikenler gecersizdir"""
        frames = self.world.frames
        names, auto = frames.names(), frames.main()
        items = [f'Otomatik ({auto})' if auto else 'Otomatik', *names]
        if self.fixed and self.fixed not in names:
            items.append(self.fixed)
        if items != [self.frame.itemText(i) for i in range(self.frame.count())]:
            self.frame.clear()
            for i, text in enumerate(items):
                self.frame.addItem(text, text if i else '')
        self.frame.setCurrentIndex(self.frame.findData(self.fixed))
        self.world.fixed = self.fixed if self.fixed in names else auto
        root = frames.root(self.world.fixed)
        if root != self.world.root:
            self.world.root = root
            self.wipe()

    def _move_eye(self, still=False):
        """Bakisi sabit cerceveye ya da tekneye baglar. still: goruntu sicramadan"""
        try:
            home = spot = self.world.place(self.world.fixed)
        except NoTransform:                   # henuz hicbir cerceve bilinmiyor
            return
        if self.follow.isChecked():
            with suppress(NoTransform):
                spot = self.world.place(HULL)
        self.eye.ride((spot[0, 3], spot[1, 3], 0.0), heading_of(home), still)

    def _retrack(self, on):
        self._move_eye(still=True)
        if on:
            self.eye.focus = np.zeros(3)

    def _flatten(self, on):
        self.eye.flat = on
        self.view.update()

    def reset_view(self):
        vars(self.eye).update(vars(Eye()))
        self.flat.setChecked(False)
        self.follow.setChecked(True)

    def wipe(self):
        for layer in self.layers.values():
            layer.reset()

    # ------------------------------------------------------------ araclar
    def use_tool(self, tool):
        topic = self.world.topics.get(GOAL)
        taken = tool == AIM and topic is not None and topic.type != GOAL_TYPE       # ROS ayni ada ikinci tur vermez
        tool = '' if taken else tool
        for name, button in self.tools.items():
            button.blockSignals(True)
            button.setChecked(name == tool)
            button.blockSignals(False)
        self.view.set_tool(tool)
        if taken:
            self._say(f'Hedef verilemez: {GOAL} başka bir türde yayınlanıyor ({topic.type})')
        if tool == AIM:                       # dinleyenler hedef secilene kadar baglansin
            self.monitor.advertise(GOAL, PoseStamped)
            if GOAL not in self.on:
                self.on.append(GOAL)

    def _send_goal(self, point, yaw):
        """yaw None ise tekneden hedefe dogru bakar. Konum sabit cerceveye gore yayinlanir"""
        if not self.world.fixed:
            self._say('Hedef gönderilemedi: henüz hiçbir çerçeve (TF) yok')
            return
        if yaw is None:
            yaw = 0.0
            with suppress(NoTransform):
                boat = self.world.place(HULL)
                yaw = math.atan2(point[1] - boat[1, 3], point[0] - boat[0, 3])
        x, y, _ = self.world.seen_from_fixed(point)
        yaw -= heading_of(self.world.place(self.world.fixed))
        goal = PoseStamped()
        goal.header.frame_id = self.world.fixed
        now = self.world.frames.latest(HULL) or 0.0            # simulasyon saati
        goal.header.stamp.sec, goal.header.stamp.nanosec = int(now), int(now % 1 * 1e9)
        goal.pose.position.x, goal.pose.position.y = float(x), float(y)
        goal.pose.orientation.z, goal.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        self.monitor.publish(GOAL, goal)
        self.use_tool('')
        degrees = math.degrees(math.atan2(math.sin(yaw), math.cos(yaw)))
        self._say(f'Hedef {GOAL} topicine gönderildi: x {x:.2f} m, y {y:.2f} m, yön {degrees:.0f}°')

    def _say(self, note):
        self.view.note = note
        QTimer.singleShot(6000, self._forget_note)

    def _forget_note(self):
        self.view.note = ''

    # ------------------------------------------------------------ yenileme
    def showEvent(self, event):
        if not self.readers:
            self.readers = ((self.monitor.reader('/tf_static'), True), (self.monitor.reader('/tf'), False))
        self._heavy(True)
        self.due = 0.0
        self.timer.start(self.TICK)

    def hideEvent(self, event):
        self._heavy(False)
        self.timer.setInterval(self.REST)

    def _heavy(self, on):
        for layer in self.layers.values():
            if getattr(layer, 'HEAVY', False):
                layer.listen(on)

    def _tick(self):
        if self.epoch != self.monitor.epoch:  # kayitta baska bir ana atlandi
            self.epoch, self.world.frames, self.restarts = self.monitor.epoch, Frames(), 0
            self.wipe()
        frames, now = self.world.frames, time.monotonic()
        for reader, static in self.readers:
            for _, message in reader.take():
                frames.feed(message, static)
        if frames.restarts != self.restarts:  # simulasyon yeniden baslatilmis
            self.restarts = frames.restarts
            self.wipe()
        if now >= self.due:
            self._refresh()
            self.due = now + self.SCAN
        for layer in list(self.layers.values()):
            try:
                layer.update()
            except ValueError as e:
                layer.problem = str(e)
            except Exception as e:            # bozuk tek bir mesaj sahneyi durdurmasin
                layer.problem = f'mesaj çizilemedi: {e}'
        if self.isVisible():
            self._move_eye()
            self.view.show_scene([s for layer in self.layers.values() for s in layer.shapes],
                                 [t for layer in self.layers.values() for t in layer.labels])
            self.timer.setInterval(max(self.TICK, int(3000 * self.view.cost)))  # yavas ekran kartinda panel takilmasin

    def _refresh(self):
        self.world.topics = {t.name: t for t in self.monitor.topics()}
        self._match_frame()
        self._match_layers()
        rows = self._rows()
        self.list.show_rows(rows, self.on)
        row = next((r for r in rows if r.key == self.chosen), None)
        self.list.select(self.chosen)
        self.box.setVisible(row is not None)
        if row is not None:
            layer = self.layers.get(row.key)
            topic = self.world.topics.get(row.key)
            about = layer.problem if layer and layer.problem else topic.type if topic else ''
            self.box.show_layer(row.text, about if layer else 'Göstermek için tikleyin.', layer)
        self.empty.setVisible(len(rows) == len(BASIC))
        self.empty.setText(f'ROS 2 açılamadı: {self.monitor.error}' if self.monitor.error else
                           'Simülasyonu başlatınca tekne, lidar, kamera ve yol burada listelenir.' if self.monitor.live
                           else 'Bu kayıtta 3B gösterilebilecek bir topic yok.')

    # ------------------------------------------------------------ kapanis
    def saved(self):
        self.settings.update((k, layer.settings) for k, layer in self.layers.items())
        e = self.eye
        return {'on': self.on, 'settings': self.settings, 'fixed': self.fixed, 'follow': self.follow.isChecked(),
                'flat': self.flat.isChecked(), 'eye': [*map(float, e.focus), e.distance, e.yaw, e.pitch]}

    def leave(self):
        self.timer.stop()
        for layer in self.layers.values():
            layer.close()
        self.view.close_scene()
