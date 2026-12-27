"""Kontrol paneli: ros2 run sim_control panel

Ortami, suyu, akintiyi, ruzgari, surtunmeyi ve sensor kirliliklerini tikleyerek secer; simulasyonu baslatir.
Simulasyon acikken fizik ve sensor ayarlari aninda, Ortam sekmesi yeniden baslatinca uygulanir.
Sol menu: Sim (ayarlar), Scripts (kod calistirma), Topicler (canli ROS 2 verisi), 3B gorunum (RViz gibi),
Hakem (parkurda puanlama), Kayitlar (sensor verisini kaydetme ve sonradan izleme).
"""
import os
import signal
import sys
import time

from PyQt5.QtCore import QLocale, Qt, QTimer, pyqtSignal
from PyQt5.QtGui import QColor, QFont, QPalette
from PyQt5.QtWidgets import (QApplication, QComboBox, QDialog, QFileDialog, QFrame, QHBoxLayout, QLabel, QLineEdit,
                             QMainWindow, QMessageBox, QPlainTextEdit, QPushButton, QScrollArea, QStackedWidget,
                             QTreeWidget, QTreeWidgetItem, QVBoxLayout, QWidget)

from ..catalog import CATALOG
from ..config import SimulationConfig, presets
from ..gazebo import TOPICS, GazeboLink
from ..launcher import FOLDER, LAST_CONFIG, OLD_LOGS, SimulationProcess
from ..ros_topics import TopicMonitor
from . import memory
from .judge import JudgePage
from .live import LiveView
from .recordings import RecordingsPage
from .scene import ScenePage
from .scripts import ScriptsPage
from .topics import TopicsPage
from .views import lap
from .widgets import GroupBox

TICK = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'tik.png')
STYLE = '''
QWidget { font-size: 10pt; }
QMainWindow, QScrollArea, QStackedWidget, #page { background: #171d24; }
QGroupBox { background: #1d252e; border: 1px solid #2c3641; border-radius: 6px; margin-top: 12px; padding: 16px 12px 10px 12px; }
QGroupBox::title { subcontrol-origin: margin; left: 12px; padding: 0 5px; color: #eef2f5; font-weight: 600; }
QGroupBox::indicator, QCheckBox::indicator { width: 17px; height: 17px; border: 1px solid #55636f; border-radius: 4px; background: #11161b; }
QTreeWidget::indicator { width: 13px; height: 13px; border: 1px solid #55636f; border-radius: 3px; background: #11161b; }
QGroupBox::indicator:checked, QCheckBox::indicator:checked, QTreeWidget::indicator:checked { background: #f2b134; border-color: #f2b134; image: url(%s); }
QCheckBox::indicator:checked:disabled { background: #6d5a34; border-color: #6d5a34; }
QGroupBox::indicator:hover, QCheckBox::indicator:hover, QTreeWidget::indicator:hover { border-color: #f2b134; }
QTreeWidget { background: #11161b; border: 1px solid #2c3641; border-radius: 6px; outline: none; }
QTreeWidget::item { padding: 3px 4px; border: none; }
QTreeWidget::item:selected, QTreeWidget::branch:selected { background: #26313c; color: #ffffff; }
#menu { background: #11161b; border: none; border-radius: 0; padding: 6px 0; }
#menu::item { padding: 8px 10px; color: #b9c4ce; border-left: 3px solid #11161b; }
#menu::item:selected { background: #26313c; color: #ffffff; border-left: 3px solid #f2b134; }
#console { background: #0d1115; border: 1px solid #2c3641; font-family: monospace; }
#console:focus { border-color: #8d6f35; }
#paneTitle { background: #1d252e; border: 1px solid #2c3641; }
#paneTitle QToolButton { padding: 1px; }
QMainWindow::separator { background: #171d24; width: 6px; height: 6px; }
QMainWindow::separator:hover { background: #6d5a34; }
QTabBar { qproperty-drawBase: 0; }
QTabBar::tab { background: #1d252e; color: #9fabb6; border: 1px solid #2c3641; padding: 5px 12px; }
QTabBar::tab:selected { background: #26313c; color: #ffffff; border-top: 2px solid #f2b134; }
QHeaderView::section { background: #1d252e; color: #8593a1; border: none; padding: 4px 8px; }
QSplitter::handle { background: #171d24; }
QLineEdit, QDoubleSpinBox, QComboBox { background: #11161b; border: 1px solid #34404b; border-radius: 4px; padding: 3px 6px; min-height: 20px; }
QLineEdit:focus, QDoubleSpinBox:focus, QComboBox:focus { border-color: #f2b134; }
QDoubleSpinBox:disabled, QComboBox:disabled, QLabel:disabled { color: #5d6974; }
QSlider::groove:horizontal { height: 4px; background: #34404b; border-radius: 2px; }
QSlider::sub-page:horizontal { background: #8d6f35; border-radius: 2px; }
QSlider::handle:horizontal { width: 14px; margin: -5px 0; border-radius: 7px; background: #f2b134; }
QSlider::sub-page:horizontal:disabled { background: #34404b; }
QSlider::handle:horizontal:disabled { background: #55636f; }
QPushButton { background: #2a3540; border: 1px solid #3b4753; border-radius: 4px; padding: 6px 14px; }
QPushButton:hover { background: #33404c; }
QPushButton:checked { background: #3a3018; border-color: #f2b134; }
QPushButton:disabled { color: #66727d; background: #1f272f; }
QPushButton#start { background: #f2b134; color: #1a1306; border: none; font-weight: 600; }
QPushButton#start:hover { background: #ffc04a; }
QPushButton#start:disabled { background: #57492a; color: #a89a7c; }
QPushButton#stop { background: #8f3d2f; border: none; }
QPushButton#stop:disabled { background: #3a2a27; }
QPushButton#kill:checked { background: #c0392b; border-color: #c0392b; color: #ffffff; }
QPushButton#record:checked { background: #8f3d2f; border-color: #8f3d2f; }
QTabWidget::pane { border: none; }
#hint { color: #8593a1; font-size: 9pt; }
#heading { color: #eef2f5; font-weight: 600; margin-top: 6px; }
#score { color: #eef2f5; font-size: 15pt; font-weight: 600; }
#notice { background: #3a3018; color: #f6d58a; border-radius: 4px; padding: 7px 10px; }
#side { background: #1a2129; border-left: 1px solid #2c3641; }
QScrollBar { background: #11161b; border: none; }
QScrollBar:vertical { width: 12px; }
QScrollBar:horizontal { height: 12px; }
QScrollBar::handle { background: #34404b; border-radius: 4px; margin: 2px; }
QScrollBar::handle:vertical { min-height: 24px; }
QScrollBar::handle:horizontal { min-width: 24px; }
QScrollBar::handle:hover { background: #4a5864; }
QScrollBar::add-line, QScrollBar::sub-line { width: 0; height: 0; }
QScrollBar::add-page, QScrollBar::sub-page { background: none; }
QToolTip { background: #0d1115; color: #e8edf1; border: 1px solid #3b4753; padding: 4px; }
''' % TICK.replace('\\', '/')

# Sensor sekmelerindeki ayarlarin etkili olmasi icin takili olmasi gereken sensor
MOUNTED = {'lidar': ('world.lidar', 'Lidar'), 'camera': ('world.camera', 'Kamera'), 'imu': ('world.imu', 'IMU'),
           'depth': ('world.depth', 'Derinlik kamerası'), 'gps': ('world.gps', 'GPS')}


class SectionPage(QScrollArea):
    """Bir bolumun butun gruplari, asagi kayan sayfa"""

    def __init__(self, section, on_change):
        super().__init__()
        self.section = section
        self.setWidgetResizable(True)
        self.setFrameShape(QFrame.NoFrame)
        page = QWidget()
        page.setObjectName('page')
        column = QVBoxLayout(page)
        column.setContentsMargins(18, 10, 18, 18)
        column.setSpacing(8)
        if section.hint:
            hint = QLabel(section.hint)
            hint.setObjectName('hint')
            hint.setWordWrap(True)
            column.addWidget(hint)
        self.boxes = [GroupBox(g) for g in section.groups]
        for box in self.boxes:
            box.changed.connect(on_change)
            column.addWidget(box)
        column.addStretch()
        self.setWidget(page)

    def filter(self, words):
        """Aranan kelimeleri icermeyen gruplari gizler; gorunen kaldi mi"""
        shown = [all(w in box.text for w in words) for box in self.boxes]
        for box, show in zip(self.boxes, shown):
            box.setVisible(show)
        return any(shown)


class Menu(QTreeWidget):
    """Sol menu. Alt sayfasi olan baslik tiklaninca acilip kapanir. turned: gecilen sayfa"""
    turned = pyqtSignal(QWidget)

    def __init__(self):
        super().__init__()
        self.setObjectName('menu')
        self.setHeaderHidden(True)
        self.setIndentation(0)
        self.setRootIsDecorated(False)
        self.setExpandsOnDoubleClick(False)
        self.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        self.rows = {}                        # sayfa -> satir
        self.currentItemChanged.connect(lambda row, _: row and self._turn(row))
        self.itemClicked.connect(self._clicked)
        self.itemExpanded.connect(self._mark)
        self.itemCollapsed.connect(self._mark)

    def add_head(self, title):
        """Altina sayfa eklenecek baslik"""
        head = QTreeWidgetItem(self, [title])
        head.setData(0, Qt.UserRole + 1, title)
        head.setFlags(Qt.ItemIsEnabled)
        return head

    def add(self, title, page, head=None):
        row = self.rows[page] = QTreeWidgetItem(head or self, ['      ' + title if head else title])
        row.setData(0, Qt.UserRole, page)

    def _clicked(self, row):
        if row.childCount():
            row.setExpanded(not row.isExpanded())

    def _turn(self, row):
        page = row.data(0, Qt.UserRole)
        if page is not None:
            self.turned.emit(page)
        for i in range(self.topLevelItemCount()):
            self._mark(self.topLevelItem(i))

    def _mark(self, head):
        """Baslik kapaliyken acik sayfanin onun altinda oldugu belli olsun"""
        title = head.data(0, Qt.UserRole + 1)
        if title:
            here = self.currentItem() is not None and self.currentItem().parent() is head
            head.setText(0, f'{"▾" if head.isExpanded() else "▸"}  {title}')
            head.setForeground(0, QColor('#f2b134' if here and not head.isExpanded() else '#eef2f5'))

    def go(self, page):
        row = self.rows[page]
        if row.parent() is not None:
            row.parent().setExpanded(True)
        self.setCurrentItem(row)

    def show_only(self, pages, shown):
        """pages icinden yalnizca shown'dakileri gosterir"""
        for page in pages:
            self.rows[page].setHidden(page not in shown)


class Panel(QMainWindow):
    def __init__(self, config, link=None, monitor=None):
        super().__init__()
        self.config, self.link, self.monitor = config, link or GazeboLink(), monitor or TopicMonitor()
        self.simulation = SimulationProcess()
        self.pending = {}                     # gonderilmeyi bekleyen degisiklikler
        self.seen = {t: {} for t in TOPICS}   # simulasyondan en son okunan ayarlar
        self.sent = {}                        # anahtar -> gonderilme ani
        self.running_world = None             # calisan simulasyonun Ortam ayarlari (panelden baslatildiysa)
        self.setWindowTitle('ITUAS simülasyon paneli')
        self.resize(1320, 860)
        self._build()
        self.show_config()

        self.sender = QTimer(self, interval=80, singleShot=True, timeout=self._send)
        # lambda olmaz: panel silinirken cop toplayici onu bosaltir, zamanlayici yine cagirir ve surec coker
        QTimer(self, interval=100, timeout=self.refresh_live).start()
        QTimer(self, interval=400, timeout=self.refresh_state).start()
        self.refresh_state()

    # ------------------------------------------------------------ yerlesim
    def _build(self):
        self.preset = QComboBox()
        self.preset.addItem('Hazır ayar seç…', None)
        for name, note in presets().items():
            self.preset.addItem(name.replace('_', ' '), name)
            self.preset.setItemData(self.preset.count() - 1, note, Qt.ToolTipRole)
        self.preset.activated.connect(self._choose_preset)
        self.search = QLineEdit(placeholderText='Ayar ara…', clearButtonEnabled=True)
        self.search.setFixedWidth(220)
        self.search.textChanged.connect(self._filter)
        self.status = QLabel()
        self.status.setMinimumWidth(210)
        self.status.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
        self.status.setContentsMargins(0, 0, 10, 0)
        self.start_button, self.stop_button = QPushButton('Başlat'), QPushButton('Durdur')
        self.start_button.setObjectName('start')
        self.stop_button.setObjectName('stop')
        self.start_button.clicked.connect(self.start)
        self.stop_button.clicked.connect(self.simulation.stop)
        self.record_button = QPushButton(checkable=True)
        self.record_button.setObjectName('record')
        self.record_button.setMinimumWidth(92)
        self.record_button.setToolTip('Yayındaki bütün topicleri kaydeder; kayıtlar sol menüde Kayıtlar sayfasındadır')
        open_button, save_button, log_button = QPushButton('Aç…'), QPushButton('Kaydet…'), QPushButton('Günlük')
        open_button.clicked.connect(self._open)
        save_button.clicked.connect(self._save)
        log_button.clicked.connect(self._show_log)
        top = QHBoxLayout()
        top.setContentsMargins(14, 10, 14, 10)
        for w in (self.preset, open_button, save_button, self.search):
            top.addWidget(w)
        top.addStretch()
        self.kill_button = QPushButton('Acil durdur', checkable=True)
        self.kill_button.setObjectName('kill')
        self.kill_button.setToolTip('Motorların enerjisini keser. Yeniden basınca motorlar komut dinlemeye döner')
        self.kill_button.clicked.connect(self._kill)
        for w in (self.status, log_button, self.kill_button, self.record_button, self.stop_button, self.start_button):
            top.addWidget(w)

        self.notice = QLabel(wordWrap=True)
        self.notice.setObjectName('notice')

        self.menu, self.stack, self.boxes = Menu(), QStackedWidget(), {}
        self.menu.setFixedWidth(200)
        self.menu.turned.connect(self._turn_page)
        self.pages = [SectionPage(s, self._changed) for s in CATALOG.sections]
        sim = self.menu.add_head('Sim')
        for page in self.pages:
            self._add_page(page.section.title, page, sim)
            for box in page.boxes:
                self.boxes.update({key: box for key in box.keys()})
        state = memory.load()
        self.scripts = memory.restored(ScriptsPage, state.get('scripts'))
        self._add_page('Scripts', self.scripts)
        self.topics = memory.restored(lambda saved: TopicsPage(self.monitor, saved), state.get('topics'))
        self._add_page('Topicler', self.topics)
        self.scene = memory.restored(lambda saved: ScenePage(self.monitor, saved), state.get('scene'))
        self._add_page('3B görünüm', self.scene)
        self.judge = JudgePage(self.monitor, self.link)
        self._add_page('Hakem', self.judge)
        self.recordings = memory.restored(RecordingsPage, state.get('recordings'))
        self._add_page('Kayıtlar', self.recordings)
        self.record_button.clicked.connect(self.recordings.toggle)
        self.recordings.changed.connect(self._show_recording)
        self._show_recording()

        self.side = QFrame()
        self.side.setObjectName('side')
        self.side.setFixedWidth(400)
        self.live = LiveView()
        inner = QVBoxLayout(self.side)
        inner.setContentsMargins(14, 10, 14, 10)
        inner.addWidget(self.live)
        middle = QVBoxLayout()
        wrapper = QHBoxLayout()
        wrapper.setContentsMargins(18, 0, 18, 0)
        wrapper.addWidget(self.notice)
        middle.addLayout(wrapper)
        middle.addWidget(self.stack, 1)
        body = QHBoxLayout()
        body.setSpacing(0)
        body.addWidget(self.menu)
        body.addLayout(middle, 1)
        body.addWidget(self.side)
        root = QWidget()
        column = QVBoxLayout(root)
        column.setContentsMargins(0, 0, 0, 0)
        column.setSpacing(0)
        column.addLayout(top)
        column.addLayout(body, 1)
        self.setCentralWidget(root)
        self.menu.go(self.pages[0])

    def _add_page(self, title, page, head=None):
        self.stack.addWidget(page)
        self.menu.add(title, page, head)

    def _turn_page(self, page):
        self.stack.setCurrentWidget(page)
        self.side.setVisible(page in self.pages)               # digerlerinin genis alana ihtiyaci var
        self._update_notice()

    def _filter(self, text):
        words = text.casefold().split()
        shown = [page for page in self.pages if page.filter(words)]
        self.menu.show_only(self.pages, shown)
        if words and shown and self.stack.currentWidget() not in shown:
            self.menu.go(shown[0])

    # ------------------------------------------------------------ ayarlar
    def show_config(self):
        for key, value in self.config.values.items():
            self.boxes[key].set(key, value)

    def _kill(self, on):
        self.boxes['fault.stop'].set('fault.stop', on)
        self._changed('fault.stop', on)

    def _changed(self, key, value):
        self.config[key] = value
        for other in CATALOG.rivals(key):
            self.boxes[other].set(other, self.config[other])
        if CATALOG.target(key) in TOPICS:
            self.pending[key] = self.config[key]
            self.sender.start()
        self._update_notice()

    def _send(self):
        self.link.send(self.pending)
        self.sent.update(dict.fromkeys(self.pending, time.monotonic()))
        self.pending = {}

    def apply(self, config):
        """Butun ayarlari degistirir; simulasyon aciksa farklari gonderir"""
        self.pending.update({k: v for k, v in config.values.items()
                             if CATALOG.target(k) in TOPICS and v != self.config[k]})
        self.config = config
        self.show_config()
        self.sender.start()
        self._update_notice()

    def _choose_preset(self, index):
        self._load(self.config.with_preset, self.preset.itemData(index))

    def _open(self):
        self._load(SimulationConfig.load,
                   QFileDialog.getOpenFileName(self, 'Ayar dosyası aç', '', 'YAML (*.yaml *.yml)')[0])

    def _load(self, reader, name):
        if name:
            try:
                self.apply(reader(name))
            except ValueError as e:
                QMessageBox.warning(self, 'Ayar dosyası açılamadı', str(e))

    def _save(self):
        path, _ = QFileDialog.getSaveFileName(self, 'Ayarları kaydet', 'ayarlarim.yaml', 'YAML (*.yaml)')
        if path:
            try:
                self.config.save(path if path.endswith(('.yaml', '.yml')) else path + '.yaml')
            except OSError as e:
                QMessageBox.warning(self, 'Kaydedilemedi', str(e))

    # ------------------------------------------------------------ simulasyon
    def start(self):
        self.simulation.start(self.config)
        self.running_world = self.config.of('world')
        if self.recordings.along.isChecked():
            self.recordings.start(along_simulation=True)
        self.sent.clear()
        self.refresh_state()

    def _show_recording(self):
        recorder = self.recordings.recorder
        self.record_button.setChecked(recorder.running)
        self.record_button.setEnabled(not recorder.stopping)
        self.record_button.setText(f'● {lap(recorder.took)}' if recorder.running else '● Kayıt')

    def refresh_live(self):
        self.live.refresh(self.link)

    def refresh_state(self):
        self.simulation.poll()
        self.recordings.follow(self.simulation.running and not self.simulation.stopping)
        self.judge.follow()
        if self.running_world is not None and not self.simulation.running:       # simulasyonumuz az once kapandi
            self.running_world = None
            self.link.forget()
            if self.simulation.failed:
                self._report_failure()
        connected = bool(self.link.settings('physics'))
        if self.simulation.stopping:
            text, color = 'Kapanıyor…', '#f6d58a'
        elif self.simulation.running:
            text, color = ('Çalışıyor', '#7fd6a2') if connected else ('Açılıyor…', '#f6d58a')
        elif connected:
            text, color = 'Bağlı (terminalden başlatılmış)', '#7fd6a2'
        else:
            text, color = 'Simülasyon kapalı', '#8593a1'
        self.status.setText(f'<span style="color:{color}">●</span> {text}')
        self.start_button.setEnabled(not self.simulation.running and not connected)
        self.stop_button.setEnabled(self.simulation.running and not self.simulation.stopping)
        for target in TOPICS:
            self._follow(target)
        self._update_notice()

    def _follow(self, target):
        """Simulasyondaki degisiklikleri (ros2 param set, launch argumani, sinirlanan deger) panele yansitir"""
        now, old = self.link.settings(target), self.seen[target]
        self.seen[target] = now
        for key, value in now.items():
            fresh = time.monotonic() - self.sent.get(key, 0.0) < 1.5       # kendi degisikligimiz yolda olabilir
            if key not in CATALOG or key in self.pending or fresh or value == old.get(key) or value == self.config[key]:
                continue
            try:
                self.config[key] = value
            except ValueError:                # panelin araligi disinda, terminalden verilmis
                continue
            self.boxes[key].set(key, self.config[key])

    def _update_notice(self):
        lines, world = [], self.running_world or self.config.of('world')
        self.kill_button.setChecked(self.config['fault.stop'])
        if self.config['fault.stop']:
            lines.append('Acil durdurma basılı: motorlar çalışmaz.')
        if self.running_world is not None and self.running_world != self.config.of('world'):
            lines.append('Ortam ya da parkur değişti: Durdur ve Başlat ile geçerli olur.')
        page = self.stack.currentWidget()
        section = page.section if page in self.pages else None
        if section and section.target == 'sensors':
            kinds = {g.switch.split('.')[0] for g in section.groups} & set(MOUNTED)
            missing = [MOUNTED[k][1] for k in sorted(kinds) if not world[MOUNTED[k][0]]]
            if not world['world.sensor_effects']:
                lines.append('Bu sekme etkisiz: Ortam > Takılı sensörler > Sensör kirliliği düğümü kapalı.')
            elif missing:
                lines.append(f'{" ve ".join(missing)} takılı değil. Ortam > Takılı sensörler bölümünden açılır.')
        self.notice.setText('\n'.join(lines))
        self.notice.setVisible(bool(lines))

    def _report_failure(self):
        box = QMessageBox(QMessageBox.Warning, 'Simülasyon kapandı',
                          'Simülasyon beklenmedik şekilde kapandı. Son satırlar aşağıdaki ayrıntılarda.',
                          QMessageBox.Ok, self)
        box.setDetailedText(self.simulation.log_tail(60) or 'Günlük boş.')
        box.setAttribute(Qt.WA_DeleteOnClose)
        box.open()

    def _show_log(self):
        dialog = QDialog(self, windowTitle='Simülasyon günlüğü')
        dialog.setAttribute(Qt.WA_DeleteOnClose)
        dialog.resize(980, 560)
        view = QPlainTextEdit(readOnly=True)
        view.setFont(QFont('monospace', 9))
        view.setPlainText(self.simulation.log_tail() or 'Henüz günlük yok.')
        view.verticalScrollBar().setValue(view.verticalScrollBar().maximum())
        column = QVBoxLayout(dialog)
        column.addWidget(view)
        column.addWidget(QLabel(f'Önceki başlatmaların günlükleri: {os.path.join(FOLDER, OLD_LOGS[0])}'))
        dialog.show()

    def closeEvent(self, event):
        simulation, scripts = self.simulation.running and not self.simulation.stopping, self.scripts.running()
        if simulation or scripts:
            lines = [f'Çalışan scriptler durdurulacak: {", ".join(scripts)}'] if scripts else []
            lines += ['Süren kayıt tamamlanıp bitirilecek.'] if self.recordings.recorder.running else []
            lines += ['Simülasyon da kapatılsın mı?'] if simulation else []
            box = QMessageBox(QMessageBox.Question, 'Panel kapanıyor', '\n'.join(lines), parent=self)
            stop = box.addButton('Simülasyonu kapat' if simulation else 'Kapat', QMessageBox.AcceptRole)
            keep = box.addButton('Açık kalsın', QMessageBox.DestructiveRole) if simulation else None
            box.addButton('Vazgeç', QMessageBox.RejectRole)
            box.exec_()
            answer = box.clickedButton()
            if answer is None or answer not in (stop, keep):
                event.ignore()
                return
            if answer is stop:
                self.simulation.stop()
                self.simulation.wait()
        self._leave()
        event.accept()

    def _leave(self):
        """Scriptleri ve kaydi durdurur, duzeni yazar, dinlemeyi birakir"""
        self.recordings.leave()
        self.scripts.stop_all()
        try:
            memory.save({'scripts': self.scripts.saved(), 'topics': self.topics.saved(), 'scene': self.scene.saved(),
                         'recordings': self.recordings.saved()})
        except OSError as e:
            print(f'Panel düzeni kaydedilemedi: {e}', file=sys.stderr)
        self.scene.leave()
        self.judge.leave()
        self.monitor.close()

    def interrupt(self):
        """Terminalde Ctrl+C: sormadan, baslattigi simulasyonla birlikte kapanir"""
        self.simulation.stop()
        self.simulation.wait()
        self._leave()
        QApplication.quit()


def dark(app):
    app.setStyle('Fusion')
    p = QPalette()
    for role, color in ((QPalette.Window, '#171d24'), (QPalette.Base, '#11161b'), (QPalette.Button, '#2a3540'),
                        (QPalette.Text, '#d7dee6'), (QPalette.WindowText, '#d7dee6'), (QPalette.ButtonText, '#d7dee6'),
                        (QPalette.Highlight, '#f2b134'), (QPalette.HighlightedText, '#1a1306'),
                        (QPalette.AlternateBase, '#1d252e'), (QPalette.PlaceholderText, '#66727d')):
        p.setColor(role, QColor(color))
    app.setPalette(p)
    app.setStyleSheet(STYLE)


def main():
    QLocale.setDefault(QLocale.c())                           # ondalik ayirici ROS komutlarindaki gibi nokta
    app = QApplication(sys.argv[:1])
    dark(app)
    try:
        config = SimulationConfig.load(LAST_CONFIG)           # en son kullanilan ayarlar
    except ValueError:
        config = SimulationConfig()
    panel = Panel(config)
    # Sinyal, panel bir kilidi tutarken de gelebilir; kapanis o is bitince, olay dongusunden baslar
    signal.signal(signal.SIGINT, lambda *_: QTimer.singleShot(0, panel.interrupt))
    panel.show()
    sys.exit(app.exec_())


if __name__ == '__main__':
    main()
