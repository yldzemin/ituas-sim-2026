"""Kayitlar sayfasi: topicleri diske kaydeder, eski kayitlari listeler, secileni player.py'deki izleyicide acar"""
import os
import re
import shutil
import time

from PyQt5.QtCore import Qt, QUrl, pyqtSignal
from PyQt5.QtGui import QDesktopServices
from PyQt5.QtWidgets import (QCheckBox, QFileDialog, QHBoxLayout, QHeaderView, QLabel, QMessageBox, QPushButton,
                             QSplitter, QStackedWidget, QTreeWidget, QTreeWidgetItem, QVBoxLayout, QWidget)

from ..launcher import RECORDINGS, RecorderProcess
from ..recording import Recording, recordings
from .player import LogViewer
from .views import lap
from .widgets import Work

OURS = re.compile(r'\d{4}-\d\d-\d\d_\d\d-\d\d-\d\d(_\d+)?')      # kaydedicinin verdigi klasor adi


def size_text(size):
    return f'{size / 1e9:.1f} GB' if size >= 1e9 else f'{size / 1e6:.1f} MB'


def title_of(recording):
    """Kendi kayitlarimizda tarih, adi elle verilmis olanda adi"""
    moment = time.strftime('%d.%m.%Y  %H:%M:%S', time.localtime(recording.began))
    return moment if OURS.fullmatch(recording.name) else recording.name


class RecordingsPage(QStackedWidget):
    """changed: kayit basladi, bitti ya da suresi ilerledi"""
    changed = pyqtSignal()

    def __init__(self, saved=None, folder=RECORDINGS):
        super().__init__()
        saved = saved or {}
        self.folder, self.recorder = folder, RecorderProcess()
        self.items, self.chosen = [], None    # listedeki kayitlar; ayrintisi gorunen
        self.viewer, self.look = None, saved.get('viewer')     # acik kayit; izleyicinin hatirlanan duzeni
        self.work, self.recording = None, False                # acilmakta olan kayit; en son bakildiginda kayit suruyor muydu
        self.along_simulation = False         # suren kaydi simulasyon mu baslatti
        self._build()
        for box, key, usual in ((self.along, 'along', False), (self.camera, 'camera', True), (self.clouds, 'clouds', False)):
            box.setChecked(bool(saved.get(key, usual)))
        self._say('')
        self._show_chosen()

    def _build(self):
        self.button, self.state = QPushButton(), QLabel(wordWrap=True)
        self.button.clicked.connect(self.toggle)
        self.state.setObjectName('hint')
        self.along = QCheckBox('Simülasyonla birlikte')
        self.along.setToolTip('Başlat düğmesi kaydı da başlatır, simülasyon kapanınca kayıt biter')
        self.camera, self.clouds = QCheckBox('Kamera'), QCheckBox('Derinlik ve nokta bulutu')
        self.camera.setToolTip('Görüntüler JPEG olarak yazılır')
        self.clouds.setToolTip('Çok yer kaplar')
        options = QHBoxLayout()
        options.setSpacing(14)
        for w in (self.button, self.along, self.camera, self.clouds):
            options.addWidget(w)
        options.addStretch()

        self.list = QTreeWidget()
        self.list.setHeaderLabels(['Kayıt', 'Süre', 'Boyut'])
        self.list.setRootIsDecorated(False)
        self.list.header().setStretchLastSection(False)
        self.list.header().setSectionResizeMode(0, QHeaderView.Stretch)
        for column in (1, 2):
            self.list.header().setSectionResizeMode(column, QHeaderView.ResizeToContents)
        self.list.currentItemChanged.connect(self._choose)
        self.list.itemDoubleClicked.connect(self._open_chosen)
        other = QPushButton('Başka yerden aç…')
        other.setToolTip('ros2 bag record ile alınmış kayıtlar, örneğin gerçek teknenin kayıtları')
        other.clicked.connect(self._browse)
        left = QWidget()
        column = QVBoxLayout(left)
        column.setContentsMargins(0, 0, 8, 0)
        column.addWidget(self.list, 1)
        column.addWidget(other)

        self.title, self.about = QLabel(), QLabel(wordWrap=True)
        self.title.setObjectName('heading')
        self.about.setTextInteractionFlags(Qt.TextSelectableByMouse)
        self.contents = QTreeWidget()
        self.contents.setHeaderLabels(['Topic', 'Mesaj', 'Hız'])
        self.contents.setRootIsDecorated(False)
        self.contents.header().setStretchLastSection(False)
        self.contents.header().setSectionResizeMode(0, QHeaderView.Stretch)
        self.opener, self.finder, self.remover = QPushButton('Aç'), QPushButton('Klasörü göster'), QPushButton('Sil…')
        self.opener.setObjectName('start')
        self.opener.clicked.connect(self._open_chosen)
        self.finder.clicked.connect(self._show_folder)
        self.remover.clicked.connect(self._remove)
        buttons = QHBoxLayout()
        for w in (self.opener, self.finder, self.remover):
            buttons.addWidget(w)
        buttons.addStretch()
        self.details = QWidget()
        column = QVBoxLayout(self.details)
        column.setContentsMargins(8, 0, 0, 0)
        column.addWidget(self.title)
        column.addWidget(self.about)
        column.addWidget(self.contents, 1)
        column.addLayout(buttons)
        both = QSplitter(Qt.Horizontal, childrenCollapsible=False)
        both.addWidget(left)
        both.addWidget(self.details)
        both.setSizes([460, 640])
        self.shelf = QWidget()
        column = QVBoxLayout(self.shelf)
        column.setContentsMargins(18, 10, 18, 14)
        column.setSpacing(10)
        column.addLayout(options)
        column.addWidget(self.state)
        column.addWidget(both, 1)
        self.addWidget(self.shelf)

    # ------------------------------------------------------------ kaydetme
    def toggle(self):
        self.stop() if self.recorder.running else self.start()

    def start(self, along_simulation=False):
        if not self.recorder.running:
            self.recorder.start(self.folder, self.camera.isChecked(), self.clouds.isChecked())
            self.along_simulation = along_simulation
            self.refresh()

    def stop(self):
        self.recorder.stop()
        self.refresh()

    def follow(self, simulation_runs):
        """Arada bir cagrilir. Simulasyonla baslayan kayit onunla biter"""
        if self.along_simulation and not simulation_runs:
            self.along_simulation = False
            self.recorder.stop()
        self.refresh()

    def refresh(self):
        self.recorder.poll()
        running = self.recorder.running
        if self.recording and not running:
            self._recorded()
        elif running:
            path = self.recorder.path()
            size = sum(f.stat().st_size for f in os.scandir(path)) if os.path.isdir(path) else 0
            self._say(f'Kaydediliyor: {lap(self.recorder.took)}, {size_text(size)}')
        self.recording = running
        self.button.setText('Kaydı bitir' if running else 'Kaydı başlat')
        self.button.setEnabled(not self.recorder.stopping)
        self.camera.setEnabled(not running)
        self.clouds.setEnabled(not running)
        self.changed.emit()

    def _recorded(self):
        """Kayit az once bitti"""
        said = self.recorder.said()
        self._say(said[-1] if said else '')
        self.show_list()
        if self.recorder.process.returncode:
            box = QMessageBox(QMessageBox.Warning, 'Kayıt durdu', said[-1] if said else 'Kaydedici çalıştırılamadı.',
                              QMessageBox.Ok, self)
            box.setDetailedText('\n'.join(said[-60:]))
            box.setAttribute(Qt.WA_DeleteOnClose)
            box.open()

    # ------------------------------------------------------------ liste
    def showEvent(self, event):
        if self.viewer is None:
            self.show_list()

    def show_list(self):
        chosen = self.chosen.path if self.chosen else None
        self.items = [r for r in recordings(self.folder, self.items) if not r.active]
        self.list.blockSignals(True)
        self.list.clear()
        for recording in self.items:
            row = QTreeWidgetItem(self.list, [title_of(recording), 'yarım kalmış' if recording.damaged else
                                              lap(recording.duration), size_text(recording.size)])
            row.setTextAlignment(1, Qt.AlignRight | Qt.AlignVCenter)
            row.setTextAlignment(2, Qt.AlignRight | Qt.AlignVCenter)
            if recording.path == chosen:
                self.list.setCurrentItem(row)
        if self.list.currentItem() is None and self.items:
            self.list.setCurrentItem(self.list.topLevelItem(0))
        self.list.blockSignals(False)
        self._choose()
        if not self.state.text() and not self.items:
            self._say('Henüz kayıt yok. Kaydı başlatınca yayındaki bütün topicler (sensörler, kamera, teknenin hareketi) '
                      f'{self.folder} klasörüne yazılır.')

    def _say(self, text):
        self.state.setText(text)
        self.state.setVisible(bool(text))

    def _choose(self, *_):
        row = self.list.currentItem()
        self.chosen = self.items[self.list.indexOfTopLevelItem(row)] if row is not None else None
        self._show_chosen()

    def _show_chosen(self):
        self.details.setVisible(self.chosen is not None)
        if self.chosen is None:
            return
        settings = self.chosen.settings()
        self.title.setText(title_of(self.chosen))
        lines = ['Düzgün kapatılamamış. Açınca, yazılabilmiş bölümü kurtarılır.'] if self.chosen.damaged else []
        if settings is not None:
            lines += [f'{title}: {text}' for title, text in settings.summary().items()] or [
                'Varsayılan ayarlar: durgun gölet, kusursuz sensörler']
        self.about.setText('\n'.join(lines))
        self.about.setVisible(bool(lines))
        self.contents.clear()
        for name, (kind, count) in self.chosen.topics.items():
            rate = f'{(count - 1) / self.chosen.duration:.1f} Hz' if count > 2 and self.chosen.duration else ''
            row = QTreeWidgetItem(self.contents, [name, str(count), rate])
            row.setToolTip(0, kind)
            row.setTextAlignment(1, Qt.AlignRight | Qt.AlignVCenter)
            row.setTextAlignment(2, Qt.AlignRight | Qt.AlignVCenter)

    def _show_folder(self):
        QDesktopServices.openUrl(QUrl.fromLocalFile(self.chosen.path))

    def _remove(self):
        question = f'{title_of(self.chosen)} kaydı ({size_text(self.chosen.size)}) kalıcı olarak silinsin mi?'
        if QMessageBox.question(self, 'Kaydı sil', question) == QMessageBox.Yes:
            try:
                shutil.rmtree(self.chosen.path)
            except OSError as e:
                QMessageBox.warning(self, 'Silinemedi', str(e))
            self.show_list()

    # ------------------------------------------------------------ izleme
    def _browse(self):
        path, _ = QFileDialog.getOpenFileName(self, 'ROS 2 kaydı aç', '', 'ROS 2 kaydı (*.mcap *.db3 metadata.yaml)')
        if path:
            try:
                self.open(Recording(path))
            except ValueError as e:
                QMessageBox.warning(self, 'Kayıt açılamadı', str(e))

    def _open_chosen(self, *_):
        if self.chosen is not None:
            self.open(self.chosen)

    def open(self, recording):
        if self.work is None:
            self.opener.setEnabled(False)
            self.work = Work(self, recording.load())
            self.work.recording = recording
            self.work.advanced.connect(self._opening)
            self.work.finished.connect(self._opened)
            self.work.failed.connect(self._not_opened)

    def _opening(self, share):
        self.opener.setText(f'Açılıyor… %{100 * (share or 0):.0f}')

    def _opened(self):
        recording = self._open_over()
        if not recording.channels:
            self._not_opened(f'{recording.name} boş: içinde hiç mesaj yok')
            return
        self.viewer = LogViewer(recording, title_of(recording), self.look)
        self.viewer.closed.connect(self.close_viewer)
        self.addWidget(self.viewer)
        self.setCurrentWidget(self.viewer)

    def _open_over(self):
        self.opener.setText('Aç')
        self.opener.setEnabled(True)
        work, self.work = self.work, None
        return work.recording if work else None

    def _not_opened(self, problem):
        self._open_over()
        QMessageBox.warning(self, 'Kayıt açılamadı', problem)

    def close_viewer(self):
        if self.viewer is not None:
            self.look = self.viewer.saved()
            self.viewer.leave()
            self.removeWidget(self.viewer)
            self.viewer.deleteLater()
            self.viewer = None
            self.show_list()

    # ------------------------------------------------------------ kapanis
    def saved(self):
        return {'along': self.along.isChecked(), 'camera': self.camera.isChecked(), 'clouds': self.clouds.isChecked(),
                'viewer': self.viewer.saved() if self.viewer is not None else self.look}

    def leave(self):
        """Suren kaydi tamamlar, acik kaydi kapatir"""
        if self.work is not None:
            self.work.stop()
        if self.viewer is not None:
            self.viewer.leave()
        self.recorder.stop()
        self.recorder.wait()
