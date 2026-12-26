"""Scripts menusu: solda calistirilabilir dosyalar, sagda her birinin terminali"""
import shlex

from PyQt5.QtCore import Qt, QTimer, QUrl, pyqtSignal
from PyQt5.QtGui import QColor, QDesktopServices
from PyQt5.QtWidgets import (QCompleter, QFileDialog, QHBoxLayout, QHeaderView, QInputDialog, QLabel, QLineEdit, QMenu,
                             QMessageBox, QPushButton, QSplitter, QTreeWidget, QTreeWidgetItem, QVBoxLayout, QWidget)

from ..scripts import ScriptCatalog, TypedCommand
from .console import Console
from .desk import Desk
from .live import FAINT
from .widgets import ToolIcon

GOOD, BAD, WAITING = QColor('#7fd6a2'), QColor('#ff8f85'), QColor('#f6d58a')


def clock(seconds):
    return f'{int(seconds) // 60}:{int(seconds) % 60:02d}'


class ScriptList(QTreeWidget):
    """Klasorlere gore gruplanmis scriptler ve durumlari"""
    chosen = pyqtSignal()
    started = pyqtSignal()                    # cift tiklama ya da Enter
    dropped = pyqtSignal(str)                 # listeden cikarilmak istenen klasor

    def __init__(self):
        super().__init__()
        self.setColumnCount(2)
        self.setHeaderHidden(True)
        self.setIndentation(12)
        self.setRootIsDecorated(False)
        self.header().setStretchLastSection(False)
        self.header().setSectionResizeMode(0, QHeaderView.Stretch)
        self.header().setSectionResizeMode(1, QHeaderView.ResizeToContents)
        self.shown, self.rows, self.scripts = None, {}, {}     # rows, scripts: key -> satir, Script
        self.currentItemChanged.connect(lambda *_: self.chosen.emit())
        self.itemActivated.connect(lambda row, _: row.data(0, Qt.UserRole) and self.started.emit())

    def show_groups(self, groups):
        content = [(title, folder, [s.key for s in scripts]) for title, folder, scripts in groups]
        self.scripts = {s.key: s for _, _, scripts in groups for s in scripts}
        if content == self.shown:
            return
        kept, self.shown, self.rows = self.current(), content, {}
        self.blockSignals(True)
        self.clear()
        for title, folder, scripts in groups:
            head = QTreeWidgetItem(self, [title])
            head.setFlags(Qt.ItemIsEnabled)
            head.setForeground(0, FAINT)
            head.setToolTip(0, folder or '')
            head.setData(0, Qt.UserRole + 1, folder)
            head.setFirstColumnSpanned(True)
            head.setExpanded(True)
            for script in scripts:
                row = self.rows[script.key] = QTreeWidgetItem(head, [script.name])
                row.setData(0, Qt.UserRole, script.key)
                row.setToolTip(0, script.path)
            if not scripts:
                empty = QTreeWidgetItem(head, ['(.py, .cpp ya da .sh dosyası yok)'])
                empty.setFlags(Qt.NoItemFlags)
                empty.setFirstColumnSpanned(True)
        self.select(kept.key if kept and kept.key in self.rows else next(iter(self.rows), None))
        self.blockSignals(False)
        self.chosen.emit()

    def select(self, key):
        self.setCurrentItem(self.rows.get(key))

    def current(self):
        row = self.currentItem()
        return self.scripts.get(row.data(0, Qt.UserRole)) if row is not None else None

    def contextMenuEvent(self, event):
        row = self.itemAt(event.pos())
        folder = row and row.data(0, Qt.UserRole + 1)
        if folder:
            menu = QMenu(self)
            menu.addAction('Klasörü listeden çıkar', lambda: self.dropped.emit(folder))
            menu.exec_(event.globalPos())


class ConsolePane(Console):
    """Bir scriptin penceresi; baslikta durum, yeniden baslatma ve durdurma dugmeleri vardir"""

    def __init__(self, script):
        super().__init__()
        self.script, self.arguments, self.reported = script, [], True
        self.again, self.halt = ToolIcon('play', 'Yeniden çalıştırır'), ToolIcon('stop', 'Durdurur (Ctrl+C)')

    @property
    def busy(self):
        return self.process is not None and not self.process.finished

    def launch(self, command, folder):
        try:
            self.start(command, folder)
        except OSError as e:
            self.say(f'başlatılamadı: {e.strerror}')
            return
        self.reported = False
        self.setFocus()                       # wasd gibi scriptler tuslari hemen alabilsin

    def follow(self):
        """Ciktiyi isler, biten programi bildirir"""
        self.refresh()
        if self.process is not None:
            self.process.poll()
            if not self.reported and self.process.finished:
                self.refresh()
                self.reported = True
                self.say(f'{self.process.outcome()[1]}, {self.process.seconds:.1f} sn')

    def state(self):
        """(yazi, renk)"""
        if self.process is None:
            return '', FAINT
        good, text = self.process.outcome()
        if self.process.running:
            return f'{text} {clock(self.process.seconds)}', WAITING if self.process.stopping else GOOD
        return text, FAINT if good else BAD


class ScriptsPage(QWidget):
    TICK = 40                                 # ms

    def __init__(self, saved=None, catalog=None):
        super().__init__()
        saved = saved or {}
        self.catalog = catalog or ScriptCatalog(folders=saved.get('folders', ()))
        self.arguments = dict(saved.get('arguments', {}))      # key -> metin
        self.typed = list(saved.get('typed', ()))              # elle yazilmis komutlar, en yenisi basta
        self.panes, self.leaving, self.beat = {}, [], 0        # leaving: penceresi kapanmis, durmasi beklenenler
        self._build()
        self.timer = QTimer(self, interval=self.TICK, timeout=self._tick)
        self.rescan()

    def _build(self):
        self.list, self.about = ScriptList(), QLabel(wordWrap=True)
        self.list.chosen.connect(self._describe)
        self.list.started.connect(self.run)
        self.list.dropped.connect(self._drop_folder)
        self.about.setObjectName('hint')
        self.about.setAlignment(Qt.AlignTop)
        self.about.setTextInteractionFlags(Qt.TextSelectableByMouse)
        self.options = QLineEdit(placeholderText='Argümanlar (isteğe bağlı)')
        self.options.textEdited.connect(self._remember)
        self.options.returnPressed.connect(self.run)
        self.run_button, self.stop_button = QPushButton('Çalıştır'), QPushButton('Durdur')
        self.run_button.setObjectName('start')
        self.stop_button.setObjectName('stop')
        self.run_button.clicked.connect(self.run)
        self.stop_button.clicked.connect(self.stop)
        self.edit_button, new_button, add_button = (QPushButton(t) for t in ('Düzenle', 'Yeni…', 'Klasör ekle…'))
        self.edit_button.setToolTip('Dosyayı varsayılan düzenleyicide açar')
        new_button.setToolTip('basic_scripts klasöründe örnekten yeni bir Python scripti oluşturur')
        self.edit_button.clicked.connect(self._edit)
        new_button.clicked.connect(self._new)
        add_button.clicked.connect(self._add_folder)
        left = QWidget()
        column = QVBoxLayout(left)
        column.setContentsMargins(14, 0, 8, 14)
        column.addWidget(self.list, 1)
        column.addWidget(self.about)
        column.addWidget(self.options)
        for buttons in ((self.run_button, self.stop_button), (self.edit_button, new_button, add_button)):
            row = QHBoxLayout()
            for w in buttons:
                row.addWidget(w)
            column.addLayout(row)

        self.desk = Desk('Soldan bir script seçip Çalıştır\'a basın, çıktısı burada görünür.\n'
                         'basic_scripts klasörüne koyduğunuz .py, .cpp ve .sh dosyaları listeye kendiliğinden gelir.')
        self.desk.closing.connect(self.close_pane)
        self.line = QLineEdit(placeholderText='Komut yazıp Enter\'a basın, örneğin: ros2 topic echo /odom')
        self.line.returnPressed.connect(self._run_line)
        self._suggest()
        right = QWidget()
        column = QVBoxLayout(right)
        column.setContentsMargins(0, 0, 10, 14)
        column.addWidget(self.desk, 1)
        column.addWidget(self.line)
        both = QSplitter(Qt.Horizontal, childrenCollapsible=False)
        both.addWidget(left)
        both.addWidget(right)
        both.setStretchFactor(1, 1)
        both.setSizes([330, 790])
        row = QHBoxLayout(self)
        row.setContentsMargins(0, 0, 0, 0)
        row.addWidget(both)

    def saved(self):
        return {'folders': self.catalog.folders, 'arguments': {k: v for k, v in self.arguments.items() if v},
                'typed': self.typed}

    # ------------------------------------------------------------ calistirma
    def run(self):
        script = self.list.current()
        if script is None:
            return
        try:
            arguments = shlex.split(self.arguments.get(script.key, ''))
        except ValueError:
            QMessageBox.warning(self, 'Argümanlar anlaşılmadı', 'Açılmış bir tırnak kapatılmamış.')
            return
        self._launch(script, arguments)

    def _run_line(self):
        text = self.line.text().strip()
        if text:
            self.typed = [text, *(t for t in self.typed if t != text)][:30]
            self._suggest()
            self.line.clear()
            self._launch(TypedCommand(text, self.catalog.workspace.root), [])

    def _launch(self, script, arguments):
        """Her scriptin tek penceresi vardir: calisiyorsa one gelir, bittiyse ayni yerde yeniden baslar"""
        pane = self.panes.get(script.key)
        if pane is None:
            pane = self.panes[script.key] = ConsolePane(script)
            pane.again.clicked.connect(lambda: self._launch(script, pane.arguments))
            pane.halt.clicked.connect(lambda: pane.process and pane.process.stop())
            neighbour = next((d for d in self.desk.docks.values() if not d.isFloating()), None)
            dock = self.desk.add(script.key, pane, (pane.again, pane.halt), neighbour)
            dock.title.name.setText(script.name)
            if neighbour is not None:
                self.desk.area.tabifyDockWidget(neighbour, dock)
        self.desk.show_dock(script.key)
        self.timer.start()
        if not pane.busy:
            pane.arguments = arguments
            # Pencere yerlesip satir ve sutun sayisi belli olunca baslar
            QTimer.singleShot(0, lambda: pane.launch(self.catalog.workspace.wrap(script.command(arguments)),
                                                     script.folder))

    def stop(self):
        script = self.list.current()
        pane = self.panes.get(script.key) if script else None
        if pane is not None and pane.busy:
            pane.process.stop()

    def close_pane(self, key):
        pane = self.panes.pop(key)
        if pane.busy:
            pane.process.stop()
            self.leaving.append(pane.process)
        self.desk.remove(key)
        self._show_states()

    def running(self):
        """Calisan scriptlerin adlari"""
        return [p.script.name for p in self.panes.values() if p.busy]

    def stop_all(self):
        """Hepsine birden Ctrl+C gonderir, kapanmalarini bekler"""
        busy = [p.process for p in self.panes.values() if p.busy] + self.leaving
        for process in busy:
            process.stop()
        for process in busy:
            process.wait()

    # ------------------------------------------------------------ yenileme
    def showEvent(self, event):
        self.rescan()
        self.timer.start()

    def _tick(self):
        """Gorunmeyen pencerenin ciktisi seyrek islenir; is parcacigi okudugu icin program beklemez"""
        self.beat += 1
        for pane in self.panes.values():
            if pane.isVisible() or self.beat % 10 == 0:
                pane.follow()
        if self.beat % 10 == 0:
            for process in self.leaving:
                process.poll()
            self.leaving = [p for p in self.leaving if p.running]
            self._show_states()
        if self.beat % 50 == 0 and self.isVisible():
            self.rescan()
        if not self.isVisible() and not self.leaving and not self.running():
            self.timer.stop()

    def rescan(self):
        self.list.show_groups(self.catalog.groups())
        self._show_states()

    def _show_states(self):
        for key, row in self.list.rows.items():
            text, color = self.panes[key].state() if key in self.panes else ('', FAINT)
            row.setText(1, text)
            row.setForeground(1, color)
        for key, pane in self.panes.items():
            text, color = pane.state()
            dock = self.desk.docks[key]
            dock.title.state.setText(f'<span style="color:{color.name()}">{text}</span>')
            dock.setWindowTitle(('● ' if pane.busy else '') + pane.script.name)
            pane.again.setVisible(not pane.busy)
            pane.halt.setVisible(pane.busy)
        script = self.list.current()
        self.run_button.setEnabled(script is not None)
        self.stop_button.setEnabled(script is not None and script.key in self.panes and self.panes[script.key].busy)

    def _describe(self):
        script = self.list.current()
        about = '' if script is None else script.about()
        self.about.setText(about.split('\n\n')[0])            # ilk paragraf yeter, tamami ipucunda
        self.about.setToolTip(about)
        self.options.setText('' if script is None else self.arguments.get(script.key, ''))
        self.options.setEnabled(script is not None)
        self.edit_button.setEnabled(script is not None)
        self._show_states()

    def _remember(self, text):
        script = self.list.current()
        if script is not None:
            self.arguments[script.key] = text

    def _suggest(self):
        completer = QCompleter(self.typed, self)
        completer.setCaseSensitivity(Qt.CaseInsensitive)
        self.line.setCompleter(completer)

    # ------------------------------------------------------------ dosyalar
    def _edit(self):
        script = self.list.current()
        path = getattr(script, 'source', None) or script.path  # paket programinda kaynak klasoru
        if not QDesktopServices.openUrl(QUrl.fromLocalFile(path)):
            QMessageBox.warning(self, 'Açılamadı', f'Dosyayı açacak bir program bulunamadı:\n{path}')

    def _new(self):
        name, accepted = QInputDialog.getText(self, 'Yeni script', 'Dosya adı:', text='kontrol.py')
        if not accepted or not name.strip():
            return
        try:
            path = self.catalog.create(name)
        except (ValueError, OSError) as e:
            QMessageBox.warning(self, 'Oluşturulamadı', str(e))
            return
        self.rescan()
        self.list.select(path)
        self._edit()

    def _add_folder(self):
        folder = QFileDialog.getExistingDirectory(self, 'Script klasörü ekle', self.catalog.home or '')
        if folder and folder not in self.catalog.folders:
            self.catalog.folders.append(folder)
            self.rescan()

    def _drop_folder(self, folder):
        if folder in self.catalog.folders:
            self.catalog.folders.remove(folder)
            self.rescan()
