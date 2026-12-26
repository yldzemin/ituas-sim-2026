"""Pencerelerin serbestce dizildigi alan; Topicler ve Scripts sayfalari kullanir

Pencereler basligindan suruklenip yan yana, alt alta ya da sekme olarak dizilir; ayri pencere de olabilir.
"""
from PyQt5.QtCore import QByteArray, Qt, pyqtSignal
from PyQt5.QtWidgets import QDockWidget, QHBoxLayout, QLabel, QMainWindow, QStackedWidget, QTabWidget, QWidget

from .widgets import ElidedLabel, ToolIcon


class PaneTitle(QWidget):
    """Pencere basligi: ad, durum ve dugmeler. Pencere buradan suruklenir"""

    def __init__(self, dock, name, buttons):
        super().__init__()
        self.setObjectName('paneTitle')
        self.setAttribute(Qt.WA_StyledBackground)
        self.name, self.state = ElidedLabel(name, Qt.ElideLeft), QLabel()
        self.state.setObjectName('hint')
        self.detach = ToolIcon('detach', 'Ayrı pencereye çıkarır ya da geri yerleştirir')
        self.cross = ToolIcon('cross', 'Kapatır')
        self.detach.clicked.connect(lambda: dock.setFloating(not dock.isFloating()))
        self.cross.clicked.connect(dock.close)
        row = QHBoxLayout(self)
        row.setContentsMargins(9, 2, 4, 2)
        row.setSpacing(3)
        row.addWidget(self.name, 1)
        row.addWidget(self.state)
        row.addSpacing(5)
        for w in (*buttons, self.detach, self.cross):
            row.addWidget(w)


class Dock(QDockWidget):
    closed = pyqtSignal(str)

    def __init__(self, name, content, buttons):
        super().__init__(name)
        self.setObjectName(name)              # duzen bu adla saklanir
        self.setWidget(content)
        self.name, self.title = name, PaneTitle(self, name, buttons)
        self.setTitleBarWidget(self.title)

    def closeEvent(self, event):
        self.closed.emit(self.name)


class Desk(QStackedWidget):
    """Pencere yokken hint yazisini gosterir. closing: kapat dugmesine basilan; moved: ayrilan ya da geri yerlesen var"""
    closing = pyqtSignal(str)
    moved = pyqtSignal()

    def __init__(self, hint):
        super().__init__()
        self.docks = {}
        label = QLabel(hint, wordWrap=True)
        label.setObjectName('hint')
        label.setAlignment(Qt.AlignCenter)
        self.area = QMainWindow()             # yerlestirme, sekme ve ayirma isini Qt yapar
        self.area.setWindowFlags(Qt.Widget)
        self.area.setContextMenuPolicy(Qt.NoContextMenu)
        self.area.setDockNestingEnabled(True)
        self.area.setTabPosition(Qt.AllDockWidgetAreas, QTabWidget.North)
        self.addWidget(label)
        self.addWidget(self.area)

    def add(self, name, content, buttons=(), beside=None, split=Qt.Horizontal):
        """beside'in yanina, o yoksa bos alana yerlestirir"""
        dock = self.docks[name] = Dock(name, content, buttons)
        dock.closed.connect(self.closing)
        dock.topLevelChanged.connect(lambda _: self.moved.emit())
        if beside is None:
            self.area.addDockWidget(Qt.TopDockWidgetArea, dock)
        else:
            self.area.splitDockWidget(beside, dock, split)
        self.setCurrentWidget(self.area)
        return dock

    def widest(self):
        """(en genis pencere, onu bolmek icin uygun yon)"""
        placed = [d for d in self.docks.values() if not d.isFloating()]
        if not placed:
            return None, Qt.Horizontal
        dock = max(placed, key=lambda d: d.width() * d.height() if d.isVisible() else 0)
        return dock, Qt.Horizontal if dock.width() > 1.3 * dock.height() else Qt.Vertical

    def show_dock(self, name):
        self.docks[name].show()
        self.docks[name].raise_()

    def remove(self, name):
        dock = self.docks.pop(name)
        self.area.removeDockWidget(dock)
        dock.deleteLater()
        self.setCurrentIndex(1 if self.docks else 0)

    def layout_state(self):
        return bytes(self.area.saveState().toHex()).decode()

    def restore_layout(self, state):
        self.area.restoreState(QByteArray.fromHex(state.encode()))
