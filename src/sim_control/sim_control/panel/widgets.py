"""Sayfalarin ortak parcalari: ayar kutulari, kisalan yazi, cizgi dugme ve paneli dondurmayan uzun is"""
import math
import time
from typing import NamedTuple

from PyQt5.QtCore import QObject, QPointF, QRectF, QSize, Qt, QTimer, pyqtSignal
from PyQt5.QtGui import QColor, QIcon, QPainter, QPen, QPixmap, QPolygonF
from PyQt5.QtWidgets import (QCheckBox, QComboBox, QDoubleSpinBox, QGridLayout, QGroupBox, QHBoxLayout, QHeaderView,
                             QLabel, QSizePolicy, QSlider, QToolButton, QTreeWidget, QTreeWidgetItem, QVBoxLayout,
                             QWidget)


class Work(QObject):
    """Uzun isi paneli dondurmadan, olay dongusunun arasinda parca parca yapar. steps: arada bir yield eden uretec"""
    advanced, finished, failed = pyqtSignal(object), pyqtSignal(), pyqtSignal(str)
    SLICE = 0.03                              # s

    def __init__(self, parent, steps):
        super().__init__(parent)
        self.steps, self.timer = steps, QTimer(self, interval=0, timeout=self._go)
        self.timer.start()

    def _go(self):
        end, news = time.perf_counter() + self.SLICE, None
        try:
            while time.perf_counter() < end:
                news = next(self.steps)
        except StopIteration:
            self.stop()
            self.finished.emit()
        except Exception as e:                # bozuk bir kayit paneli kapatmasin
            self.stop()
            self.failed.emit(str(e))
        else:
            self.advanced.emit(news)

    def stop(self):
        self.timer.stop()
        self.steps.close()


class ElidedLabel(QLabel):
    """Sigmayan yaziyi uc noktayla kisaltir; side: Qt.ElideLeft bastan, Qt.ElideRight sondan"""

    def __init__(self, text='', side=Qt.ElideRight):
        super().__init__(text)
        self.side = side
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Preferred)

    def minimumSizeHint(self):
        return QSize(30, super().minimumSizeHint().height())

    def paintEvent(self, event):
        g = QPainter(self)
        g.drawText(self.contentsRect(), self.alignment() | Qt.AlignVCenter,
                   self.fontMetrics().elidedText(self.text(), self.side, self.contentsRect().width()))


class ToolIcon(QToolButton):
    """Koyu zeminde gorunen, cizgiyle cizilmis kucuk dugme"""

    def __init__(self, shape, hint, checkable=False):
        super().__init__()
        self.setToolTip(hint)
        self.setAutoRaise(True)
        self.setCheckable(checkable)
        icon = QIcon()
        for state, color in ((QIcon.Off, '#9fabb6'), (QIcon.On, '#f2b134')):
            picture = QPixmap(32, 32)
            picture.fill(Qt.transparent)
            g = QPainter(picture)
            g.setRenderHint(QPainter.Antialiasing)
            g.setPen(QPen(QColor(color), 3, Qt.SolidLine, Qt.RoundCap, Qt.RoundJoin))
            getattr(self, '_' + shape)(g)
            g.end()
            icon.addPixmap(picture, QIcon.Normal, state)
        self.setIcon(icon)

    @staticmethod
    def _lines(g, *points):
        g.drawPolyline(QPolygonF([QPointF(x, y) for x, y in points]))

    def _cross(self, g):
        self._lines(g, (9, 9), (23, 23))
        self._lines(g, (9, 23), (23, 9))

    def _play(self, g):
        self._lines(g, (11, 8), (24, 16), (11, 24), (11, 8))

    def _stop(self, g):
        g.drawRect(QRectF(9, 9, 14, 14))

    def _pause(self, g):
        self._lines(g, (12, 8), (12, 24))
        self._lines(g, (20, 8), (20, 24))

    def _fields(self, g):
        for y in (9, 16, 23):
            self._lines(g, (7, y), (7.5, y))
            self._lines(g, (13, y), (25, y))

    def _detach(self, g):
        g.drawRect(QRectF(6, 12, 14, 14))
        self._lines(g, (12, 12), (12, 6), (26, 6), (26, 20), (20, 20))


class Row(NamedTuple):
    key: str
    group: str
    text: str
    state: str = ''
    hint: str = ''
    alarm: bool = False                       # durum yazisi dikkat ceksin mi


class TickList(QTreeWidget):
    """Gruplanmis tiklenebilir satirlar. toggled: tik degisti; picked: tik kutusuna degil, ada tiklandi"""
    toggled, picked = pyqtSignal(str, bool), pyqtSignal(str)

    def __init__(self, groups):
        super().__init__()
        self.setColumnCount(2)
        self.setHeaderHidden(True)
        self.setIndentation(12)
        self.setTextElideMode(Qt.ElideLeft)                   # topicleri ayiran, adin sonudur
        self.setRootIsDecorated(False)
        self.header().setStretchLastSection(False)
        self.header().setSectionResizeMode(0, QHeaderView.Stretch)
        self.header().setSectionResizeMode(1, QHeaderView.ResizeToContents)
        self.rows, self.titles, self._ticked = {}, {}, False
        for name in groups:
            title = self.titles[name] = QTreeWidgetItem(self, [name])
            title.setFlags(Qt.ItemIsEnabled)
            title.setForeground(0, QColor('#8593a1'))
            title.setFirstColumnSpanned(True)
            title.setExpanded(True)
        self.itemChanged.connect(self._changed)
        self.itemClicked.connect(self._clicked)

    def _changed(self, row, column):
        if column == 0 and row.data(0, Qt.UserRole):
            self._ticked = True               # ayni tiklamanin itemClicked'i hemen ardindan gelir
            QTimer.singleShot(0, self._settle)
            self.toggled.emit(row.data(0, Qt.UserRole), row.checkState(0) == Qt.Checked)

    def _settle(self):
        self._ticked = False

    def _clicked(self, row):
        if not self._ticked and row.data(0, Qt.UserRole):
            self.picked.emit(row.data(0, Qt.UserRole))

    def select(self, key):
        self.setCurrentItem(self.rows.get(key))

    def show_rows(self, rows, ticked):
        """Listeyi rows'a uydurur; ayni kalan satirlara dokunmaz"""
        self.blockSignals(True)
        for key in set(self.rows) - {r.key for r in rows}:
            old = self.rows.pop(key)
            old.parent().removeChild(old)
        for name, title in self.titles.items():
            wanted = [r for r in rows if r.group == name]
            for i, new in enumerate(wanted):
                row = self.rows.get(new.key)
                if row is None:
                    row = self.rows[new.key] = QTreeWidgetItem()
                    row.setData(0, Qt.UserRole, new.key)
                    row.setTextAlignment(1, Qt.AlignRight | Qt.AlignVCenter)
                if title.indexOfChild(row) != i:
                    if row.parent() is not None:
                        row.parent().removeChild(row)
                    title.insertChild(i, row)
                row.setCheckState(0, Qt.Checked if new.key in ticked else Qt.Unchecked)
                row.setText(0, new.text)
                row.setText(1, new.state)
                row.setForeground(1, QColor('#f6d58a' if new.alarm else '#d7dee6'))
                row.setToolTip(0, new.hint)
                row.setToolTip(1, new.hint)
            title.setHidden(not wanted)
        self.blockSignals(False)


class CalmSlider(QSlider):
    """Sayfa kaydirilirken fare tekeriyle yanlislikla degismez"""

    def wheelEvent(self, event):
        event.ignore()


class CalmSpin(QDoubleSpinBox):
    def __init__(self):
        super().__init__()
        self.setFocusPolicy(Qt.StrongFocus)

    def wheelEvent(self, event):
        super().wheelEvent(event) if self.hasFocus() else event.ignore()


class CalmCombo(QComboBox):
    def __init__(self):
        super().__init__()
        self.setFocusPolicy(Qt.StrongFocus)

    def wheelEvent(self, event):
        super().wheelEvent(event) if self.hasFocus() else event.ignore()


class Editor(QWidget):
    """Bir Parameter'in duzenleyicisi. changed: (anahtar, deger), yalnizca kullanici degistirince"""
    changed = pyqtSignal(str, object)

    def __init__(self, parameter):
        super().__init__()
        self.parameter = parameter
        row = QHBoxLayout(self)
        row.setContentsMargins(0, 0, 0, 0)
        self.build(row)
        for w in [self] + self.findChildren(QWidget):
            w.setToolTip(parameter.hint)

    def build(self, row):
        raise NotImplementedError

    def set(self, value):
        """Sinyal vermeden gosterir"""
        raise NotImplementedError

    @staticmethod
    def of(parameter):
        kind = {bool: Switch, str: Choice}.get(type(parameter.default), Number)
        return kind(parameter)


class Switch(Editor):
    def build(self, row):
        self.box = QCheckBox()
        self.box.toggled.connect(lambda on: self.changed.emit(self.parameter.key, on))
        row.addWidget(self.box)
        row.addStretch()

    def set(self, value):
        self.box.blockSignals(True)
        self.box.setChecked(value)
        self.box.blockSignals(False)


class Choice(Editor):
    def build(self, row):
        self.box = CalmCombo()
        for value, label in self.parameter.choices:
            self.box.addItem(label, value)
            if value.startswith('#'):         # renk secenegi
                sample = QPixmap(14, 14)
                sample.fill(QColor(value))
                self.box.setItemIcon(self.box.count() - 1, QIcon(sample))
        self.box.currentIndexChanged.connect(lambda i: self.changed.emit(self.parameter.key, self.box.itemData(i)))
        row.addWidget(self.box, 1)

    def set(self, value):
        self.box.blockSignals(True)
        self.box.setCurrentIndex(self.box.findData(value))
        self.box.blockSignals(False)


class Number(Editor):
    STEPS = 1000

    def build(self, row):
        p = self.parameter
        self.log = p.low > 0 and p.high / p.low >= 100         # genis aralikta kaydirici logaritmik
        self.slider = CalmSlider(Qt.Horizontal)
        self.slider.setRange(0, self.STEPS)
        self.spin = CalmSpin()
        self.spin.setRange(p.low, p.high)
        self.spin.setSingleStep(p.step)
        self.spin.setDecimals(max(0, -math.floor(math.log10(p.step) + 1e-9)))
        self.spin.setSuffix(' ' + p.unit if p.unit else '')
        self.spin.setKeyboardTracking(False)
        self.spin.setButtonSymbols(QDoubleSpinBox.NoButtons)       # kaydirici ve ok tuslari yeter
        self.spin.setAlignment(Qt.AlignRight)
        self.spin.setFixedWidth(104)
        self.slider.valueChanged.connect(self._slid)
        self.spin.valueChanged.connect(self._typed)
        row.addWidget(self.slider, 1)
        row.addWidget(self.spin)

    def _position(self, value):
        p = self.parameter
        share = math.log(value / p.low) / math.log(p.high / p.low) if self.log else (value - p.low) / (p.high - p.low)
        return round(share * self.STEPS)

    def _slid(self, position):
        p, share = self.parameter, position / self.STEPS
        value = p.low * (p.high / p.low) ** share if self.log else p.low + share * (p.high - p.low)
        self.spin.setValue(min(p.high, max(p.low, round(value / p.step) * p.step)))

    def _typed(self, value):
        self.slider.blockSignals(True)
        self.slider.setValue(self._position(value))
        self.slider.blockSignals(False)
        self.changed.emit(self.parameter.key, value)

    def set(self, value):
        self.spin.blockSignals(True)
        self.spin.setValue(value)
        self.spin.blockSignals(False)
        self.slider.blockSignals(True)
        self.slider.setValue(self._position(value))
        self.slider.blockSignals(False)


class GroupBox(QGroupBox):
    """Bir Group'un kutusu; basligindaki tik grubu acip kapatir"""
    changed = pyqtSignal(str, object)

    def __init__(self, group):
        super().__init__(group.title)
        self.group, self.editors, self.resets, self.defaults, self.silent = group, {}, {}, {}, False
        self.text = ' '.join([group.title, group.hint, group.switch] + [
            f'{p.label} {p.key} {p.hint} {" ".join(c[1] for c in p.choices)}' for p in group.parameters]).casefold()
        column = QVBoxLayout(self)
        column.setSpacing(6)
        if group.hint:
            hint = QLabel(group.hint)
            hint.setObjectName('hint')
            hint.setWordWrap(True)
            column.addWidget(hint)
        if group.switch:
            self.setCheckable(True)
            self.toggled.connect(lambda on: self.silent or self._changed(group.switch, on))
            self.defaults[group.switch] = group.enabled
        grid = QGridLayout()
        grid.setColumnStretch(1, 1)
        grid.setHorizontalSpacing(12)
        for i, p in enumerate(group.parameters):
            label = QLabel(p.label)
            label.setToolTip(p.hint)
            label.setMinimumWidth(190)
            reset = QToolButton()
            reset.setText('↺')
            reset.setAutoRaise(True)
            reset.setToolTip('Varsayılana döndür')
            reset.clicked.connect(lambda _, p=p: self._reset(p))
            keep = reset.sizePolicy()
            keep.setRetainSizeWhenHidden(True)
            reset.setSizePolicy(keep)
            editor = Editor.of(p)
            editor.changed.connect(self._changed)
            self.editors[p.key], self.resets[p.key], self.defaults[p.key] = editor, reset, p.default
            grid.addWidget(label, i, 0)
            grid.addWidget(editor, i, 1)
            grid.addWidget(reset, i, 2)
        if group.parameters:
            column.addLayout(grid)

    def _reset(self, parameter):
        self.editors[parameter.key].set(parameter.default)
        self._changed(parameter.key, parameter.default)

    def _changed(self, key, value):
        self._mark(key, value)
        self.changed.emit(key, value)

    def _mark(self, key, value):
        if key in self.resets:
            self.resets[key].setVisible(value != self.defaults[key])

    def set(self, key, value):
        if key == self.group.switch:
            self.silent = True                # sinyal engellenirse Qt ici etkinlestirip soldurmaz
            self.setChecked(value)
            self.silent = False
        else:
            self.editors[key].set(value)
            self._mark(key, value)

    def keys(self):
        return list(self.defaults)
