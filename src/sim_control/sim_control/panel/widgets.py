"""Ayar kutulari: tek satirlik deger duzenleyiciler ve bunlari toplayan tiklenebilir gruplar"""
import math

from PyQt5.QtCore import Qt, pyqtSignal
from PyQt5.QtWidgets import (QCheckBox, QComboBox, QDoubleSpinBox, QGridLayout, QGroupBox, QHBoxLayout, QLabel,
                             QSlider, QToolButton, QVBoxLayout, QWidget)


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
        self.group, self.editors, self.resets, self.defaults = group, {}, {}, {}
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
            self.toggled.connect(lambda on: self._changed(group.switch, on))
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
            self.blockSignals(True)
            self.setChecked(value)
            self.blockSignals(False)
            # Sinyal kapaliyken Qt ici etkinlestirmez
            for editor in self.editors.values():
                editor.setEnabled(value)
        else:
            self.editors[key].set(value)
            self._mark(key, value)

    def keys(self):
        return list(self.defaults)
