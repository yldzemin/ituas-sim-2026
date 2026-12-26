"""Calisan scriptin terminali: ciktisini gosterir, basilan tuslari ona gonderir"""
from PyQt5.QtCore import QRectF, Qt
from PyQt5.QtGui import QColor, QFont, QFontMetricsF, QPainter, QPen, QTextCharFormat, QTextCursor
from PyQt5.QtWidgets import QApplication, QMenu, QPlainTextEdit

from ..terminal import Screen, TerminalProcess
from .live import BOAT

BACKGROUND = QColor('#0d1115')


class Console(QPlainTextEdit):
    # Harf uretmeyen tuslarin terminaldeki karsiliklari
    KEYS = {Qt.Key_Up: '\x1b[A', Qt.Key_Down: '\x1b[B', Qt.Key_Right: '\x1b[C', Qt.Key_Left: '\x1b[D',
            Qt.Key_Home: '\x1b[H', Qt.Key_End: '\x1b[F', Qt.Key_Insert: '\x1b[2~', Qt.Key_Delete: '\x1b[3~',
            Qt.Key_PageUp: '\x1b[5~', Qt.Key_PageDown: '\x1b[6~', Qt.Key_Backtab: '\x1b[Z', Qt.Key_Tab: '\t',
            Qt.Key_Return: '\r', Qt.Key_Enter: '\r', Qt.Key_Backspace: '\x7f', Qt.Key_Escape: '\x1b'}

    def __init__(self):
        super().__init__(readOnly=True)
        self.setObjectName('console')
        self.setLineWrapMode(QPlainTextEdit.NoWrap)            # satirlari Screen boler
        self.setUndoRedoEnabled(False)
        self.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        self.setVerticalScrollBarPolicy(Qt.ScrollBarAlwaysOn)  # gelip gittikce sutun sayisi degismesin
        self.screen, self.process, self.formats, self.dropped = Screen(), None, {}, 0

    # ------------------------------------------------------------ calistirma
    def start(self, command, folder):
        if self.process is not None:
            self.say('yeniden başlatıldı')
        self.process = TerminalProcess(command, folder, self.screen.rows, self.screen.columns)

    def say(self, text):
        """Programin ciktisindan ayirt edilen, panele ait bir satir"""
        self.screen.feed(('\r\n' if self.screen.x else '') + f'\x1b[0;2m— {text} —\x1b[0m\r\n')
        self.draw()

    def refresh(self):
        if self.process is None:
            return
        text = self.process.read()
        if text:
            self.screen.feed(text)
            if self.screen.reply:
                self.process.write(self.screen.reply)
                self.screen.reply = b''
            self.draw()

    # ------------------------------------------------------------ gosterme
    def draw(self):
        """Degisen satirlari yeniden yazar"""
        everything, changed = self.screen.take()
        lines, bar = self.screen.lines, self.verticalScrollBar()
        follow = bar.value() >= bar.maximum() - 1              # kullanici yukari kaydirdiysa yerinde kalsin
        gone, self.dropped = self.screen.dropped - self.dropped, self.screen.dropped
        cursor = QTextCursor(self.document())
        cursor.beginEditBlock()
        if everything or gone >= self.blockCount():
            cursor.select(QTextCursor.Document)
            cursor.removeSelectedText()
            changed = range(len(lines))
        elif gone:
            cursor.movePosition(QTextCursor.NextBlock, QTextCursor.KeepAnchor, gone)
            cursor.removeSelectedText()
        known = self.document().blockCount()
        cursor.movePosition(QTextCursor.End)
        for _ in range(len(lines) - known):
            cursor.insertBlock()
        for _ in range(known - len(lines)):
            cursor.select(QTextCursor.BlockUnderCursor)
            cursor.removeSelectedText()
            cursor.movePosition(QTextCursor.End)
        for i in changed:
            cursor.setPosition(self.document().findBlockByNumber(i).position())
            cursor.movePosition(QTextCursor.EndOfBlock, QTextCursor.KeepAnchor)
            cursor.removeSelectedText()
            for text, style in lines[i].runs():
                cursor.insertText(text, self._format(style))
        cursor.endEditBlock()
        if follow:
            bar.setValue(bar.maximum())

    def _format(self, style):
        found = self.formats.get(style)
        if found is None:
            found = self.formats[style] = QTextCharFormat()
            color = QColor(style.color or '#d7dee6')
            background = QColor(style.background) if style.background else None
            if style.inverse:
                color, background = background or BACKGROUND, color
            if style.faint:
                color.setAlphaF(0.6)
            found.setForeground(color)
            if background is not None:
                found.setBackground(background)
            found.setFontWeight(QFont.Bold if style.bold else QFont.Normal)
            found.setFontItalic(style.italic)
            found.setFontUnderline(style.underline)
        return found

    def paintEvent(self, event):
        super().paintEvent(event)
        if self.process is None or not self.process.running or not self.screen.cursor_shown:
            return
        row, column = self.screen.cursor
        block = self.document().findBlockByNumber(row)
        if not block.isValid():
            return
        place = QTextCursor(block)
        place.setPosition(block.position() + min(column, block.length() - 1))
        cell = QRectF(self.cursorRect(place))
        width = QFontMetricsF(self.font()).horizontalAdvance('0')
        cell.translate(max(0, column - block.length() + 1) * width, 0)
        cell.setWidth(width)
        g = QPainter(self.viewport())
        if self.hasFocus():                   # tuslar buraya geliyor
            g.setOpacity(0.7)
            g.fillRect(cell, BOAT)
        else:
            g.setPen(QPen(BOAT, 1))
            g.drawRect(cell.adjusted(0, 0, -1, -1))

    def resizeEvent(self, event):
        super().resizeEvent(event)
        margin = 2 * self.document().documentMargin()
        columns = int((self.viewport().width() - margin) / QFontMetricsF(self.font()).horizontalAdvance('0'))
        rows = int((self.viewport().height() - margin) / self.cursorRect().height())
        size = max(3, rows), max(20, columns)
        if size != (self.screen.rows, self.screen.columns):
            self.screen.resize(*size)
            if self.process is not None:
                self.process.resize(*size)

    # ------------------------------------------------------------ klavye
    def focusNextPrevChild(self, forward):
        return False                          # Tab programa gitsin

    def keyPressEvent(self, event):
        control = event.modifiers() & Qt.ControlModifier
        if control and event.modifiers() & Qt.ShiftModifier and event.key() in (Qt.Key_C, Qt.Key_V):
            self.copy() if event.key() == Qt.Key_C else self.paste_text()
            return
        text = self.KEYS.get(event.key())
        if text is None and control and Qt.Key_A <= event.key() <= Qt.Key_Z:
            text = chr(event.key() - 64)
        self.send(text or event.text())

    def send(self, text):
        if self.process is not None and text:
            self.process.write(text.encode())
            self.verticalScrollBar().setValue(self.verticalScrollBar().maximum())

    def paste_text(self):
        self.send(QApplication.clipboard().text().replace('\n', '\r'))

    def contextMenuEvent(self, event):
        menu = QMenu(self)
        menu.addAction('Kopyala', self.copy).setEnabled(self.textCursor().hasSelection())
        menu.addAction('Yapıştır', self.paste_text).setEnabled(self.process is not None and self.process.running)
        menu.addAction('Hepsini seç', self.selectAll)
        menu.exec_(event.globalPos())
