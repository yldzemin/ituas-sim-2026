"""Sozde terminal: programi gercek bir terminaldeymis gibi calistirir, yazdiklarini satirlara cevirir (Qt gerekmez)

Klavyeyle kontrol (wasd) gibi programlar tuslari ancak bir terminalden okuyabilir.
"""
import codecs
import fcntl
import os
import re
import select
import signal
import struct
import subprocess
import termios
import threading
import time
from collections import deque
from itertools import groupby
from typing import NamedTuple, Optional

from .launcher import Session

# Siyah, kirmizi, yesil, sari, mavi, mor, camgobegi, beyaz; sonra parlak olanlari
PALETTE = ('#2c3641', '#ec6a5e', '#61c37b', '#e3b341', '#5b9fef', '#c586e0', '#4fc1c9', '#d7dee6',
           '#66727d', '#ff8f85', '#86e09c', '#f6d58a', '#8bbdf7', '#dba9f0', '#82dde3', '#ffffff')


def indexed(n):
    """256 renklik tablonun n'incisi"""
    if n < 16:
        return PALETTE[n]
    if n >= 232:
        return '#' + f'{8 + 10 * (n - 232):02x}' * 3
    n -= 16
    return '#' + ''.join(f'{55 + 40 * v if v else 0:02x}' for v in (n // 36, n // 6 % 6, n % 6))


class Style(NamedTuple):
    color: Optional[str] = None               # None: varsayilan
    background: Optional[str] = None
    bold: bool = False
    faint: bool = False
    italic: bool = False
    underline: bool = False
    inverse: bool = False


PLAIN = Style()


class Line:
    __slots__ = ('text', 'styles')

    def __init__(self):
        self.text, self.styles = '', []

    def put(self, x, text, style):
        self.pad(x)
        end = x + len(text)
        self.text = self.text[:x] + text + self.text[end:]
        self.styles[x:end] = [style] * len(text)

    def pad(self, x):
        missing = x - len(self.text)
        if missing > 0:
            self.text += ' ' * missing
            self.styles += [PLAIN] * missing

    def cut(self, x):
        self.text = self.text[:x]
        del self.styles[x:]

    def delete(self, x, count):
        self.text = self.text[:x] + self.text[x + count:]
        del self.styles[x:x + count]

    def insert(self, x, count):
        self.pad(x)
        self.text = self.text[:x] + ' ' * count + self.text[x:]
        self.styles[x:x] = [PLAIN] * count

    def runs(self):
        """[(metin, Style)]: ayni bicimdeki parcalar"""
        out, x = [], 0
        for style, same in groupby(self.styles):
            count = sum(1 for _ in same)
            out.append((self.text[x:x + count], style))
            x += count
        return out


class Screen:
    """Terminal ekrani ve gecmisi. Renkleri, yerinde yenilenen satirlari ve imlec hareketlerini uygular"""
    HISTORY = 5000                            # satir
    TOKEN = re.compile(r'\x1b\[(?P<args>[0-?]*)[ -/]*(?P<kind>[@-~])'          # imlec, silme, renk
                       r'|\x1b[\]PX^_][^\x07\x1b]*(?:\x07|\x1b\\)'             # pencere basligi vb.
                       r'|\x1b[ -/]+[0-~]'                                     # karakter kumesi secimi
                       r'|\x1b(?P<single>[0-9=>@-OQ-WYZ\\a-z{|}~])'
                       r'|(?P<control>[\x00-\x1a\x1c-\x1f\x7f])'
                       r'|(?P<text>[^\x00-\x1f\x7f]+)')

    def __init__(self, rows=24, columns=80):
        self.rows, self.columns = rows, columns
        self.reply = b''                      # programa gonderilecek yanit (imlec yerini soranlara)
        self.dropped, self.changed, self.redraw = 0, set(), False
        self._pending, self._main, self._mark = '', None, (0, 0, PLAIN)
        self.cursor_shown = True
        self._clear()

    def _clear(self):
        self.lines, self.top, self.y, self.x, self.style = [Line()], 0, 0, 0, PLAIN
        self.region = (0, self.rows - 1)      # kayan satirlar, ekrana gore

    @property
    def cursor(self):
        """(lines icindeki satir, sutun)"""
        return self.top + self.y, self.x

    def take(self):
        """Son cagridan beri degisenler: (hepsi mi, degisen satirlar)"""
        changed, everything = sorted(self.changed), self.redraw
        self.changed, self.redraw = set(), False
        return everything, [i - self.dropped for i in changed if self.dropped <= i < self.dropped + len(self.lines)]

    def resize(self, rows, columns):
        if (rows, columns) == (self.rows, self.columns):
            return
        line = self.top + self.y
        self.rows, self.columns, self.region = rows, columns, (0, rows - 1)
        self.top = max(0, min(self.top, len(self.lines) - 1), line - rows + 1)
        if len(self.lines) - self.top < rows and self._main is None:           # ekran buyudu: gecmis geri iner
            self.top = max(0, len(self.lines) - rows)
        self.y, self.x = line - self.top, min(self.x, columns)

    def feed(self, text):
        text, position = self._pending + text, 0
        while position < len(text):
            token = self.TOKEN.match(text, position)
            if token is None:                 # kodun devami sonraki parcada; cok uzadiysa kod degildir
                if len(text) - position < 4096:
                    break
                position += 1
                continue
            position = token.end()
            if token['text']:
                self._write(token['text'])
            elif token['control']:
                self._control(token['control'])
            elif token['kind']:
                self._sequence(token['args'], token['kind'])
            elif token['single']:
                self._single(token['single'])
        self._pending = text[position:]

    # ------------------------------------------------------------ yazma
    def _line(self):
        while len(self.lines) <= self.top + self.y:
            self.lines.append(Line())
        self.changed.add(self.dropped + self.top + self.y)
        return self.lines[self.top + self.y]

    def _write(self, text):
        while text:
            if self.x >= self.columns:        # satir dolmustu: tasma, ancak yeni harf gelince olur
                self.x = 0
                self._down()
            part, text = text[:self.columns - self.x], text[self.columns - self.x:]
            self._line().put(self.x, part, self.style)
            self.x += len(part)

    def _down(self):
        if self.y != self.region[1]:
            self.y = min(self.rows - 1, self.y + 1)
        else:
            self._roll()
        self._line()

    def _roll(self):
        """Ekrani bir satir yukari kaydirir. Butun ekran kayiyorsa ust satir gecmise gecer"""
        if self.region != (0, self.rows - 1) or self._main is not None:
            self._shift(self.region[0], 1)
            return
        while len(self.lines) < self.top + self.rows + 1 and self.y < self.rows - 1:
            self.lines.append(Line())
        self.top += 1
        self._line()
        extra = len(self.lines) - self.HISTORY - 200
        if extra > 0:
            del self.lines[:extra + 200]
            self.dropped += extra + 200
            self.top -= extra + 200

    def _shift(self, start, count):
        """start'tan bolgenin sonuna kadar olan satirlari count kadar yukari (eksiyse asagi) kaydirir"""
        first, last = self.top + start, self.top + self.region[1]
        while len(self.lines) <= last:
            self.lines.append(Line())
        for _ in range(min(abs(count), last - first + 1)):
            del self.lines[first if count > 0 else last]
            self.lines.insert(last if count > 0 else first, Line())
        self.changed.update(range(self.dropped + first, self.dropped + last + 1))

    # ------------------------------------------------------------ kodlar
    def _control(self, code):
        if code == '\r':
            self.x = 0
        elif code in '\n\x0b\x0c':
            self._down()
        elif code == '\b':
            self.x = max(0, min(self.x, self.columns - 1) - 1)
        elif code == '\t':
            self.x = min(self.columns - 1, (self.x // 8 + 1) * 8)

    def _single(self, kind):
        if kind == '7':
            self._mark = self.y, self.x, self.style
        elif kind == '8':
            self.y, self.x, self.style = min(self.rows - 1, self._mark[0]), self._mark[1], self._mark[2]
        elif kind in 'DE':
            self.x = self.x if kind == 'D' else 0
            self._down()
        elif kind == 'M':
            if self.y == self.region[0]:
                self._shift(self.region[0], -1)
            else:
                self.y = max(0, self.y - 1)
        elif kind == 'c':
            self._main, self.redraw = None, True
            self._clear()

    def _sequence(self, text, kind):
        if text[:1] in ('?', '>', '<', '='):
            if text[:1] == '?' and kind in 'hl':
                self._mode(text[1:].split(';'), kind == 'h')
            return
        args = [int(a) if a.isdigit() else 0 for a in re.split('[;:]', text)]
        n, x = max(1, min(args[0], 9999)), min(self.x, self.columns - 1)
        if kind == 'm':
            self._color(args)
        elif kind in 'ABEF':                  # kayan bolgenin sinirinda durur
            low = self.region[0] if self.y >= self.region[0] else 0
            high = self.region[1] if self.y <= self.region[1] else self.rows - 1
            self.y = max(low, min(high, self.y + (n if kind in 'BE' else -n)))
            self.x = 0 if kind in 'EF' else x
        elif kind in 'CDG`dHf':
            row, column = {'C': (None, x + n), 'D': (None, x - n), 'd': (n, x), 'G': (None, n - 1), '`': (None, n - 1)}.get(
                kind, (n, max(1, args[1]) - 1 if len(args) > 1 else 0))
            self.y = self.y if row is None else min(self.rows, row) - 1
            self.x = max(0, min(self.columns - 1, column))
        elif kind == 'K':
            self._erase(self._line(), x, args[0])
        elif kind == 'J':
            self._erase_screen(x, args[0])
        elif kind in 'P@X':
            line, self.x = self._line(), x
            if kind == 'P':
                line.delete(x, n)
            elif kind == '@':
                line.insert(x, min(n, self.columns))
                line.cut(self.columns)
            else:
                line.put(x, ' ' * min(n, self.columns - x), PLAIN)
        elif kind in 'LM' and self.region[0] <= self.y <= self.region[1]:
            self._shift(self.y, n if kind == 'M' else -n)
            self.x = 0
        elif kind == 'S':
            for _ in range(min(n, self.rows)):
                self._roll()
        elif kind == 'T':
            self._shift(self.region[0], -n)
        elif kind == 'r':
            low, high = n - 1, min(self.rows, args[1] if len(args) > 1 and args[1] else self.rows) - 1
            if low < high:
                self.region, self.y, self.x = (low, high), 0, 0
        elif kind == 's':
            self._single('7')
        elif kind == 'u':
            self._single('8')
        elif kind == 'n' and args[0] == 6:
            self.reply += f'\x1b[{self.y + 1};{x + 1}R'.encode()
        elif kind == 'c':
            self.reply += b'\x1b[?1;2c'

    @staticmethod
    def _erase(line, x, part):
        if part == 0:
            line.cut(x)
        elif part == 1:
            line.put(0, ' ' * (x + 1), PLAIN)
        elif part == 2:
            line.cut(0)

    def _erase_screen(self, x, part):
        if part == 3:                         # gecmisi siler, ekran kalir
            del self.lines[:self.top]
            self.dropped, self.top = self.dropped + self.top, 0
        if part > 2:
            return
        while len(self.lines) < self.top + self.rows:
            self.lines.append(Line())
        self._erase(self._line(), x, part)
        rows = {0: range(self.y + 1, self.rows), 1: range(self.y)}.get(part, range(self.rows))
        for row in rows:
            self.lines[self.top + row].cut(0)
            self.changed.add(self.dropped + self.top + row)

    def _mode(self, modes, on):
        if '25' in modes:
            self.cursor_shown = on
        if {'1049', '1047', '47'} & set(modes) and on != (self._main is not None):
            self.redraw = True                # tam ekran programlar (less, nano) kendi bos ekraninda calisir
            if on:
                self._main = self.lines, self.top, self.y, self.x, self.style
                self._clear()
            else:
                (self.lines, self.top, self.y, self.x, self.style), self._main = self._main, None
                self.region = (0, self.rows - 1)
                line = self.top + self.y      # bu arada pencere kuculmus olabilir
                self.top = max(self.top, line - self.rows + 1)
                self.y = line - self.top

    def _color(self, args):
        style, i = self.style, 0
        while i < len(args):
            a = args[i]
            if a == 0:
                style = PLAIN
            elif a in (1, 2, 3, 4, 7):
                style = style._replace(**{{1: 'bold', 2: 'faint', 3: 'italic', 4: 'underline', 7: 'inverse'}[a]: True})
            elif a == 22:
                style = style._replace(bold=False, faint=False)
            elif a in (23, 24, 27):
                style = style._replace(**{{23: 'italic', 24: 'underline', 27: 'inverse'}[a]: False})
            elif a in (38, 48):
                color, used = self._extended(args[i + 1:])
                style = style._replace(**{'color' if a == 38 else 'background': color})
                i += used
            elif 30 <= a <= 37 or 90 <= a <= 97:
                style = style._replace(color=PALETTE[a - 30 if a < 40 else a - 82])
            elif 40 <= a <= 47 or 100 <= a <= 107:
                style = style._replace(background=PALETTE[a - 40 if a < 50 else a - 92])
            elif a in (39, 49):
                style = style._replace(**{'color' if a == 39 else 'background': None})
            i += 1
        self.style = style

    @staticmethod
    def _extended(args):
        """38;5;n ve 38;2;r;g;b. (renk, kullanilan sayi)"""
        if args[:1] == [5] and len(args) > 1:
            return indexed(min(255, args[1])), 2
        if args[:1] == [2] and len(args) > 3:
            return '#' + ''.join(f'{min(255, v):02x}' for v in args[1:4]), 4
        return None, len(args)


class TerminalProcess(Session):
    """Sozde terminalde calisan program. Ciktisi ayri is parcaciginda okunur, boylece panel mesgulken program beklemez"""
    PATIENCE = 5.0
    GRACE = 1.0                               # s, program kapandiktan sonra ciktisinin sonu bu kadar beklenir
    BACKLOG = 2_000_000                       # bayt; islenemeyen cikti bunu asarsa eskisi atilir

    def __init__(self, command, folder=None, rows=24, columns=80):
        super().__init__()
        self._lock, self._output, self._size = threading.Lock(), deque(), 0
        self._decoder = codecs.getincrementaldecoder('utf-8')('replace')
        self._master, slave = os.openpty()
        self.resize(rows, columns)
        try:
            # setsid --ctty: oturum acar ve terminali ona baglar; Ctrl+C boyle calisir
            process = subprocess.Popen(['setsid', '--ctty', *command], stdin=slave, stdout=slave, stderr=slave,
                                       cwd=folder, env={**os.environ, 'TERM': 'xterm-256color'})
        except OSError:
            os.close(self._master)
            raise
        finally:
            os.close(slave)
        self.started, self.ended = time.monotonic(), None
        self._begin(process)
        self._reader = threading.Thread(target=self._read, daemon=True)
        self._reader.start()

    def _read(self):
        while True:
            try:
                data = os.read(self._master, 65536)
            except OSError:                   # terminali kullanan kimse kalmadi
                data = b''
            with self._lock:
                if not data:
                    os.close(self._master)
                    self._master = None
                    return
                self._output.append(data)
                self._size += len(data)
                while self._size > self.BACKLOG:
                    self._size -= len(self._output.popleft())

    def read(self):
        """Son cagridan beri yazilanlar"""
        with self._lock:
            data, self._size = b''.join(self._output), 0
            self._output.clear()
        return self._decoder.decode(data)

    def write(self, data):
        """Programa tus gonderir. Program okumuyorsa ve tampon dolduysa beklemez, atar"""
        with self._lock:
            for i in range(0, len(data), 1024):
                if self._master is None or not select.select([], [self._master], [], 0)[1]:
                    return
                os.write(self._master, data[i:i + 1024])

    def resize(self, rows, columns):
        with self._lock:
            if self._master is not None:
                fcntl.ioctl(self._master, termios.TIOCSWINSZ, struct.pack('4H', rows, columns, 0, 0))

    def poll(self):
        super().poll()
        if self.ended is None and not self.running:
            self.ended = time.monotonic()

    @property
    def finished(self):
        """Program kapandi ve ciktisinin tamami okundu.

        Kendi oturumuna gecmis bir cocuk (setsid, start_new_session) terminali acik tutabilir. O beklenmez ama
        yazarken hata almasin diye terminali de kapatilmaz.
        """
        if self.running:
            return False
        if not self._reader.is_alive():
            return not self._output
        return self.ended is not None and time.monotonic() - self.ended > self.GRACE

    @property
    def seconds(self):
        return (self.ended or time.monotonic()) - self.started

    def outcome(self):
        """(tamam mi, aciklama)"""
        code = self.process.poll()
        if code is None:
            return True, 'durduruluyor' if self.stopping else 'çalışıyor'
        if self.asked:
            return True, 'durduruldu'
        if code < 0:
            return False, f'çöktü ({signal.Signals(-code).name})'
        return code == 0, 'bitti' if code == 0 else f'hata ile bitti (kod {code})'
