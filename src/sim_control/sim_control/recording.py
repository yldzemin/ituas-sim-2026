"""Diskteki kayitlar (rosbag2): listeleme, okuma ve oynatma. Qt gerekmez

Kendi kaydettiklerimizden baska, ros2 bag record ile alinmis kayitlar da (gercek teknenin kayitlari gibi) acilir.
Uzun suren isler uretectir: arada bir ne kadarinin bittigini (0-1) verir, panel de o arada donmaz.
"""
import fcntl
import glob
import os
import time
from array import array

import numpy as np
from rclpy.serialization import deserialize_message
from rosbag2_py import ConverterOptions, Reindexer, SequentialReader, StorageFilter, StorageOptions
from rosidl_runtime_py.utilities import get_message

from .config import SimulationConfig
from .fields import read
from .launcher import SETTINGS
from .ros_topics import TopicStatus

INFO = 'metadata.yaml'
FILES = {'.mcap': 'mcap', '.db3': 'sqlite3'}
# Gidilen yolu cizilen turler: baska bir ana atlaninca yol bastan verilir, digerlerinde son saniyeler yeter
PATHS = {'nav_msgs/msg/Odometry', 'sensor_msgs/msg/NavSatFix', 'geometry_msgs/msg/PoseStamped'}
INTERNAL = {'/clock', '/rosout', '/parameter_events'}          # ROS'un kendi isleyisi; olcum degil


def recordings(folder, known=()):
    """Klasordeki kayitlar, en yenisi basta. known: onceden okunmuslar, yeniden okunmaz"""
    known, found = {r.path: r for r in known if not r.damaged}, []
    for path in glob.glob(os.path.join(glob.escape(folder), '*', '')):
        path = os.path.abspath(path)
        try:
            found.append(known.get(path) or Recording(path))
        except ValueError:                    # baska bir klasor
            pass
    return sorted(found, key=lambda r: r.began, reverse=True)


class Channel:
    """Kayittaki bir topic"""
    LARGE = 16_000                            # bayt; bundan buyuk mesajlar bellekte tutulmaz, gosterilirken okunur

    def __init__(self, name, kind):
        self.name, self.type = name, kind
        self.moments, self.sizes, self.raws = array('q'), array('l'), []       # ns; bayt; mesaj ya da buyukse None
        self.reader, self.next = None, None   # buyuk mesajlarin okuyucusu ve onun siradaki mesaji
        self.series = None                    # read_series sonrasi {yol: (birim, degerler)}
        try:
            self.message = get_message(kind)
        except (ImportError, AttributeError, ValueError):
            self.message = None               # mesaj paketi bu terminalde kurulu degil

    def add(self, raw, moment):
        self.moments.append(moment)
        self.sizes.append(len(raw))
        self.raws.append(raw if len(raw) <= self.LARGE else None)

    def finish(self, start):
        self.moments, self.sizes = np.array(self.moments, np.int64), np.array(self.sizes, np.int64)
        self.stamps = (self.moments - start) * 1e-9
        self.large = None in self.raws

    @property
    def measured(self):
        """Alanlarinin grafigi cizilebilir mi. Goruntu ve nokta bulutu gibi buyuk mesajlarinki cizilmez"""
        return self.message is not None and not self.large and self.name not in INTERNAL

    def upto(self, position):
        """position anina kadar gelmis mesajlarin sayisi"""
        return int(np.searchsorted(self.stamps, position, side='right'))


class Recording:
    """Bir kayit. Acmak ucuzdur, yalnizca ozet okunur; mesajlar load() ile gelir"""

    def __init__(self, path):
        path = os.path.abspath(path)
        folder = path if os.path.isdir(path) else os.path.dirname(path)
        alone = path != folder and not os.path.exists(os.path.join(folder, INFO))              # klasorsuz tek dosya
        self.path, self.name = path if alone else folder, os.path.basename(path if alone else folder)
        self.files = [path] if alone else sorted(glob.glob(os.path.join(glob.escape(folder), '*')))
        self.files = [f for f in self.files if f.endswith(tuple(FILES))]
        if not self.files:
            raise ValueError(f'{path} bir ROS 2 kaydı değil: .mcap ya da .db3 dosyası yok')
        self.damaged = not alone and not os.path.exists(os.path.join(folder, INFO))            # kapatilmamis ya da suruyor
        self.began, self.duration, self.count = os.path.getmtime(self.files[0]), 0.0, 0        # sistem saati, s; s; mesaj
        self.start, self.topics, self.channels = 0, {}, {}     # start: ns; topics: ad -> (tur, mesaj sayisi)
        if not self.damaged:
            self._read_info()

    def _read_info(self):
        info = self._open().get_metadata()
        self.start, self.duration = info.starting_time.nanoseconds, info.duration.nanoseconds * 1e-9
        self.began, self.count = self.start * 1e-9, info.message_count
        self.topics = {t.topic_metadata.name: (t.topic_metadata.type, t.message_count)
                       for t in sorted(info.topics_with_message_count, key=lambda t: t.topic_metadata.name)
                       if t.message_count}

    @property
    def size(self):
        """Bayt"""
        return sum(os.path.getsize(f) for f in self.files if os.path.exists(f))

    @property
    def active(self):
        """Kayit hala suruyor mu: kaydedici, yazdigi dosyayi kilitli tutar"""
        try:
            with open(self.files[-1], 'rb') as f:
                fcntl.flock(f, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            return True
        except OSError:                       # bu arada silinmis ya da dosya sistemi kilit bilmiyor
            pass
        return False

    def settings(self):
        """Kayit alinirken calisan simulasyonun ayarlari; simulasyon degilse None"""
        try:
            return SimulationConfig.load(os.path.join(self.path, SETTINGS))
        except ValueError:
            return None

    def clock(self, position, form='%H:%M:%S'):
        """Kaydin o anindaki sistem saati"""
        return time.strftime(form, time.localtime(self.start * 1e-9 + position))

    # ------------------------------------------------------------ okuma
    def _options(self):
        return StorageOptions(uri=self.path, storage_id=FILES[os.path.splitext(self.files[0])[1]])

    def _open(self):
        reader = SequentialReader()
        try:
            reader.open(self._options(), ConverterOptions('', ''))
        except RuntimeError as e:
            raise ValueError(f'{self.name} açılamadı: {e}') from None
        return reader

    def repair(self):
        """Elektrik kesintisi gibi bir nedenle kapanmamis kaydin ozetini, yazilabilmis mesajlardan yeniden cikarir"""
        try:
            Reindexer().reindex(self._options())
            self._read_info()
        except (RuntimeError, ValueError) as e:
            raise ValueError(f'{self.name} onarılamadı, hiç mesaj yazılamamış olabilir: {e}') from None
        self.damaged = False

    def load(self):
        """Butun mesajlari dolasir (uretec)"""
        if self.damaged:
            self.repair()
        reader, channels, done = self._open(), {}, 0
        for topic in reader.get_all_topics_and_types():
            channels[topic.name] = Channel(topic.name, topic.type)
        while reader.has_next():
            name, raw, moment = reader.read_next()
            channels[name].add(raw, moment)
            done += 1
            if done % 500 == 0:
                yield done / max(done, self.count)
        self.start = min((c.moments[0] for c in channels.values() if c.moments), default=self.start)
        for channel in channels.values():
            channel.finish(self.start)
        self.channels = {name: c for name, c in sorted(channels.items()) if len(c.moments)}
        self.duration = max((float(c.stamps[-1]) for c in self.channels.values()), default=0.0)

    def message(self, channel, index):
        raw = channel.raws[index]
        return deserialize_message(self._fetch(channel, index) if raw is None else raw, channel.message)

    def _fetch(self, channel, index):
        """Buyuk mesaji diskten okur; sirayla istendiginde atlamadan devam eder"""
        if channel.reader is None:
            channel.reader = self._open()
            channel.reader.set_filter(StorageFilter(topics=[channel.name]))
        if channel.next is None or not channel.next <= index <= channel.next + 5:
            channel.next = int(np.searchsorted(channel.moments, channel.moments[index]))      # ayni anda gelen olabilir
            channel.reader.seek(int(channel.moments[index]))
        while channel.next <= index:
            raw = channel.reader.read_next()[1]
            channel.next += 1
        return raw

    def read_series(self, name):
        """Topicin sayisal alanlarini bastan sona okur, sonucu channel.series'e koyar (uretec).
        Alanin gelmedigi mesajlarda deger nan'dir"""
        channel = self.channels[name]
        columns, units, count = {}, {}, len(channel.moments)
        for i in range(count):
            for path, field in read(self.message(channel, i)).items():
                if field.number is not None:
                    if path not in columns:
                        columns[path], units[path] = np.full(count, np.nan), field.unit
                    columns[path][i] = field.number
            if i % 100 == 99:
                yield (i + 1) / count
        channel.series = {path: (units[path], values) for path, values in columns.items()}


class LogReader:
    """Kayittaki bir topicin okuyucusu; ros_topics.Reader gibi kullanilir"""
    MOST, DOTS = 5000, 3000                   # tek seferde verilen en cok mesaj; yolun seyreltildigi nokta sayisi

    def __init__(self, player, name, whole=False):
        self.player, self.name, self.whole = player, name, whole
        self.epoch, self.next = None, 0

    def take(self):
        """Son cagridan beri gecilen mesajlar; baska bir ana atlandiysa gorunumu yeniden kuracak kadari"""
        channel = self.player.recording.channels.get(self.name)
        if channel is None or channel.message is None:
            return []
        end = channel.upto(self.player.position)
        chosen = range(self.next, end) if self.epoch == self.player.epoch else self._story(channel, end)
        self.epoch, self.next = self.player.epoch, end
        chosen = chosen[-1:] if channel.large and not self.whole else chosen[-self.MOST:]
        return [(float(channel.stamps[i]), self.player.recording.message(channel, i)) for i in chosen]

    def _story(self, channel, end):
        """O ana gelene kadar bilinmesi gerekenler. En az son mesaj verilir: bir kez yayinlanan model kaybolmasin"""
        if self.whole or self.name.endswith('/tf_static'):     # her mesaj oncekilerin ustune eklenir
            return range(end)
        recent = min(channel.upto(self.player.position - Player.RECENT), max(0, end - 1))
        old = range(0, recent, 1 + recent // self.DOTS) if channel.type in PATHS else ()
        return [*old, *range(recent, end)]

    def close(self):
        pass


class Player:
    """Kaydi TopicMonitor gibi sunar: Topicler ve 3B gorunum sayfalari canli veriyle calistigi gibi calisir"""
    RECENT, WINDOW = 20.0, 3.0                # s: atlayinca geriye dogru verilen sure; yayin hizinin olculdugu sure
    live, error = False, ''

    def __init__(self, recording):
        self.recording, self.listening = recording, False
        self.position, self.speed, self.epoch = 0.0, 1.0, 0    # s, bastan beri; hiz carpani; kac kez atlandi
        self._ticked = None                   # oynatiliyorsa, en son ilerletildigi an

    @property
    def flowing(self):
        return self._ticked is not None

    def play(self, on):
        if on and self.position >= self.recording.duration:
            self.seek(0.0)
        self._ticked = time.monotonic() if on else None

    def advance(self):
        """Oynatilirken arada bir cagrilir"""
        if self._ticked is not None:
            now = time.monotonic()
            self.position += self.speed * (now - self._ticked)
            self._ticked = now
            if self.position >= self.recording.duration:
                self.position, self._ticked = self.recording.duration, None

    def seek(self, position):
        self.position = min(max(0.0, position), self.recording.duration)
        self.epoch += 1

    # ------------------------------------------------------------ TopicMonitor'un arayuzu
    def now(self):
        return self.position

    def since(self):
        return 0.0

    def topics(self):
        return [self._status(c) for c in self.recording.channels.values()]

    def _status(self, channel):
        first, end = channel.upto(self.position - self.WINDOW), channel.upto(self.position)
        rate = bandwidth = 0.0
        age = self.position - float(channel.stamps[end - 1]) if end else None
        span = float(channel.stamps[end - 1] - channel.stamps[first]) if end - first > 1 else 0.0
        if span > 0.0 and age < max(0.5, 3 * span / (end - first - 1)):
            rate = (end - first - 1) / span
            bandwidth = float(channel.sizes[first:end].mean()) * rate
        return TopicStatus(channel.name, channel.type, channel.message is not None, ('kayıt',), (), rate, bandwidth, age)

    def reader(self, name, whole=False):
        return LogReader(self, name, whole)

    def advertise(self, name, message_type):
        pass

    def publish(self, name, message):
        pass

    def open(self):
        pass

    def close(self):
        pass
