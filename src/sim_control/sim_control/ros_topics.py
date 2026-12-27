"""ROS 2 topiclerini dinler: hangi topicler var, ne siklikta geliyor, istenenlerin mesajlari (Qt gerekmez)

Topicler ve 3B gorunum sayfalari TopicMonitor yerine recording.Player ile de calisir; ikisinin ortak yani:
topics(), reader(), now(), since(), live, flowing, epoch.
"""
import functools
import threading
import time
from collections import deque
from typing import NamedTuple, Optional

import rclpy
from rclpy.context import Context
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

try:
    from rclpy.experimental import EventsExecutor as Executor       # ayni isi dortte bir islemciyle yapar
except ImportError:                                                 # eski Jazzy surumleri
    from rclpy.executors import SingleThreadedExecutor as Executor

LARGE = 100_000                               # bayt; bundan buyuk mesajlarin yalnizca sonuncusu bekletilir
FRAMES = 'tf2_msgs/msg/TFMessage'
LISTENERS = ('sim_panel', 'sim_recorder')     # her seyi dinleyen kendi node'larimiz; listelerde gorunmezler


class TopicStatus(NamedTuple):
    name: str
    type: str
    readable: bool                            # mesaj tipi bu terminalde kurulu mu
    publishers: tuple                         # node adlari
    subscribers: tuple
    rate: float                               # Hz; akmiyorsa 0
    bandwidth: float                          # bayt/s
    age: Optional[float]                      # s, son mesajdan beri; hic gelmediyse None


class Topic:
    WINDOW = 3.0                              # s, yayin hizinin olculdugu sure
    LATCHED = 10                              # mandalli (transient local) topicte saklanan mesaj sayisi

    def __init__(self, name, type_name):
        self.name, self.type = name, type_name
        self.publishers = self.subscribers = ()
        self.arrivals = deque()               # (an, bayt)
        self.kept, self.latched = {}, False   # anahtar -> (an, mesaj): sonradan gelen okuyucuya verilir
        try:
            self.message = get_message(type_name)
        except (ImportError, AttributeError, ValueError):
            self.message = None

    def _keep(self, raw, now):
        """Son mesaji, mandalli topicte son birkacini saklar. /tf_static'te her node kendi cercevelerini bir kez
        bildirir ve hepsi gerekir; ayni cerceveler yeniden gelince yalnizca eskisinin yerine gecer"""
        frames = self.latched and self.type == FRAMES
        if frames:
            key = tuple(t.child_frame_id for t in deserialize_message(raw, self.message).transforms)
        else:
            key = object() if self.latched else None
        self.kept.pop(key, None)
        self.kept[key] = now, raw
        while not frames and len(self.kept) > (self.LATCHED if self.latched else 1):
            del self.kept[next(iter(self.kept))]

    def receive(self, raw, now):
        self._keep(raw, now)
        self.arrivals.append((now, len(raw)))
        while now - self.arrivals[0][0] > self.WINDOW:
            self.arrivals.popleft()

    def status(self, now):
        rate = bandwidth = 0.0
        age = now - self.arrivals[-1][0] if self.arrivals else None
        count = len(self.arrivals) - 1
        span = self.arrivals[-1][0] - self.arrivals[0][0] if count > 0 else 0.0
        if span > 0.0 and age < max(0.5, 3 * span / count):    # uc mesaj boyu sustuysa akmiyordur
            rate = count / span
            bandwidth = sum(size for _, size in self.arrivals) / (count + 1) * rate
        return TopicStatus(self.name, self.type, self.message is not None, self.publishers, self.subscribers,
                           rate, bandwidth, age)


class Reader:
    """Bir topicin mesajlarini biriktirir. Ayni topicin birden cok okuyucusu olabilir.

    whole: buyuk mesajlar da birikir; her mesaji oncekinin ustune eklenen topicler (isaretler) icin.
    """

    def __init__(self, monitor, name, whole=False):
        self.name, self.whole, self._monitor, self._waiting = name, whole, monitor, deque(maxlen=2000)

    def put(self, stamp, raw, message):
        if len(raw) > LARGE and not self.whole:
            self._waiting.clear()
        self._waiting.append((stamp, raw, message))

    def take(self):
        """Son cagridan beri gelenler: [(an, mesaj)]"""
        with self._monitor.lock:
            waiting = list(self._waiting)
            self._waiting.clear()
        return [(stamp, deserialize_message(raw, message)) for stamp, raw, message in waiting]

    def close(self):
        with self._monitor.lock:
            self._monitor.readers.discard(self)


class TopicMonitor:
    """Kendi is parcaciginda bir ROS node'u calistirir.

    listening acikken hizlarini olcmek icin butun topicleri, kapaliyken yalnizca okuyucusu olanlari dinler.
    """
    NODE = LISTENERS[0]
    SCAN = 0.5                                # s, topic listesinin yenilenme araligi
    DEPTH = 10                                # islenmeyi bekleyebilen mesaj sayisi
    live, flowing, epoch = True, True, 0      # canli veri; zaman akiyor; zaman kac kez geri sarildi

    def __init__(self):
        self.listening, self.error = False, ''                 # error: su an neden dinlenemiyor
        self.lock, self.readers = threading.Lock(), set()
        self._stop, self._thread = threading.Event(), None
        self._topics, self._subscriptions = {}, {}             # ad -> Topic; ad -> (abonelik, Topic, qos)
        self._publishers, self._outgoing = {}, deque()         # ad -> yayinci; (ad, tur, mesaj ya da None)

    def open(self):
        if self._thread is None or not self._thread.is_alive():                # acilamadiysa yeniden dener
            self._stop.clear()
            self._thread = threading.Thread(target=self._run, daemon=True)
            self._thread.start()

    def close(self):
        """Surec bitmeden cagrilmali: DDS, is parcacigi calisirken kapatilamaz"""
        if self._thread is not None:
            self._stop.set()
            self._thread.join()
            self._thread = None

    @staticmethod
    def now():
        """Mesajlarin anlariyla ayni saat, s"""
        return time.monotonic()

    def since(self):
        """Simdi temizlenen bir cizimde gecerli olacak ilk mesajin ani: daha eskisi onceki calismadan kalmadir"""
        return self.now()

    def topics(self):
        """Gorunen butun topicler, ada gore sirali"""
        now = time.monotonic()
        with self.lock:
            return [self._topics[name].status(now) for name in sorted(self._topics)]

    def reader(self, name, whole=False):
        """name icin yeni bir okuyucu. Topic henuz yoksa gorununce baslar; eldeki son mesaj hemen verilir"""
        reader = Reader(self, name, whole)
        with self.lock:
            self.readers.add(reader)
            topic = self._topics.get(name)
            for stamp, raw in topic.kept.values() if topic else ():
                reader.put(stamp, raw, topic.message)
        self.open()
        return reader

    def advertise(self, name, message_type):
        """Yayina hazirlanir. Dinleyenler baglanana kadar gonderilen mesaj kaybolur, bu yuzden once cagrilir"""
        self._outgoing.append((name, message_type, None))
        self.open()

    def publish(self, name, message):
        self._outgoing.append((name, type(message), message))

    # ------------------------------------------------------------ is parcacigi
    def _run(self):
        context = Context()
        try:
            rclpy.init(context=context)
            node = Node(self.NODE, context=context, enable_rosout=False, start_parameter_services=False)
            executor = Executor(context=context)
            executor.add_node(node)
        except Exception as e:                # ROS hic acilamiyor (ornegin secili DDS kurulu degil)
            self.error = str(e)
            context.try_shutdown()
            return
        due = 0.0
        while not self._stop.is_set():
            try:
                self._send(node)
                if time.monotonic() >= due:
                    due = time.monotonic() + self.SCAN
                    self._scan(node)
                    self.error = ''
                executor.spin_once(timeout_sec=0.05)
            except Exception as e:            # tek bir topicteki hata digerlerini susturmasin
                self.error = str(e)
                self._stop.wait(0.05)
        self._subscriptions.clear()
        self._publishers.clear()
        node.destroy_node()
        executor.shutdown()
        rclpy.shutdown(context=context)

    def _send(self, node):
        while self._outgoing:
            name, message_type, message = self._outgoing.popleft()
            if name not in self._publishers:
                self._publishers[name] = node.create_publisher(message_type, name, 10)
            if message is not None:
                self._publishers[name].publish(message)

    def _scan(self, node):
        """Listeyi yeniler, abonelikleri ona uydurur"""
        found = {}
        for name, types in node.get_topic_names_and_types():
            if '/_' in name:                  # ic isleyis topicleri; ros2 topic list de gostermez
                continue
            publishers = [e for e in node.get_publishers_info_by_topic(name) if self._counts(e, name in self._publishers)]
            subscribers = [e for e in node.get_subscriptions_info_by_topic(name) if self._counts(e, False)]
            if publishers or subscribers:     # yalnizca bizim dinledigimiz topic artik yoktur
                found[name] = (types[0], publishers, subscribers)
        with self.lock:
            kept = {n: t for n, t in self._topics.items() if n in found and t.type == found[n][0]}
            self._topics = {n: kept.get(n) or Topic(n, found[n][0]) for n in found}
            for name, (_, publishers, subscribers) in found.items():
                topic = self._topics[name]
                topic.publishers, topic.subscribers = (
                    tuple(sorted({e.node_name for e in ends})) for ends in (publishers, subscribers))
            wanted = self._wanted(found)
        for name in list(self._subscriptions):
            if name not in wanted:
                node.destroy_subscription(self._subscriptions.pop(name)[0])
        for name in wanted:
            self._subscribe(node, self._topics[name], [e.qos_profile for e in found[name][1]])

    def _wanted(self, found):
        """found: {ad: (tur, yayincilar, dinleyenler)}. Dinlenecek topicler"""
        return set(found) if self.listening else {r.name for r in self.readers} & set(found)

    def _counts(self, endpoint, own):
        """Kendi aboneliklerimiz ve ros2 komutunun arka plan sureci topic listesine karismaz"""
        return (own or endpoint.node_name not in LISTENERS) and not endpoint.node_name.startswith('_ros2cli_daemon')

    def _subscribe(self, node, topic, offered):
        """Yayincilarin hepsiyle anlasan en guvenilir abonelik. Kayipli abonelikte kamera karesi duser, hiz yanlis cikar"""
        reliable = bool(offered) and all(q.reliability == ReliabilityPolicy.RELIABLE for q in offered)
        latched = bool(offered) and all(q.durability == DurabilityPolicy.TRANSIENT_LOCAL for q in offered)
        old, owner, qos = self._subscriptions.get(topic.name, (None, None, None))
        if topic.message is None or owner is topic and (qos == (reliable, latched) or not offered):
            return
        if old is not None:
            node.destroy_subscription(old)
        profile = QoSProfile(                 # mandalli topicte butun yayincilarin mesajlari bir anda gelir
            depth=100 if latched else self.DEPTH,
            reliability=ReliabilityPolicy.RELIABLE if reliable else ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.TRANSIENT_LOCAL if latched else DurabilityPolicy.VOLATILE)
        topic.latched = topic.latched or latched
        try:
            new = node.create_subscription(topic.message, topic.name, functools.partial(self._receive, topic),
                                           profile, raw=True)
        except Exception:                     # yarim derlenmis bir mesaj paketi digerlerini durdurmasin
            topic.message = None
            self._subscriptions.pop(topic.name, None)
            return
        self._subscriptions[topic.name] = (new, topic, (reliable, latched))

    def _receive(self, topic, raw):
        now = time.monotonic()
        with self.lock:
            topic.receive(raw, now)
            for reader in self.readers:
                if reader.name == topic.name:
                    reader.put(now, raw, topic.message)
