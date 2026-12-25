"""Calisan simulasyonla gz-transport uzerinden konusma (ROS gerekmez)"""
import math
import threading
import time

from gz.msgs10.odometry_pb2 import Odometry
from gz.msgs10.param_pb2 import Param
from gz.transport13 import Node

from .catalog import CATALOG

TOPICS = {'physics': '/ituas/physics', 'sensors': '/ituas/sensors'}
DOUBLE, INT32, STRING, BOOLEAN, VECTOR = 1, 2, 3, 4, 5        # gz.msgs.Any turleri


def pack(values):
    """{anahtar: bool | sayi | metin} -> gz.msgs.Param"""
    msg = Param()
    for key, value in values.items():
        any_ = msg.params[key]
        if isinstance(value, bool):
            any_.type, any_.bool_value = BOOLEAN, value
        elif isinstance(value, str):
            any_.type, any_.string_value = STRING, value
        else:
            any_.type, any_.double_value = DOUBLE, float(value)
    return msg


def unpack(msg):
    out = {}
    for key, v in msg.params.items():
        if v.type == VECTOR:
            out[key] = (v.vector3d_value.x, v.vector3d_value.y, v.vector3d_value.z)
        elif v.type == INT32:
            out[key] = v.int_value
        else:
            out[key] = {BOOLEAN: v.bool_value, STRING: v.string_value}.get(v.type, v.double_value)
    return out


class GazeboLink:
    """Ayar gonderir, gecerli ayarlari ve teknenin anlik kuvvetlerini okur"""

    def __init__(self):
        self.node = Node()
        self.lock = threading.Lock()
        self.publishers = {t: self.node.advertise(p + '/set', Param) for t, p in TOPICS.items()}
        self._settings = {t: ({}, 0.0) for t in TOPICS}
        self._hydro, self._pose = ({}, 0.0), ({}, 0.0)
        for target, topic in TOPICS.items():
            self.node.subscribe(Param, topic + '/settings', lambda msg, t=target: self._store(t, msg))
        self.node.subscribe(Param, '/model/boat/hydro', self._on_hydro)
        self.node.subscribe(Odometry, '/model/boat/odometry', self._on_odometry)

    def _store(self, target, msg):
        with self.lock:
            self._settings[target] = (unpack(msg), time.monotonic())

    def _on_hydro(self, msg):
        with self.lock:
            self._hydro = (unpack(msg), time.monotonic())

    def _on_odometry(self, msg):
        p, q, v = msg.pose.position, msg.pose.orientation, msg.twist.linear
        values = {'x': p.x, 'y': p.y, 'z': p.z, 'speed': v.x, 'side': v.y,
                  'roll': math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x ** 2 + q.y ** 2)),
                  'pitch': math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x)))),
                  'yaw': math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))}
        with self.lock:
            self._pose = (values, time.monotonic())

    def pose(self):
        """Konum, hiz ve acilar (rad); veri gelmiyorsa bos"""
        with self.lock:
            values, stamp = self._pose
        return dict(values) if time.monotonic() - stamp < 1.0 else {}

    def settings(self, target):
        """Simulasyonda gecerli ayarlar; baglanti yoksa bos"""
        with self.lock:
            values, stamp = self._settings[target]
        return dict(values) if time.monotonic() - stamp < 3.0 else {}

    def hydro(self):
        """Batma, hiz, ruzgar, akinti ve kuvvetler; veri gelmiyorsa bos"""
        with self.lock:
            values, stamp = self._hydro
        return dict(values) if time.monotonic() - stamp < 1.0 else {}

    def forget(self):
        """Kapanan simulasyondan kalan verileri siler"""
        with self.lock:
            self._settings = {t: ({}, 0.0) for t in TOPICS}
            self._hydro, self._pose = ({}, 0.0), ({}, 0.0)

    def send(self, values):
        """Yalnizca calisirken degisebilen ayarlar gonderilir"""
        for target, publisher in self.publishers.items():
            mine = {k: v for k, v in values.items() if CATALOG.target(k) == target}
            if mine:
                publisher.publish(pack(mine))
