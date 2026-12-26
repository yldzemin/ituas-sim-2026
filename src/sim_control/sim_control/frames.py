"""Cerceveler (TF): hangi parca nerede. tf2'nin uzerinde ince bir katman, Qt gerekmez"""
import numpy as np
import tf2_py
from rclpy.duration import Duration
from rclpy.time import Time

from .geometry import placed, rotation


def seconds(stamp):
    return stamp.sec + 1e-9 * stamp.nanosec


class NoTransform(Exception):
    """Iki cerceve arasindaki donusum bilinmiyor"""


class NotYet(NoTransform):
    """Istenen anin donusumu gelmedi; biraz sonra gelebilir"""


class Frames:
    HISTORY = 10.0                            # s

    def __init__(self):
        self.core = tf2_py.BufferCore(Duration(seconds=self.HISTORY))
        self.parents, self.statics = {}, {}   # cocuk -> ebeveyn; cocuk -> TransformStamped
        self.seen = {}                        # mesajlarda adi gecen, TF'de olmayabilen cerceveler (sirasi korunur)
        self.times, self.restarts = {}, 0     # cocuk -> son donusumunun ani, s; saatin kac kez basa dondugu

    def feed(self, message, static=False):
        """tf2_msgs/TFMessage"""
        for t in message.transforms:
            t.header.frame_id, t.child_frame_id = t.header.frame_id.lstrip('/'), t.child_frame_id.lstrip('/')
            if not t.header.frame_id or not t.child_frame_id or t.header.frame_id == t.child_frame_id:
                continue
            if static:
                self.statics[t.child_frame_id] = t
                self.core.set_transform_static(t, 'panel')
            else:
                # Cerceve bazinda bakilir: baska saatle (use_sim_time'siz) yayin yapan bir node ortaligi karistirmasin
                now = seconds(t.header.stamp)
                if now < self.times.get(t.child_frame_id, now) - 1.0:
                    self._restart()
                self.times[t.child_frame_id] = now
                self.core.set_transform(t, 'panel')
            self.parents[t.child_frame_id] = t.header.frame_id

    def _restart(self):
        """Simulasyon yeniden baslamis: tf2 eski tarihli veriyi atacagi icin gecmis silinir"""
        self.restarts += 1
        self.core.clear()
        self.times.clear()
        self.seen.clear()
        self.parents = {c: t.header.frame_id for c, t in self.statics.items()}
        for t in self.statics.values():
            self.core.set_transform_static(t, 'panel')

    def linked(self):
        """TF'de gecen cerceveler"""
        return set(self.parents) | set(self.parents.values())

    def names(self):
        return sorted(self.linked() | set(self.seen))

    def root(self, name):
        """name'in bagli oldugu agacin en ustteki cercevesi"""
        for _ in self.parents:                # dongulu bir agacta sonsuza kadar donmesin
            name = self.parents.get(name, name)
        return name

    def latest(self, name):
        """name'in koke gore yerinin bilindigi son an, s; hic hareketli donusum yoksa None"""
        times = []
        for _ in range(len(self.parents) + 1):
            if name in self.times:
                times.append(self.times[name])
            name = self.parents.get(name, name)
        return min(times) if times else None

    def main(self):
        """En cok cerceveyi tasiyan agacin koku; TF yoksa mesajlarda gecen ilk cerceve, o da yoksa bos"""
        count = {}
        for name in self.parents:
            root = self.root(name)
            count[root] = count.get(root, 0) + 1
        return max(count, key=count.get) if count else next(iter(self.seen), '')

    def transform(self, target, source, stamp=None):
        """source'taki noktalari target'a tasiyan 4x4 matris. stamp verilmezse en yenisi"""
        source = source.lstrip('/')
        if not source:
            raise NoTransform('mesajda çerçeve adı (frame_id) boş')
        if target == source:
            return np.eye(4)
        time = Time() if stamp is None else Time(seconds=stamp.sec, nanoseconds=stamp.nanosec)
        try:
            t = self.core.lookup_transform_core(target, source, time).transform
        except tf2_py.ExtrapolationException:
            raise NotYet(f'{source} çerçevesinin bu ana ait konumu yok') from None
        except (tf2_py.LookupException, tf2_py.ConnectivityException, tf2_py.InvalidArgumentException):
            missing = [n for n in (source, target) if n not in self.linked()]
            raise NoTransform(f'{missing[0]} çerçevesi yok (TF yayınlanmıyor)' if missing
                              else f'{source} ile {target} çerçeveleri bağlı değil') from None
        return placed((t.translation.x, t.translation.y, t.translation.z), rotation(t.rotation))
