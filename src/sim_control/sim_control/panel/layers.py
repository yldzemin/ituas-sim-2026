"""3B gorunumun katmanlari (RViz'deki "display"lar)

Yeni bir mesaj turunu gostermek icin TopicLayer'dan bir sinif turetin, show() yazin ve en alttaki LAYERS'a ekleyin.
Katmanlar her seyi dunyaya (cerceve agacinin kokune) gore saklar; bakis hangi cerceveden olursa olsun kaymaz.
"""
import math
from collections import deque

import numpy as np
from PyQt5.QtGui import QColor, QImage

from .. import meshes
from ..frames import Frames, NotYet, NoTransform, seconds
from ..geometry import moved, placed, pose_matrix
from ..parameters import Parameter
from ..robot import read_robot
from .gl import LINES, PICTURE, POINTS, STRIP, TRIANGLES, Shape, mesh
from .views import RAMP, SERIES, Picture, nice

GENERAL, RANGING, CAMERA, MOTION, MARKS = GROUPS = (
    'Genel', 'Lidar ve nokta bulutu', 'Kamera', 'Yol ve konum', 'Harita ve işaretler')
COLORS = tuple(zip((c.name() for c in SERIES),
                   ('Mavi', 'Turuncu', 'Yeşil', 'Sarı', 'Pembe', 'Açık yeşil', 'Mor', 'Kırmızı')))
COLOR = Parameter('color', 'Renk', COLORS[0][0], choices=COLORS)
KEEP = Parameter('keep', 'Birikme', 0.0, 0.0, 600.0, 1.0, 's',
                 hint='Eski noktalar bu kadar süre ekranda kalır; 0: yalnızca son veri')
AXES = ((0, '#e5534b'), (1, '#46b35f'), (2, '#4a90e8'))         # x, y, z


def rgba(name, alpha=1.0):
    return (*QColor(name).getRgbF()[:3], alpha)


def rgb(name):
    return QColor(name).getRgb()[:3]


def ramp(values):
    """0-1 -> (n, 3) renk: yakin/az acik, uzak/cok koyu"""
    return RAMP[np.clip(255 * np.nan_to_num(np.asarray(values, float)), 0, 255).astype(np.uint8)]


def spread(values):
    """En kucugu 0, en buyugu 1 olacak sekilde olcekler"""
    low, high = (values.min(), values.max()) if len(values) else (0.0, 1.0)
    return (values - low) / max(high - low, 1e-9)


class World:
    """Katmanlarin paylastiklari: cerceveler, yayindaki topicler ve bakis"""

    def __init__(self, monitor, eye):
        self.monitor, self.eye, self.frames = monitor, eye, Frames()
        self.topics = {}                      # ad -> TopicStatus
        self.fixed = self.root = ''           # bakilan cerceve; onun agacinin koku (dunya)

    def place(self, frame, stamp=None):
        """frame'den dunyaya 4x4 matris"""
        return self.frames.transform(self.root, frame, stamp)

    def seen_from_fixed(self, point):
        """Dunyadaki noktanin bakilan cerceveye gore yeri"""
        try:
            return moved(np.linalg.inv(self.place(self.fixed)), np.asarray(point, float)[None])[0]
        except NoTransform:
            return point


class Layer:
    """Tiklenebilen bir katman. shapes ve labels dunyaya goredir; problem listede gorunur"""
    TITLE, GROUP, SETTINGS = '', GENERAL, ()

    def __init__(self, world, settings=None):
        self.world, self.shapes, self.labels, self.problem = world, [], [], ''     # labels: (nokta, yazi)
        self.settings = {p.key: p.default for p in self.SETTINGS}
        for p in self.SETTINGS:
            if settings and p.key in settings:
                self.settings[p.key] = p.parse(settings[p.key])

    def options(self):
        """Su an ise yarayan ayarlar"""
        return self.SETTINGS

    def settled(self):
        """Verisi bir kez gelir ve geldi: ne siklikta yayinlandigi onemsiz"""
        return False

    def change(self, key, value):
        self.settings[key] = next(p for p in self.SETTINGS if p.key == key).parse(value)       # kutu hep ondalikli verir
        self.restyle()

    def restyle(self):
        """Ayar degisince sekilleri yeniden kurar"""

    def update(self):
        """Her karede cagrilir"""

    def reset(self):
        """Dunya degisti ya da simulasyon yeniden basladi: birikenler gecersiz"""
        self.shapes, self.labels = [], []

    def close(self):
        pass


class GridLayer(Layer):
    """Dunyanin z = 0 duzlemi: su yuzeyi. Kareler uzakliga gore 1, 2, 5, 10... m olur"""
    TITLE, CELLS = 'Izgara', 14

    def __init__(self, world, settings=None):
        super().__init__(world, settings)
        self.cell, self.drawn = 1.0, None
        self.shapes = [Shape(LINES)]

    def reset(self):
        pass

    def update(self):
        eye = self.world.eye
        self.cell = nice(eye.distance, 6)
        middle = np.round(eye.center()[:2] / self.cell) * self.cell
        if (self.cell, *middle) == self.drawn:
            return
        self.drawn = (self.cell, *middle)
        steps = self.cell * np.arange(-self.CELLS, self.CELLS + 1)
        reach = self.cell * self.CELLS
        points, colors = [], []
        for axis in (0, 1):
            for step in steps:
                level = middle[axis] + step
                color = rgb(AXES[1 - axis][1] if abs(level) < 1e-6 * self.cell else '#33414d')      # eksenler renkli
                fade = 255 * (1 - abs(step) / reach)
                ends = np.zeros((3, 3))
                ends[:, axis], ends[:, 1 - axis] = level, middle[1 - axis] + np.array((-reach, 0, reach))
                points += [ends[0], ends[1], ends[1], ends[2]]
                colors += [(*color, 0), (*color, fade), (*color, fade), (*color, 0)]
        self.shapes[0].set(points, colors=np.array(colors))


class FramesLayer(Layer):
    """Cerceveler: kirmizi x, yesil y, mavi z"""
    TITLE = 'Çerçeveler (TF)'
    SETTINGS = (Parameter('size', 'Boyut', 0.3, 0.02, 10.0, 0.01, 'm'),
                Parameter('names', 'Adlar', True),
                Parameter('links', 'Ebeveyne çizgi', True))

    def update(self):
        self.labels, points, colors = [], [], []
        for name in self.world.frames.names():
            try:
                matrix = self.world.place(name)
            except NoTransform:
                continue
            for axis, color in AXES:
                points += [matrix[:3, 3], matrix[:3, 3] + self.settings['size'] * matrix[:3, axis]]
                colors += [rgb(color)] * 2
            parent = self.world.frames.parents.get(name)
            if self.settings['links'] and parent:
                try:
                    points += [matrix[:3, 3], self.world.place(parent)[:3, 3]]
                    colors += [rgb('#66727d')] * 2
                except NoTransform:
                    points.pop()
            if self.settings['names']:
                self.labels.append((matrix[:3, 3], name))
        self.shapes = [Shape(LINES, points, colors=np.array(colors), size=2.5)] if points else []


class TopicLayer(Layer):
    """Tek topicten beslenen katman; show() mesaji dunyaya yerlestirir"""
    PATIENCE = 0.5                            # s, mesajin anina ait donusum bu kadar beklenir
    HEAVY = False                             # buyuk mesaj: sayfa ekranda degilken dinlenmez
    WHOLE = False                             # mesajlar birbirinin ustune eklenir, buyukler de atlanamaz
    ODD_CLOCK = 'zaman damgası TF ile uyuşmuyor (use_sim_time açık mı?)'

    def __init__(self, world, name, settings=None):
        super().__init__(world, settings)
        self.name, self.reader = name, None
        self.waiting, self.last, self.odd_clock = deque(), None, False
        self.listen(True)

    @classmethod
    def fits(cls, topic):
        return True

    def listen(self, on):
        """Sayfa ekranda degilken buyuk mesajlar bosuna cozulmesin"""
        if on and self.reader is None:
            self.reader = self.world.monitor.reader(self.name, self.WHOLE)
        elif not on and self.reader is not None:
            self.reader.close()
            self.reader = None

    def take(self):
        return self.reader.take() if self.reader is not None else []

    def close(self):
        self.listen(False)

    def reset(self):
        super().reset()
        self.last = None
        self.waiting.clear()
        if self.reader is not None:           # son mesaj yeniden gelir: bir kez yayinlanan harita kaybolmasin
            self.listen(False)
            self.listen(True)

    def restyle(self):
        if self.last is not None:
            self.show(*self.last)

    def update(self):
        self.waiting.extend(self.take())
        while self.waiting:
            arrived, message = self.waiting[0]
            try:
                matrix = self._place(arrived, message.header)
            except NotYet:
                break
            except NoTransform as e:
                self.problem = str(e)
                self.waiting.popleft()
                continue
            self.waiting.popleft()
            self.problem = self.ODD_CLOCK if self.odd_clock else ''
            self.show(arrived, message, matrix)
            self.last = arrived, message, matrix

    def _place(self, arrived, header):
        """Mesajin anindaki yer. Donusum gecikirse biraz bekler, gelmezse en yenisini kullanir"""
        frame = header.frame_id.lstrip('/')
        if frame:
            self.world.frames.seen.setdefault(frame)
        try:
            matrix = self.world.place(frame, header.stamp)
            self.odd_clock = False
            return matrix
        except NotYet:
            apart, monitor = abs(seconds(header.stamp) - self.world.frames.latest(frame)), self.world.monitor
            if apart < 5.0 and monitor.flowing and monitor.now() - arrived < self.PATIENCE:
                raise
            self.odd_clock = apart >= 5.0
            try:
                return self.world.place(frame)
            except NotYet:
                raise NoTransform(self.ODD_CLOCK) from None

    def show(self, arrived, message, matrix):
        """Mesaji sekillere cevirir; cevrilemiyorsa nedenini soyleyen bir ValueError verir"""
        raise NotImplementedError


class Sweeps:
    """Biriken noktalar. Eskileri parca parca ekran kartinda durur, yalnizca son parca yenilenir"""

    def __init__(self):
        self.parts = []                       # [ilk an, son an, [noktalar], [renk degerleri], Shape]

    def add(self, now, points, values, keep, style):
        if keep <= 0.0 or not self.parts or now - self.parts[-1][0] > keep / 20:
            self.parts = [*(self.parts if keep > 0.0 else ()), [now, now, [], [], Shape(POINTS)]]
        part = self.parts[-1]
        part[1] = now
        part[2].append(points)
        part[3].append(values)
        self._fill(part, style)

    def expire(self, now, keep):
        while len(self.parts) > 1 and now - self.parts[0][1] > keep:
            self.parts.pop(0)

    def restyle(self, style):
        for part in self.parts:
            self._fill(part, style)

    @staticmethod
    def _fill(part, style):
        points = np.concatenate(part[2])
        colors, part[4].size = style(points, np.concatenate(part[3]))
        part[4].set(points, colors=colors)

    def shapes(self):
        return [part[4] for part in self.parts]


class PointsLayer(TopicLayer):
    """Lidar ve nokta bulutunun ortak yani: birikme, renk ve boyut"""
    GROUP = RANGING

    def __init__(self, world, name, settings=None):
        super().__init__(world, name, settings)
        self.sweeps = Sweeps()

    def reset(self):
        super().reset()
        self.sweeps = Sweeps()

    def restyle(self):
        self.sweeps.restyle(self._style)
        self.shapes = self.sweeps.shapes()

    def _add(self, now, points, values):
        self.sweeps.add(now, points, values, self.settings['keep'], self._style)

    def update(self):
        super().update()
        self.sweeps.expire(self.world.monitor.now(), self.settings['keep'])
        self.shapes = self.sweeps.shapes()

    def _style(self, points, values):
        """(renkler, nokta boyutu)"""
        raise NotImplementedError


class ScanLayer(PointsLayer):
    TITLE = 'Lidar'
    SETTINGS = (COLOR, Parameter('paint', 'Renklendirme', 'plain', choices=(
        ('plain', 'Tek renk'), ('distance', 'Mesafeye göre'), ('intensity', 'Yansıma şiddetine göre'))),
                Parameter('size', 'Nokta boyutu', 5.0, 1.0, 20.0, 0.5, 'px'), KEEP)

    def show(self, arrived, message, matrix):
        ranges = np.array(message.ranges, float)
        angles = message.angle_min + message.angle_increment * np.arange(ranges.size)
        good = np.isfinite(ranges) & (ranges >= message.range_min) & (ranges <= message.range_max)
        strong = np.array(message.intensities, float)
        strong = strong if strong.size == ranges.size else np.zeros(ranges.size)
        ranges, angles = ranges[good], angles[good]
        points = np.column_stack((ranges * np.cos(angles), ranges * np.sin(angles), np.zeros(ranges.size)))
        values = np.column_stack((ranges / max(message.range_max, 1e-6), strong[good]))
        self._add(arrived, moved(matrix, points), values)

    def _style(self, points, values):
        kind = self.settings['paint']
        if kind == 'plain':
            colors = np.tile(rgb(self.settings['color']), (len(points), 1))
        else:
            colors = ramp(values[:, 0] if kind == 'distance' else 1 - spread(values[:, 1]))
        return colors, self.settings['size']


class CloudLayer(PointsLayer):
    TITLE, HEAVY = 'Nokta bulutu', True
    SETTINGS = (COLOR, Parameter('paint', 'Renklendirme', 'own', choices=(
        ('own', 'Kendi rengi'), ('height', 'Yüksekliğe göre'), ('plain', 'Tek renk'))),
                Parameter('size', 'Nokta boyutu', 3.0, 1.0, 20.0, 0.5, 'px'), KEEP)
    TYPES = {1: 'i1', 2: 'u1', 3: 'i2', 4: 'u2', 5: 'i4', 6: 'u4', 7: 'f4', 8: 'f8'}      # sensor_msgs/PointField

    def show(self, arrived, message, matrix):
        fields = {f.name: f for f in message.fields}
        if not {'x', 'y', 'z'} <= set(fields):
            raise ValueError('x, y, z alanları yok')
        order = '>' if message.is_bigendian else '<'
        kind = np.dtype({'names': list(fields), 'offsets': [f.offset for f in fields.values()],
                         'formats': [order + self.TYPES[f.datatype] for f in fields.values()],
                         'itemsize': message.point_step})
        rows = np.frombuffer(message.data, np.uint8).reshape(message.height, message.row_step)
        rows = np.ascontiguousarray(rows[:, :message.width * message.point_step])
        cloud = rows.reshape(-1).view(kind)
        points = np.column_stack([cloud[a].astype(float) for a in 'xyz'])
        good = np.isfinite(points).all(axis=1)
        name = next((n for n in ('rgb', 'rgba') if n in fields), None)
        if name:                              # 0xAARRGGBB, float32 icinde saklanir
            packed = np.ascontiguousarray(cloud[name][good]).view(order + 'u4')
            own = np.column_stack([(packed >> shift & 255) for shift in (16, 8, 0)]).astype(np.uint8)
        else:
            own = np.zeros((0, 3), np.uint8)
        if not len(own):
            strong = cloud['intensity'][good].astype(float) if 'intensity' in fields else np.zeros(good.sum())
            own = ramp(1 - spread(strong)) if strong.any() else np.tile(rgb(self.settings['color']), (len(strong), 1))
        self._add(arrived, moved(matrix, points[good]), own)

    def _style(self, points, own):
        kind = self.settings['paint']
        colors = (own if kind == 'own' else ramp(1 - spread(points[:, 2])) if kind == 'height'
                  else np.tile(rgb(self.settings['color']), (len(points), 1)))
        return colors, self.settings['size']


class TrackLayer(TopicLayer):
    """Odometri: gidilen yol ve teknenin onunu gosteren ok"""
    TITLE, GROUP = 'Gidilen yol', MOTION
    SETTINGS = (COLOR, Parameter('keep', 'İz süresi', 300.0, 0.0, 3600.0, 10.0, 's'),
                Parameter('size', 'Ok boyu', 0.6, 0.0, 20.0, 0.1, 'm'))
    CLOSER = 0.05                             # m, bundan yakin nokta eklenmez

    def __init__(self, world, name, settings=None):
        super().__init__(world, name, settings)
        self.reset()

    def reset(self):
        super().reset()
        self.since = self.world.monitor.since()                # yol bundan sonra gelenlerden olusur
        self.times, self.points, self.start, self.end = np.zeros(1024), np.zeros((1024, 3)), 0, 0
        self.line, self.arrow = Shape(STRIP, size=2.5), mesh(meshes.ARROW)

    def show(self, arrived, message, matrix):
        if arrived < self.since:
            return
        here = matrix @ pose_matrix(message.pose.pose)
        spot = here[:3, 3]
        if not np.isfinite(spot).all():
            raise ValueError('konum geçersiz')
        if self.end == self.start or np.linalg.norm(self.points[self.end - 1] - spot) > self.CLOSER:
            if self.end == len(self.times):   # dolunca eskiyenleri birakip iki kat yer acar
                kept = slice(self.start, self.end)
                room = max(1024, 2 * (self.end - self.start))
                self.times, self.points = np.resize(self.times[kept], room), np.resize(self.points[kept], (room, 3))
                self.start, self.end = 0, self.end - self.start
            self.times[self.end], self.points[self.end] = arrived, spot
            self.end += 1
        while self.end - self.start > 1 and arrived - self.times[self.start] > self.settings['keep']:
            self.start += 1
        size = self.settings['size']
        self.line.set(np.vstack((self.points[self.start:self.end], spot)))
        self.arrow.matrix = here @ placed((0, 0, 0), scale=max(1e-6, size))
        self.line.color = self.arrow.color = rgba(self.settings['color'])
        self.shapes = [self.line, self.arrow] if size > 0 else [self.line]


class PathLayer(TopicLayer):
    """nav_msgs/Path"""
    TITLE, GROUP = 'Planlanan yol', MOTION
    SETTINGS = (COLOR, Parameter('dots', 'Ara noktalar', True))

    def show(self, arrived, message, matrix):
        points = np.array([(p.pose.position.x, p.pose.position.y, p.pose.position.z) for p in message.poses], float)
        points, color = moved(matrix, points.reshape(-1, 3)), rgba(self.settings['color'])
        self.shapes = [Shape(STRIP, points, color=color, size=2.5)]
        if self.settings['dots']:
            self.shapes.append(Shape(POINTS, points, color=color, size=7))


class PoseLayer(TopicLayer):
    """PoseStamped, PoseWithCovarianceStamped, PoseArray"""
    TITLE, GROUP = 'Konum ve yön', MOTION
    SETTINGS = (COLOR, Parameter('size', 'Ok boyu', 1.0, 0.05, 20.0, 0.05, 'm'))

    def show(self, arrived, message, matrix):
        poses = message.poses if hasattr(message, 'poses') else [getattr(message.pose, 'pose', message.pose)]
        size = placed((0, 0, 0), scale=self.settings['size'])
        self.shapes = [many(meshes.ARROW, [matrix @ pose_matrix(p) @ size for p in poses], rgba(self.settings['color']))]


class PointLayer(TopicLayer):
    TITLE, GROUP = 'Nokta', MOTION
    SETTINGS = (COLOR, Parameter('size', 'Çap', 0.3, 0.02, 10.0, 0.02, 'm'))

    def show(self, arrived, message, matrix):
        p = message.point
        place = matrix @ placed((p.x, p.y, p.z), scale=self.settings['size'])
        self.shapes = [mesh(meshes.SPHERE, matrix=place, color=rgba(self.settings['color']))]


class PolygonLayer(TopicLayer):
    TITLE, GROUP = 'Çokgen', MARKS
    SETTINGS = (COLOR,)

    def show(self, arrived, message, matrix):
        points = [(p.x, p.y, p.z) for p in message.polygon.points]
        self.shapes = [Shape(STRIP, points + points[:1], matrix=matrix, color=rgba(self.settings['color']), size=2.5)]


def many(vertices, matrices, color=(1, 1, 1, 1), colors=None):
    """Ayni sekli matrices'teki yerlere kopyalar; colors verilirse her kopyanin rengi ayridir (0-255)"""
    matrices, n = np.reshape(matrices, (-1, 4, 4)), len(vertices)
    points = np.einsum('mij,nj->mni', matrices[:, :3, :3], vertices[:, :3]) + matrices[:, None, :3, 3]
    normals = np.einsum('mij,nj->mni', matrices[:, :3, :3], vertices[:, 3:])
    return Shape(TRIANGLES, points.reshape(-1, 3), normals.reshape(-1, 3),
                 None if colors is None else np.repeat(colors, n, axis=0), color=color)


class MapLayer(TopicLayer):
    """nav_msgs/OccupancyGrid: dolu acik, bos koyu, bilinmeyen saydam"""
    TITLE, GROUP, HEAVY = 'Harita', MARKS, True
    SETTINGS = (Parameter('opacity', 'Opaklık', 0.8, 0.05, 1.0, 0.05),)

    def show(self, arrived, message, matrix):
        info = message.info
        cells = np.array(message.data, np.int16).reshape(info.height, info.width)
        share = np.clip(cells, 0, 100)[:, :, None] / 100
        pixels = np.zeros((info.height, info.width, 4), np.uint8)
        pixels[:, :, :3] = np.array(rgb('#1f2a33')) * (1 - share) + np.array(rgb('#e8edf1')) * share
        pixels[:, :, 3] = np.where(cells < 0, 0, 255)
        size = placed((0, 0, 0), scale=(info.width * info.resolution, info.height * info.resolution, 1))
        shape = sheet(((0, 0, 0), (1, 0, 0), (1, 1, 0), (0, 1, 0)), matrix @ pose_matrix(info.origin) @ size)
        shape.color = (1, 1, 1, self.settings['opacity'])
        shape.set_picture(QImage(pixels.data, info.width, info.height, 4 * info.width, QImage.Format_RGBA8888).copy())
        self.shapes = [shape]


def sheet(corners, matrix):
    """Uzerine resim yapistirilan dortgen. corners: resmin (0,0), (1,0), (1,1), (0,1) koseleri"""
    corners, spots = np.array(corners, float), np.array(((0, 0, 0), (1, 0, 0), (1, 1, 0), (0, 1, 0)), float)
    order = [0, 1, 2, 0, 2, 3]
    return Shape(PICTURE, corners[order], spots[order], matrix=matrix)


class ImageLayer(TopicLayer):
    """Renkli goruntu kameranin onune asilir, derinlik goruntusu nokta bulutuna cevrilir"""
    TITLE, GROUP, HEAVY = 'Kamera', CAMERA, True
    PHOTO = (Parameter('reach', 'Uzaklık', 2.0, 0.1, 50.0, 0.1, 'm', hint='Görüntü kameranın bu kadar önüne asılır'),
             Parameter('opacity', 'Opaklık', 0.85, 0.05, 1.0, 0.05))
    DEPTH = (Parameter('step', 'Seyreltme', 4, 1, 16, 1, 'piksel', hint='Kaç pikselde bir nokta çizileceği'),
             Parameter('size', 'Nokta boyutu', 3.0, 1.0, 20.0, 0.5, 'px'))
    SETTINGS = PHOTO + DEPTH

    def __init__(self, world, name, settings=None):
        self.picture, self.info, self.info_reader = Picture(), None, None
        super().__init__(world, name, settings)

    def listen(self, on):
        super().listen(on)
        if not on and self.info_reader is not None:
            self.info_reader.close()
            self.info_reader = None

    def options(self):
        return self.PHOTO if self.picture.depth is None else self.DEPTH

    def update(self):
        if self.reader is not None and self.info_reader is None:
            name = self._info_topic()
            if name:
                self.info_reader = self.world.monitor.reader(name)
        for _, self.info in self.info_reader.take() if self.info_reader is not None else ():
            pass
        super().update()

    def _info_topic(self):
        """Ayni klasordeki, yoksa bir ustteki camera_info. /raw/... kameralar bozulmus olanlarinkini paylasir"""
        raw, folder = ('/raw', self.name[4:]) if self.name.startswith('/raw/') else ('', self.name)
        while '/' in folder:
            folder = folder.rpartition('/')[0]
            for name in (f'{raw}{folder}/camera_info', f'{folder}/camera_info'):
                topic = self.world.topics.get(name)
                if topic is not None and topic.publishers:
                    return name
        return None

    def show(self, arrived, message, matrix):
        if self.info is None or not self.info.k[0]:
            raise ValueError('camera_info bekleniyor' if self.info_reader else 'bu kameranın camera_info topici yok')
        self.picture.read(message)
        if self.picture.image.isNull():
            raise ValueError(self.picture.text)
        w, h, k = self.picture.image.width(), self.picture.image.height(), np.array(self.info.k)
        fx, fy = k[0] * w / self.info.width, k[4] * h / self.info.height          # goruntu kucultulmus olabilir
        cx, cy = k[2] * w / self.info.width, k[5] * h / self.info.height
        if 'optical' not in message.header.frame_id:           # Gazebo'da kamera +x yonune bakar
            matrix = matrix @ np.array([[0, 0, 1, 0], [-1, 0, 0, 0], [0, -1, 0, 0], [0, 0, 0, 1]], float)
        if self.picture.depth is not None:
            step = self.settings['step']
            depth = self.picture.depth[::step, ::step]
            v, u = np.nonzero(np.isfinite(depth))
            z = depth[v, u].astype(float)
            points = np.column_stack(((u * step - cx) / fx * z, (v * step - cy) / fy * z, z))
            self.shapes = [Shape(POINTS, points, colors=ramp(z / self.picture.far), matrix=matrix,
                                 size=self.settings['size'])]
            return
        z = self.settings['reach']
        corners = [((u - cx) / fx * z, (v - cy) / fy * z, z) for u, v in ((0, 0), (w, 0), (w, h), (0, h))]
        picture = sheet(corners, matrix)
        picture.color = (1, 1, 1, self.settings['opacity'])
        picture.set_picture(self.picture.image)
        edges = [p for i, c in enumerate(corners) for p in ((0, 0, 0), c, c, corners[(i + 1) % 4])]
        self.shapes = [Shape(LINES, edges, matrix=matrix, color=rgba('#8593a1'), size=1.5), picture]


class MarkerLayer(TopicLayer):
    """visualization_msgs/Marker ve MarkerArray"""
    TITLE, GROUP, WHOLE = 'İşaretler', MARKS, True
    (ARROW, CUBE, SPHERE, CYLINDER, LINE_STRIP, LINE_LIST, CUBE_LIST, SPHERE_LIST, DOTS, TEXT, MESH,
     TRIANGLE_LIST) = range(12)
    SOLIDS = {CUBE: meshes.BOX, SPHERE: meshes.SPHERE, CYLINDER: meshes.CYLINDER}

    def reset(self):
        super().reset()
        self.markers = {}                     # (ad alani, no) -> [Marker, sekiller, yazi, silinecegi an]

    def __init__(self, world, name, settings=None):
        super().__init__(world, name, settings)
        self.waiting = deque()                # sinirsiz: tek mesajda binlerce isaret olabilir, hicbiri atlanamaz
        self.reset()

    def update(self):
        self.waiting.extend((a, m) for a, message in self.take() for m in getattr(message, 'markers', [message]))
        now, held = self.world.monitor.now(), {}               # held: konumu henuz bilinmeyenler, anahtar -> [(an, Marker)]
        problem = '' if self.waiting else self.problem
        for arrived, marker in self.waiting:
            key = marker.ns, marker.id
            if marker.action == 3:            # DELETEALL
                self.markers, held = {}, {}
            elif marker.action == 2:
                self.markers.pop(key, None)
                held.pop(key, None)
            else:
                try:
                    matrix = self._place(arrived, marker.header)
                    ends = arrived + seconds(marker.lifetime) if seconds(marker.lifetime) > 0 else math.inf
                    self.markers[key] = [marker, *self._shapes(marker, matrix), ends]
                    held.pop(key, None)       # beklemekte olan daha eskiydi
                except NotYet:
                    held.setdefault(key, []).append((arrived, marker))
                except Exception as e:        # bozuk isaret digerlerini gizlemesin
                    problem = str(e)
        self.waiting, self.problem = deque(m for same in held.values() for m in same), problem
        self.markers = {k: m for k, m in self.markers.items() if m[3] > now}
        for shown in self.markers.values():
            marker, shapes, text, _ = shown
            if marker.frame_locked:           # cercevesiyle birlikte tasinir
                try:
                    matrix = self.world.place(marker.header.frame_id)
                except NoTransform:
                    continue
                for shape in shapes:
                    shape.matrix = matrix @ shape.home
                if text:
                    shown[2] = self._text(marker, matrix)
        self.shapes = [s for m in self.markers.values() for s in m[1]]
        self.labels = [m[2] for m in self.markers.values() if m[2]]

    @staticmethod
    def _text(marker, matrix):
        return (matrix @ pose_matrix(marker.pose))[:3, 3], marker.text

    def _shapes(self, marker, matrix):
        """(sekiller, yazi)"""
        kind, c, s = marker.type, marker.color, marker.scale
        color, home = (c.r, c.g, c.b, c.a), pose_matrix(marker.pose)
        points = np.array([(p.x, p.y, p.z) for p in marker.points], float).reshape(-1, 3)
        colors = None
        if len(marker.colors) == len(points) and len(points):
            colors, color = np.array([(p.r, p.g, p.b, p.a) for p in marker.colors]) * 255, (1, 1, 1, 1)
        if kind == self.TEXT:
            return [], self._text(marker, matrix)
        if kind == self.ARROW and len(points) >= 2:
            home, shape = home @ self._between(points[0], points[1], s), mesh(meshes.ARROW, color=color)
        elif kind == self.ARROW:              # ok 1 m, kalinligi 0,2 m cizilir
            home, shape = home @ placed((0, 0, 0), scale=(s.x, 5 * s.y, 5 * s.z)), mesh(meshes.ARROW, color=color)
        elif kind in self.SOLIDS:
            home, shape = home @ placed((0, 0, 0), scale=(s.x, s.y, s.z)), mesh(self.SOLIDS[kind], color=color)
        elif kind in (self.CUBE_LIST, self.SPHERE_LIST):
            places = [placed(p, scale=(s.x, s.y, s.z)) for p in points]
            shape = many(meshes.BOX if kind == self.CUBE_LIST else meshes.SPHERE, places, color, colors)
        elif kind in (self.LINE_STRIP, self.LINE_LIST):
            shape = Shape(STRIP if kind == self.LINE_STRIP else LINES, points, colors=colors, color=color, size=2.5)
        elif kind == self.DOTS:
            shape = Shape(POINTS, points, colors=colors, color=color, size=5)
        elif kind == self.TRIANGLE_LIST:
            home, triangles = home @ placed((0, 0, 0), scale=(s.x, s.y, s.z)), meshes.flat(points)
            shape = Shape(TRIANGLES, triangles[:, :3], triangles[:, 3:], colors=colors, color=color)
        elif kind == self.MESH:
            home, shape = home @ placed((0, 0, 0), scale=(s.x, s.y, s.z)), mesh(meshes.load(marker.mesh_resource))
            shape.color = color if any(color[:3]) else (0.8, 0.8, 0.8, 1.0)
        else:
            raise ValueError(f'{kind} türündeki işaretçi gösterilemiyor')
        shape.home, shape.matrix = home, matrix @ home
        return [shape], None

    @staticmethod
    def _between(start, end, scale):
        """1 m'lik oku start'tan end'e uzatir. scale.x: govde capi, scale.y: uc capi"""
        along = end - start
        length = max(np.linalg.norm(along), 1e-9)
        x = along / length
        y = np.cross((0, 0, 1) if abs(x[2]) < 0.9 else (1, 0, 0), x)
        y /= np.linalg.norm(y)
        wide = 10 * (scale.x or 0.05)
        out = np.eye(4)
        out[:3, 0], out[:3, 1], out[:3, 2], out[:3, 3] = along, wide * y, wide * np.cross(x, y), start
        return out


class RobotLayer(TopicLayer):
    """URDF modeli; parcalarin yerini TF belirler"""
    TITLE = 'Tekne modeli'
    SETTINGS = (Parameter('opacity', 'Opaklık', 1.0, 0.05, 1.0, 0.05),)

    def __init__(self, world, name, settings=None):
        super().__init__(world, name, settings)
        self.parts, self.trouble, self.text = [], '', None     # parts: (cerceve, matris, Shape)

    @classmethod
    def fits(cls, topic):
        return topic.name.endswith('robot_description')

    def reset(self):
        pass                                  # model ayni kalir, yeri her karede TF'den gelir

    def settled(self):
        return bool(self.parts)

    def restyle(self):
        for _, _, shape in self.parts:
            shape.color = (*shape.color[:3], shape.alpha * self.settings['opacity'])

    def update(self):
        for _, message in self.take():
            if message.data != self.text:
                self.text = message.data
                parts, problems = read_robot(message.data)
                self.trouble, self.parts = '; '.join(dict.fromkeys(problems)), []
                for p in parts:
                    # Koyu renkler koyu zeminde kaybolmasin diye biraz aciltilir
                    shape = mesh(p.vertices, color=(*(0.2 + 0.8 * v for v in p.color[:3]), p.color[3]))
                    shape.alpha = p.color[3]
                    self.parts.append((p.frame, p.matrix, shape))
                self.restyle()
        self.shapes, missing = [], []
        for frame, matrix, shape in self.parts:
            try:
                shape.matrix = self.world.place(frame) @ matrix
                self.shapes.append(shape)
            except NoTransform as e:
                missing.append(str(e))
        self.problem = self.trouble or (missing[0] if missing else '')


LAYERS = {
    'std_msgs/msg/String': RobotLayer,
    'sensor_msgs/msg/LaserScan': ScanLayer, 'sensor_msgs/msg/PointCloud2': CloudLayer,
    'sensor_msgs/msg/Image': ImageLayer, 'sensor_msgs/msg/CompressedImage': ImageLayer,
    'nav_msgs/msg/Odometry': TrackLayer, 'nav_msgs/msg/Path': PathLayer, 'nav_msgs/msg/OccupancyGrid': MapLayer,
    'geometry_msgs/msg/PoseStamped': PoseLayer, 'geometry_msgs/msg/PoseWithCovarianceStamped': PoseLayer,
    'geometry_msgs/msg/PoseArray': PoseLayer, 'geometry_msgs/msg/PointStamped': PointLayer,
    'geometry_msgs/msg/PolygonStamped': PolygonLayer,
    'visualization_msgs/msg/Marker': MarkerLayer, 'visualization_msgs/msg/MarkerArray': MarkerLayer,
}


def layer_for(topic):
    """Topici gosterebilen katman sinifi, yoksa None"""
    kind = LAYERS.get(topic.type)
    return kind if kind is not None and kind.fits(topic) else None
