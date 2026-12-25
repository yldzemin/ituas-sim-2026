"""Kamera ve derinlik kamerasi bozuculari"""
from dataclasses import dataclass, field

import cv2
import numpy as np

from ..parameters import Parameter as P
from .effect import Effect, Episode, Sample, Wander, link
from .weather import WeatherEffect

MOUNT = np.array([0.5, 0.0, 0.4])             # m, kameranin base_link'e gore yeri


@dataclass
class ImageSample(Sample):
    image: np.ndarray = field(default_factory=lambda: np.zeros((1, 1, 3), np.uint8))     # RGB
    focal: float = 380.0                      # piksel


@dataclass
class DepthSample(Sample):
    depth: np.ndarray = field(default_factory=lambda: np.zeros((1, 1), np.float32))      # m, gecersiz: nan
    focal: float = 380.0


def rays(shape, focal, scale=1):
    """Her pikselin govde eksenindeki yonu (x = 1): sag ve asagi bilesenler"""
    h, w = shape[0] // scale, shape[1] // scale
    f = focal / scale
    return (np.arange(w) - (w - 1) / 2)[None, :] / f, (np.arange(h) - (h - 1) / 2)[:, None] / f


def distance_map(shape, focal, world, far=2000.0, scale=4):
    """Pikselin gordugu cismin uzakligi: su yuzeyi geometriden, cisimler lidardan"""
    right, below = rays(shape, focal, scale)
    down = world.down(1.0, -right, -below)
    length = np.sqrt(1.0 + right ** 2 + below ** 2)
    height = world.height + MOUNT[2]
    dist = np.where(down > 1e-4, height * length / np.maximum(down, 1e-4), far)
    if world.scan is not None and world.scan.ranges.size > 1:
        s = world.scan
        angle = np.arctan(-right[0])
        index = np.rint((angle - s.angles[0]) / (s.angles[1] - s.angles[0])).astype(int) % s.angles.size
        r = np.maximum(s.ranges[index] - MOUNT[0], 0.1)
        dist = np.minimum(dist, np.where(np.isfinite(r), r, far)[None, :])
    return cv2.resize(np.minimum(dist, far).astype(np.float32), (shape[1], shape[0]))


def blend(image, color, alpha):
    """alpha (H,W) oraninda renge ya da ikinci goruntuye karistirir"""
    a = alpha[:, :, None].astype(np.float32)
    return np.clip(image * (1.0 - a) + np.asarray(color, np.float32) * a, 0, 255).astype(np.uint8)


class CameraWeather(WeatherEffect):
    HAZE = (198, 204, 210)

    def apply(self, sample, world):
        img = sample.image
        fog = 1.0 - np.exp(-self.extinction * distance_map(img.shape, sample.focal, world))
        out = blend(img, self.HAZE, fog)
        if self.rain:
            h, w = img.shape[:2]
            streaks = np.zeros((h, w), np.uint8)
            slant, count = self.rng.normal(0.05, 0.03), int(6 * self.rain)
            for x, y, near in zip(self.rng.integers(0, w, count), self.rng.integers(-40, h, count),
                                  self.rng.random(count)):
                length = 8 + 45 * near ** 3
                cv2.line(streaks, (int(x), int(y)), (int(x + slant * length), int(y + length)),
                         int(50 + 90 * near), 1 + int(near > 0.93), cv2.LINE_AA)
            out = cv2.add(out, cv2.cvtColor(cv2.GaussianBlur(streaks, (3, 3), 0) // 2, cv2.COLOR_GRAY2RGB))
        sample.image = out


class Glare(Effect):
    key = 'camera.glare'
    title = 'Güneş parlaması'
    hint = 'Güneşe doğru bakınca görüntü soluklaşır. Güneşin yeri Ortam sekmesinden ayarlanır'
    parameters = (P('strength', 'Şiddet', 1.0, 0, 3, 0.1),)

    def apply(self, sample, world):
        sun = world.to_body(world.sun)
        if world.sun[2] <= 0.0 or sun[0] <= 0.05:
            return
        right, below = rays(sample.image.shape, sample.focal, 4)
        off = np.hypot(right + sun[1] / sun[0], below + sun[2] / sun[0])
        light = 45.0 * np.exp(-(np.arccos(np.clip(sun[0], -1, 1)) / 0.6) ** 2) + 330.0 / (1.0 + (off / 0.09) ** 2)
        light = cv2.resize((self['strength'] * light).astype(np.float32), sample.image.shape[1::-1])
        sample.image = np.clip(sample.image + light[:, :, None] * np.array([1.0, 0.97, 0.88], np.float32),
                               0, 255).astype(np.uint8)


class Drops(Effect):
    key = 'camera.drops'
    title = 'Lenste su damlaları'
    parameters = (
        P('count', 'Damla sayısı', 8, 0, 60, 1),
        P('size', 'Boy', 22.0, 4, 90, 1, 'piksel'),
        P('life', 'Kuruma süresi', 15.0, 1, 120, 1, 's'),
    )

    def __init__(self, values, rng):
        super().__init__(values, rng)
        self.drops = np.zeros((0, 4))         # x, y (0-1), yaricap carpani, kalan sure

    def apply(self, sample, world):
        self.drops = self.drops[self.drops[:, 3] > sample.dt] - [0, 0, 0, sample.dt]
        missing = self['count'] - len(self.drops)
        if missing > 0:                       # damlalar hep ayni anda kurumasin diye sureler farkli
            new = self.rng.random((missing, 4))
            new[:, 2], new[:, 3] = self.rng.lognormal(0.0, 0.45, missing), new[:, 3] * self['life']
            self.drops = np.vstack([self.drops, new])
        self.drops = self.drops[:self['count']]
        h, w = sample.image.shape[:2]
        inside, rim = np.zeros((h, w), np.uint8), np.zeros((h, w), np.uint8)
        for x, y, r, _ in self.drops:
            r = max(2, int(r * self['size']))
            cv2.ellipse(inside, (int(x * w), int(y * h)), (r, int(1.15 * r)), 0, 0, 360, 255, -1, cv2.LINE_AA)
            cv2.ellipse(rim, (int(x * w), int(y * h)), (r, int(1.15 * r)), 0, 0, 360, 255, max(1, r // 6), cv2.LINE_AA)
        small = cv2.GaussianBlur(cv2.resize(sample.image, (w // 8, h // 8), interpolation=cv2.INTER_AREA), (0, 0), 2.5)
        # Damla mercek gibi davranir: icinde sahne ters ve bulanik gorunur
        lens = cv2.resize(cv2.flip(small, 0), (w, h)).astype(np.float32) * 0.35 \
            + cv2.resize(small, (w, h)).astype(np.float32) * 0.70
        out = blend(sample.image, lens, cv2.GaussianBlur(inside, (0, 0), 2.0) / 255.0 * 0.92)
        sample.image = blend(out, (25, 30, 35), cv2.GaussianBlur(rim, (0, 0), 1.5) / 255.0 * 0.35)


class LensDirt(Effect):
    key = 'camera.dirt'
    title = 'Kirli lens'
    hint = 'Kurumuş tuz ve çamur lekeleri'
    parameters = (P('amount', 'Kaplanan alan', 12.0, 0, 100, 1, '%'), P('opacity', 'Koyuluk', 0.6, 0, 1, 0.05))

    def __init__(self, values, rng):
        super().__init__(values, rng)
        self.stain = None

    def apply(self, sample, world):
        h, w = sample.image.shape[:2]
        if self.stain is None or self.stain.shape != (h, w):
            self.stain = sum(a * cv2.resize(self.rng.random((n, n * 4 // 3)).astype(np.float32), (w, h),
                                            interpolation=cv2.INTER_CUBIC) for n, a in ((5, 1.0), (14, 0.5), (45, 0.25)))
        edge = np.percentile(self.stain[::8, ::8], 100.0 - self['amount'])
        mask = np.clip((self.stain - edge) / 0.12, 0.0, 1.0) * self['opacity']
        sample.image = blend(sample.image, (150, 143, 128), mask)


class MotionBlur(Effect):
    key = 'camera.motion_blur'
    title = 'Hareket bulanıklığı'
    hint = 'Teknenin dönüş ve yalpa hızından hesaplanır'
    parameters = (P('exposure', 'Pozlama süresi', 20.0, 0, 100, 1, 'ms', 'Loş ışıkta uzar'),)

    def apply(self, sample, world):
        shift = 1e-3 * self['exposure'] * sample.focal * np.array([world.rates[2], -world.rates[1]])
        n = int(np.hypot(*shift)) + 1
        if n < 2:
            return
        n = min(n, 60) | 1
        kernel, c = np.zeros((n, n), np.float32), n // 2
        d = shift / np.hypot(*shift) * c
        cv2.line(kernel, (int(round(c - d[0])), int(round(c - d[1]))), (int(round(c + d[0])), int(round(c + d[1]))), 1.0)
        sample.image = cv2.filter2D(sample.image, -1, kernel / kernel.sum())


class Defocus(Effect):
    key = 'camera.focus'
    title = 'Netlik bozukluğu'
    parameters = (P('sigma', 'Bulanıklık', 1.5, 0, 15, 0.1, 'piksel'),)

    def apply(self, sample, world):
        if self['sigma'] > 0.05:
            sample.image = cv2.GaussianBlur(sample.image, (0, 0), self['sigma'])


class Exposure(Effect):
    key = 'camera.exposure'
    title = 'Pozlama hatası'
    parameters = (
        P('offset', 'Sabit hata', 0.0, -4, 4, 0.1, 'EV', '-1: yarı parlaklık, +1: iki kat'),
        P('wander', 'Oynama', 0.3, 0, 2, 0.05, 'EV', 'Otomatik pozlamanın gidip gelmesi'),
    )

    def __init__(self, values, rng):
        super().__init__(values, rng)
        self.drift = Wander(rng, 1)

    def apply(self, sample, world):
        ev = self['offset'] + self.drift.step(sample.dt, self['wander'], 2.0)[0]
        table = 255.0 * np.clip((np.arange(256) / 255.0) ** 2.2 * 2.0 ** ev, 0, 1) ** (1 / 2.2)
        sample.image = cv2.LUT(sample.image, np.rint(table).astype(np.uint8))


class PixelNoise(Effect):
    key = 'camera.noise'
    title = 'Piksel gürültüsü'
    parameters = (P('sigma', 'Şiddet', 6.0, 0, 80, 0.5, '/255', 'Orta parlaklıktaki standart sapma'),)

    def apply(self, sample, world):
        h, w, colors = sample.image.shape
        noise = np.empty((h, w * colors), np.float32)          # randn cok kanalli dizide yalnizca ilkini doldurur
        noise = cv2.randn(noise, 0.0, 1.0).reshape(h, w, colors)
        # Foton gurultusu parlaklikla, okuma gurultusu sabit
        gain = (self['sigma'] * np.sqrt(0.3 + 1.4 * np.arange(256) / 255.0)).astype(np.float32)
        sample.image = np.clip(sample.image + noise * gain[sample.image] + 0.5, 0, 255).astype(np.uint8)


class Glitch(Effect):
    key = 'camera.glitch'
    title = 'Görüntü yırtılması'
    hint = 'Gevşek kablo ya da dolu USB hattı: satırlar kayar ya da kararır'
    parameters = (P('chance', 'Bozuk kare oranı', 2.0, 0, 100, 0.5, '%'),)

    def apply(self, sample, world):
        if self.rng.random() >= 0.01 * self['chance']:
            return
        img = sample.image.copy()
        h, w = img.shape[:2]
        for _ in range(self.rng.integers(1, 5)):
            top = self.rng.integers(0, h)
            rows = slice(top, top + self.rng.integers(6, h // 4))
            img[rows] = np.roll(img[rows], self.rng.integers(20, w), axis=1) if self.rng.random() < 0.7 else 16
        sample.image = img


class StereoNoise(Effect):
    key = 'depth.noise'
    title = 'Stereo hatası'
    hint = 'Hata uzaklığın karesiyle büyür'
    parameters = (
        P('disparity', 'Eşleştirme hatası', 0.15, 0, 2, 0.01, 'piksel'),
        P('baseline', 'İki lens arası', 0.075, 0.02, 0.5, 0.005, 'm', 'OAK-D: 0,075'),
    )

    def apply(self, sample, world):
        noise = np.empty(sample.depth.shape, np.float32)
        cv2.randn(noise, 0.0, self['disparity'] / (sample.focal * self['baseline']))
        with np.errstate(invalid='ignore', divide='ignore'):
            sample.depth = 1.0 / np.maximum(1.0 / sample.depth + noise, 1e-3)


class DepthHoles(Effect):
    key = 'depth.holes'
    title = 'Boşluklar'
    hint = 'Dokusuz ve parlak yüzeyde eşleşme bulunamaz'
    parameters = (
        P('area', 'Rastgele boşluk', 8.0, 0, 100, 1, '%'),
        P('water', 'Su yüzeyinde boşluk', 60.0, 0, 100, 5, '%'),
    )

    def apply(self, sample, world):
        h, w = sample.depth.shape
        blobs = cv2.resize(self.rng.random((h // 10, w // 10)).astype(np.float32), (w, h))
        limit = np.full((h, w), np.percentile(blobs[::8, ::8], self['area']), np.float32)
        right, below = rays((h, w), sample.focal)
        down = world.down(1.0, -right, -below)
        surface = (world.height + MOUNT[2]) / np.maximum(down, 1e-4)
        with np.errstate(invalid='ignore'):
            water = (down > 1e-4) & (np.abs(sample.depth - surface) < 0.08 * surface + 0.05)
        limit[water] = np.percentile(blobs[::8, ::8], self['water'])
        sample.depth = np.where(blobs < limit, np.nan, sample.depth).astype(np.float32)


class DepthWeather(WeatherEffect):
    def apply(self, sample, world):
        with np.errstate(invalid='ignore'):
            sample.depth = np.where(np.exp(-self.extinction * sample.depth) < 0.15, np.nan, sample.depth)


class Freeze(Effect):
    key = 'camera.freeze'
    title = 'Donma'
    hint = 'Kamera arada bir birkaç saniye görüntü göndermez'
    parameters = (P('rate', 'Sıklık', 1.0, 0, 30, 0.5, '/dakika'), P('duration', 'Ortalama süre', 2.0, 0.1, 30, 0.1, 's'))

    def __init__(self, values, rng):
        super().__init__(values, rng)
        self.episode = Episode(rng)

    def apply(self, sample, world):
        sample.lost = self.episode.step(sample.dt, self['rate'], self['duration'])[0] or sample.lost


# Sira onemlidir: hava, gunes, lens, optik, algilayici, kablo
EFFECTS = (CameraWeather, Glare, Drops, LensDirt, MotionBlur, Defocus, Exposure, PixelNoise, Glitch, Freeze,
           link('camera', 60.0))
DEPTH_EFFECTS = (DepthWeather, StereoNoise, DepthHoles, link('depth', 80.0))
