"""Lidar bozuculari"""
from dataclasses import dataclass, field

import numpy as np

from ..parameters import Parameter as P
from .effect import Effect, Sample, link
from .weather import LidarWeather


@dataclass
class LidarSample(Sample):
    """Isinlar tek boyutludur; katmanlar alttan uste arka arkaya gelir"""
    ranges: np.ndarray = field(default_factory=lambda: np.zeros(0))      # m, donus yoksa inf
    angles: np.ndarray = field(default_factory=lambda: np.zeros(0))      # rad, 0 = ileri, + = sol
    rise: np.ndarray = field(default_factory=lambda: np.zeros(1))        # rad, isinin yataydan yukari acisi
    low: float = 0.4
    high: float = 100.0

    def clean(self):
        """Menzil disi ve gecersiz degerleri 'donus yok' yapar"""
        with np.errstate(invalid='ignore'):
            ok = (self.ranges >= self.low) & (self.ranges <= self.high)
        self.ranges = np.where(ok, self.ranges, np.inf)

    def nearest(self, rings):
        """Her yondeki en yakin donus: butun katmanlar tek katmanda"""
        n = self.ranges.size // rings
        return LidarSample(ranges=self.ranges.reshape(rings, n).min(axis=0), angles=self.angles[:n],
                           low=self.low, high=self.high)


class WaterHits(Effect):
    key = 'lidar.water'
    title = 'Su yansıması'
    hint = 'Tekne yalpalayınca suya inen ışınlar arkadaki cismi göremez, bazen sudan geri döner'
    parameters = (
        P('chance', 'Yakında geri dönme olasılığı', 30.0, 0, 100, 1, '%'),
        P('reach', 'Etkili mesafe', 6.0, 0.5, 30, 0.5, 'm', 'Uzakta ışın suyu sıyırır ve geri dönmez'),
        P('ripple', 'Yüzey pürüzü', 0.6, 0, 5, 0.1, '°', 'Küçük dalgaların eğimi'),
    )

    def apply(self, sample, world):
        a, flat = sample.angles, np.cos(sample.rise)
        down = world.down(flat * np.cos(a), flat * np.sin(a), np.sin(sample.rise)) \
            + np.radians(self['ripple']) * self.rng.normal(size=a.shape)
        with np.errstate(divide='ignore'):
            hit = np.where(down > 1e-4, world.above(world.lidar) / down, np.inf)
        back = self.rng.random(a.shape) < 0.01 * self['chance'] * np.exp(-hit / self['reach'])
        sample.ranges = np.where(hit < sample.ranges, np.where(back, hit, np.inf), sample.ranges)


class RangeNoise(Effect):
    key = 'lidar.noise'
    title = 'Mesafe gürültüsü'
    parameters = (
        P('sigma', 'Sabit hata', 0.02, 0, 0.3, 0.005, 'm', 'Standart sapma'),
        P('relative', 'Mesafeyle artan hata', 0.5, 0, 5, 0.1, '%'),
    )

    def apply(self, sample, world):
        ok = np.isfinite(sample.ranges)
        r = sample.ranges[ok]
        sample.ranges[ok] = r + (self['sigma'] + 0.01 * self['relative'] * r) * self.rng.normal(size=r.shape)


class Dropout(Effect):
    key = 'lidar.dropout'
    title = 'Kayıp noktalar'
    hint = 'Koyu, ıslak ya da eğik yüzeyden dönmeyen ışınlar'
    parameters = (P('chance', 'Oran', 3.0, 0, 100, 0.5, '%'),)

    def apply(self, sample, world):
        sample.ranges[self.rng.random(sample.ranges.shape) < 0.01 * self['chance']] = np.inf


class Spray(Effect):
    key = 'lidar.spray'
    title = 'Su sıçraması'
    hint = 'Yakında asılı damlalardan gelen sahte noktalar'
    parameters = (
        P('chance', 'Oran', 1.0, 0, 50, 0.5, '%'),
        P('distance', 'Ortalama uzaklık', 1.0, 0.1, 10, 0.1, 'm'),
    )

    def apply(self, sample, world):
        near = sample.low + self.rng.exponential(self['distance'], sample.ranges.shape)
        hit = self.rng.random(sample.ranges.shape) < 0.01 * self['chance']
        sample.ranges = np.where(hit & (near < sample.ranges), near, sample.ranges)


class LensDirt(Effect):
    key = 'lidar.dirt'
    title = 'Kirli lens'
    hint = 'Lensin bir bölümü çamur ya da tuzla kaplı: o yönü göremez'
    parameters = (
        P('direction', 'Kirin yönü', 40.0, -180, 180, 5, '°', '0° ileri, 90° sol'),
        P('width', 'Genişlik', 25.0, 0, 360, 5, '°'),
        P('density', 'Yoğunluk', 90.0, 0, 100, 5, '%'),
    )

    def apply(self, sample, world):
        off = np.abs(np.angle(np.exp(1j * (sample.angles - np.radians(self['direction'])))))
        blocked = (off < np.radians(0.5 * self['width'])) & (
            self.rng.random(off.shape) < 0.01 * self['density'])
        sample.ranges[blocked] = np.inf


# Sira onemlidir: once cevre (su, hava), sonra sensorun kendisi
EFFECTS = (WaterHits, LidarWeather, Spray, LensDirt, Dropout, RangeNoise, link('lidar', 30.0))
