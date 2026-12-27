"""Butun sensor bozucularinin ortak temeli.

Yeni bir bozucu yazmak icin Effect'ten turetip key, title, parameters ve apply() verin, sonra registry.py'deki
listeye ekleyin. Panelde tik kutusu, ROS parametresi ve ayar dosyasi destegi kendiliginden gelir.
"""
from dataclasses import dataclass, field, replace

import numpy as np

from ..parameters import Group, Parameter


@dataclass
class World:
    """Bozucularin bakabildigi gercek durum (Gazebo'dan gelir, hatasizdir)"""
    roll: float = 0.0
    pitch: float = 0.0
    yaw: float = 0.0
    height: float = 0.18                      # m, base_link'in sudan yuksekligi
    rates: np.ndarray = field(default_factory=lambda: np.zeros(3))       # rad/s, govde ekseninde
    propeller: float = 0.0                    # rad/s, en hizli pervane
    sun: np.ndarray = field(default_factory=lambda: np.array([0.0, 0.0, 1.0]))   # gunese dogru birim vektor
    scan: object = None                       # son bozulmamis LidarSample (kamera sisi icin uzaklik)
    # Takili olduklari yer ve tam gaz devri secilen tekneden gelir (sim_control.world.RobotBuilder.sensors)
    lidar: np.ndarray = field(default_factory=lambda: np.array([0.014, -0.009, 0.312]))    # m, base_link'e gore
    camera: np.ndarray = field(default_factory=lambda: np.array([0.13, -0.009, 0.249]))
    full_speed: float = 586.0                 # rad/s, tam gazda pervane hizi

    def down(self, x, y, z):
        """Govde eksenindeki bir yonun dunyada asagi bileseni"""
        sr, cr, sp, cp = np.sin(self.roll), np.cos(self.roll), np.sin(self.pitch), np.cos(self.pitch)
        return sp * x - cp * sr * y - cp * cr * z

    def above(self, mount):
        """Teknedeki bir noktanin sudan yuksekligi, m"""
        return self.height - self.down(*mount)

    def to_body(self, v):
        """Dunya eksenindeki vektoru govde eksenine cevirir"""
        sr, cr, sp, cp = np.sin(self.roll), np.cos(self.roll), np.sin(self.pitch), np.cos(self.pitch)
        sy, cy = np.sin(self.yaw), np.cos(self.yaw)
        rot = np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                        [-sp, cp * sr, cp * cr]])
        return rot.T @ v


@dataclass
class Sample:
    """Bir sensorun tek olcumu. Bozucular alanlarini yerinde degistirir"""
    dt: float = 0.1                           # s, ayni sensorun onceki olcumunden bu yana
    lost: bool = False                        # hic yayinlanmayacak
    delay: float = 0.0                        # s, gec yayinlanacak


class Effect:
    key = ''
    title = ''
    hint = ''
    parameters = ()                           # Parameter listesi; anahtarlar kisadir ('sigma')

    def __init__(self, values, rng):
        self._values, self.rng = values, rng

    @property
    def enabled(self):
        return self._values[self.key + '.enabled']

    def __getitem__(self, name):
        return self._values[f'{self.key}.{name}']

    def apply(self, sample, world):
        raise NotImplementedError

    @classmethod
    def group(cls):
        """Paneldeki tik kutusu ve ayarlari"""
        return Group(cls.title, tuple(replace(p, key=f'{cls.key}.{p.key}') for p in cls.parameters),
                     cls.key + '.enabled', False, cls.hint)


class Wander:
    """Yavas degisen hata (Gauss-Markov sureci): etkin degeri sigma, hafizasi tau saniye"""

    def __init__(self, rng, size):
        self.rng, self.value, self.size = rng, None, size

    def step(self, dt, sigma, tau):
        if self.value is None:                # birim genlikte tutulur; sigma sonradan degisebilir
            self.value = self.rng.normal(size=self.size)
        keep = np.exp(-dt / max(tau, 1e-3))
        self.value = keep * self.value + np.sqrt(1.0 - keep ** 2) * self.rng.normal(size=self.size)
        return sigma * self.value


class Episode:
    """Arada bir baslayan olay: dakikada ortalama `rate` kez, ortalama `duration` saniye surer"""

    def __init__(self, rng):
        self.rng, self.left = rng, 0.0

    def step(self, dt, rate, duration):
        """(suruyor mu, yeni mi basladi)"""
        self.left -= dt
        started = self.left <= 0.0 and self.rng.random() < 1.0 - np.exp(-rate / 60.0 * dt)
        if started:
            self.left = self.rng.exponential(duration)
        return self.left > 0.0, started


def link(sensor, latency, title='Bağlantı'):
    """Her sensor icin ayri baglanti hatasi sinifi: gecikme, oynama, kayip"""
    class Link(Effect):
        key = f'{sensor}.link'
        hint = 'Verinin geç gelmesi ya da hiç gelmemesi'
        parameters = (
            Parameter('latency', 'Gecikme', latency, 0, 1000, 5, 'ms'),
            Parameter('jitter', 'Gecikme oynaması', 0.2 * latency, 0, 500, 5, 'ms'),
            Parameter('loss', 'Kayıp', 1.0, 0, 100, 0.5, '%'),
        )

        def apply(self, sample, world):
            sample.lost = sample.lost or self.rng.random() < 0.01 * self['loss']
            sample.delay += 1e-3 * max(0.0, self.rng.normal(self['latency'], self['jitter']))

    Link.title = title
    return Link
