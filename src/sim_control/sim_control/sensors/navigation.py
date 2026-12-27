"""IMU, GPS ve konum (odometri) bozuculari"""
from dataclasses import dataclass, field

import numpy as np

from ..parameters import Parameter as P
from .effect import Effect, Episode, Sample, Wander, link


def zeros():
    return np.zeros(3)


@dataclass
class ImuSample(Sample):
    gyro: np.ndarray = field(default_factory=zeros)          # rad/s
    accel: np.ndarray = field(default_factory=zeros)         # m/s^2
    turn: np.ndarray = field(default_factory=zeros)          # rad, yonelime eklenecek hata (yalpa, yunuslama, sapma)
    # Mesajin kovaryansi: acik bozucularin etkin degerlerinin karesi. Bozucu yoksa sifir
    gyro_variance: np.ndarray = field(default_factory=zeros)
    accel_variance: np.ndarray = field(default_factory=zeros)
    turn_variance: np.ndarray = field(default_factory=zeros)


@dataclass
class GpsSample(Sample):
    offset: np.ndarray = field(default_factory=zeros)        # m, dogu kuzey yukari
    fix: bool = True
    variance: float = 0.0                                    # m^2, yatay


@dataclass
class OdomSample(Sample):
    offset: np.ndarray = field(default_factory=zeros)        # m
    heading: float = 0.0                                     # rad
    velocity: np.ndarray = field(default_factory=zeros)      # m/s
    variance: float = 0.0                                    # m^2, her eksende
    heading_variance: float = 0.0                            # rad^2
    velocity_variance: float = 0.0                           # (m/s)^2


class InertialNoise(Effect):
    key = 'imu.noise'
    title = 'IMU ölçüm gürültüsü'
    parameters = (
        P('gyro', 'Jiroskop', 0.1, 0, 5, 0.01, '°/s'),
        P('accel', 'İvmeölçer', 0.03, 0, 2, 0.01, 'm/s²'),
        P('attitude', 'Yalpa ve yunuslama', 0.3, 0, 10, 0.1, '°'),
    )

    def apply(self, sample, world):
        sample.gyro = sample.gyro + np.radians(self['gyro']) * self.rng.normal(size=3)
        sample.accel = sample.accel + self['accel'] * self.rng.normal(size=3)
        sample.turn = sample.turn + np.radians(self['attitude']) * self.rng.normal(size=3) * [1, 1, 0]
        sample.gyro_variance = sample.gyro_variance + np.radians(self['gyro']) ** 2
        sample.accel_variance = sample.accel_variance + self['accel'] ** 2
        sample.turn_variance = sample.turn_variance + np.radians(self['attitude']) ** 2 * np.array([1, 1, 0])


class InertialBias(Effect):
    key = 'imu.bias'
    title = 'IMU sıfır kayması'
    hint = 'Dururken bile sıfırdan farklı ve zamanla yavaşça değişen okuma'
    parameters = (
        P('gyro', 'Jiroskop', 0.3, 0, 10, 0.05, '°/s'),
        P('accel', 'İvmeölçer', 0.05, 0, 2, 0.01, 'm/s²'),
        P('time', 'Değişme süresi', 300.0, 5, 3600, 5, 's'),
    )

    def __init__(self, values, rng):
        super().__init__(values, rng)
        self.gyro, self.accel = Wander(rng, 3), Wander(rng, 3)

    def apply(self, sample, world):
        sample.gyro = sample.gyro + self.gyro.step(sample.dt, np.radians(self['gyro']), self['time'])
        sample.accel = sample.accel + self.accel.step(sample.dt, self['accel'], self['time'])
        sample.gyro_variance = sample.gyro_variance + np.radians(self['gyro']) ** 2
        sample.accel_variance = sample.accel_variance + self['accel'] ** 2


class Compass(Effect):
    key = 'imu.compass'
    title = 'Pusula hatası'
    hint = 'Yönelim (heading) sapması'
    parameters = (
        P('offset', 'Sabit sapma', 3.0, -180, 180, 0.5, '°', 'Kalibrasyon hatası'),
        P('wander', 'Yavaş gezinme', 2.0, 0, 45, 0.5, '°'),
        P('motor', 'Motor akımının etkisi', 6.0, 0, 90, 0.5, '°', 'Tam gazda; motor kabloları pusulayı saptırır'),
    )
    def __init__(self, values, rng):
        super().__init__(values, rng)
        self.drift = Wander(rng, 1)

    def apply(self, sample, world):
        load = min(1.0, (world.propeller / world.full_speed) ** 2)         # akim itkiyle, itki hizin karesiyle artar
        error = self['offset'] + self.drift.step(sample.dt, self['wander'], 60.0)[0] + self['motor'] * load
        sample.turn = sample.turn + [0.0, 0.0, np.radians(error)]
        size = np.radians([self['offset'], self['wander'], self['motor'] * load])
        sample.turn_variance = sample.turn_variance + [0.0, 0.0, (size ** 2).sum()]


class Vibration(Effect):
    key = 'imu.vibration'
    title = 'Motor titreşimi'
    hint = 'Pervane hızıyla artar; motorlar dururken yoktur'
    parameters = (
        P('accel', 'İvmeölçerde', 2.0, 0, 30, 0.1, 'm/s²', 'Tam gazda genlik'),
        P('gyro', 'Jiroskopta', 1.5, 0, 50, 0.1, '°/s', 'Tam gazda genlik'),
    )

    def __init__(self, values, rng):
        super().__init__(values, rng)
        self.phase = rng.random(6) * 2.0 * np.pi

    def apply(self, sample, world):
        # Sensor motor frekansindan yavas ornekledigi icin gercekte oldugu gibi duzensiz gorunur
        self.phase = (self.phase + world.propeller * sample.dt * np.array([1, 1.003, 0.997, 1, 1.002, 2])) % (2 * np.pi)
        size = min(1.0, (world.propeller / world.full_speed) ** 2)
        wave = size * np.sin(self.phase)
        sample.accel = sample.accel + self['accel'] * wave[:3] * [0.6, 1.0, 1.0]
        sample.gyro = sample.gyro + np.radians(self['gyro']) * wave[3:]
        sample.accel_variance = sample.accel_variance + 0.5 * (self['accel'] * size * np.array([0.6, 1.0, 1.0])) ** 2
        sample.gyro_variance = sample.gyro_variance + 0.5 * (np.radians(self['gyro']) * size) ** 2


class PositionNoise(Effect):
    key = 'gps.noise'
    title = 'GPS gürültüsü'
    parameters = (P('sigma', 'Yatay hata', 0.3, 0, 10, 0.05, 'm', 'Ölçümden ölçüme; düşeyde 1,7 katı'),)

    def apply(self, sample, world):
        sample.offset = sample.offset + self['sigma'] * self.rng.normal(size=3) * [1, 1, 1.7]
        sample.variance += self['sigma'] ** 2


class PositionWander(Effect):
    key = 'gps.wander'
    title = 'GPS kayması'
    hint = 'Uydu ve atmosfer kaynaklı, dakikalar içinde yavaşça gezinen hata'
    parameters = (
        P('sigma', 'Yatay hata', 1.2, 0, 20, 0.1, 'm', 'Sıradan alıcıda 1-2 m, RTK\'da 0,02 m'),
        P('time', 'Değişme süresi', 90.0, 5, 1800, 5, 's'),
    )

    def __init__(self, values, rng):
        super().__init__(values, rng)
        self.drift = Wander(rng, 3)

    def apply(self, sample, world):
        sample.offset = sample.offset + self.drift.step(sample.dt, self['sigma'], self['time']) * [1, 1, 1.7]
        sample.variance += self['sigma'] ** 2


class Multipath(Effect):
    key = 'gps.jump'
    title = 'GPS sıçraması'
    hint = 'Sinyal bina ve ağaçlardan yansıyınca konum bir süre başka yerde görünür'
    parameters = (
        P('rate', 'Sıklık', 1.0, 0, 30, 0.5, '/dakika'),
        P('size', 'Büyüklük', 5.0, 0, 50, 0.5, 'm'),
        P('duration', 'Ortalama süre', 4.0, 0.2, 60, 0.5, 's'),
    )

    def __init__(self, values, rng):
        super().__init__(values, rng)
        self.episode, self.shift = Episode(rng), np.zeros(3)

    def apply(self, sample, world):
        active, started = self.episode.step(sample.dt, self['rate'], self['duration'])
        if started:
            self.shift = self.rng.normal(size=3)
        if active:
            sample.offset = sample.offset + self['size'] * self.shift


class Outage(Effect):
    key = 'gps.outage'
    title = 'GPS kesintisi'
    hint = 'Alıcı bir süre konum bulamaz (status = -1, konum NaN)'
    parameters = (
        P('rate', 'Sıklık', 0.5, 0, 30, 0.5, '/dakika'),
        P('duration', 'Ortalama süre', 5.0, 0.2, 120, 0.5, 's'),
    )

    def __init__(self, values, rng):
        super().__init__(values, rng)
        self.episode = Episode(rng)

    def apply(self, sample, world):
        if self.episode.step(sample.dt, self['rate'], self['duration'])[0]:
            sample.fix = False


class OdomNoise(Effect):
    key = 'odom.noise'
    title = 'Konum gürültüsü'
    hint = '/odom normalde kusursuzdur; gerçek konum kestirimi gibi olsun istiyorsanız açın'
    parameters = (
        P('position', 'Konum', 0.03, 0, 2, 0.01, 'm'),
        P('heading', 'Yönelim', 0.5, 0, 20, 0.1, '°'),
        P('velocity', 'Hız', 0.03, 0, 1, 0.01, 'm/s'),
    )

    def apply(self, sample, world):
        sample.offset = sample.offset + self['position'] * self.rng.normal(size=3)
        sample.heading += np.radians(self['heading']) * self.rng.normal()
        sample.velocity = sample.velocity + self['velocity'] * self.rng.normal(size=3)
        sample.variance += self['position'] ** 2
        sample.heading_variance += np.radians(self['heading']) ** 2
        sample.velocity_variance += self['velocity'] ** 2


class OdomDrift(Effect):
    key = 'odom.drift'
    title = 'Konum kayması'
    parameters = (
        P('position', 'Konum', 0.5, 0, 10, 0.05, 'm'),
        P('heading', 'Yönelim', 2.0, 0, 45, 0.5, '°'),
        P('time', 'Değişme süresi', 60.0, 1, 1800, 5, 's'),
    )

    def __init__(self, values, rng):
        super().__init__(values, rng)
        self.drift = Wander(rng, 4)

    def apply(self, sample, world):
        d = self.drift.step(sample.dt, 1.0, self['time'])
        sample.offset = sample.offset + self['position'] * d[:3]
        sample.heading += np.radians(self['heading']) * d[3]
        sample.variance += self['position'] ** 2
        sample.heading_variance += np.radians(self['heading']) ** 2


IMU_EFFECTS = (InertialNoise, InertialBias, Compass, Vibration, link('imu', 5.0, 'IMU bağlantısı'))
GPS_EFFECTS = (PositionWander, PositionNoise, Multipath, Outage, link('gps', 120.0, 'GPS bağlantısı'))
ODOM_EFFECTS = (OdomDrift, OdomNoise, link('odom', 50.0, 'Konum bağlantısı'))
