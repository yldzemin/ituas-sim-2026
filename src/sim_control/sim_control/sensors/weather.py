"""Hava: sis ve yagmur. Lidar ve kamera ayni fiziksel sonumden etkilenir.

Sis: Koschmieder yasasi, sonum = 3.912 / gorus mesafesi.
Yagmur: sonum = 0.01 R^0.6 (1/m), lidar mesafe hatasi 0.02 r (1 - e^-R)^2; R: mm/saat
(Goodin ve ark. 2019, "Predicting the Influence of Rain on LIDAR in ADAS").
"""
import numpy as np

from ..parameters import Group, Parameter
from .effect import Effect

GROUPS = (
    Group('Sis', (Parameter('weather.fog.visibility', 'Görüş mesafesi', 100.0, 5, 2000, 5, 'm'),),
          'weather.fog.enabled', False, 'Lidar menzilini kısaltır, kamerada uzağı soldurur'),
    Group('Yağmur', (Parameter('weather.rain.rate', 'Şiddet', 10.0, 0, 100, 1, 'mm/saat',
                               'Hafif 2, orta 8, sağanak 50'),),
          'weather.rain.enabled', False, 'Lidarda sahte noktalar, kamerada çizgiler'),
)


class WeatherEffect(Effect):
    """Kendi tiki yoktur: sis ya da yagmur aciksa calisir"""

    @property
    def rain(self):
        return self._values['weather.rain.rate'] if self._values['weather.rain.enabled'] else 0.0

    @property
    def extinction(self):
        fog = 3.912 / self._values['weather.fog.visibility'] if self._values['weather.fog.enabled'] else 0.0
        return fog + 0.01 * self.rain ** 0.6

    @property
    def enabled(self):
        return self.extinction > 0.0


class LidarWeather(WeatherEffect):
    WEAK_TARGET = 0.3          # algilanabilen en zayif yansitma / siradan cismin yansitmasi (tam menzilde)

    def apply(self, sample, world):
        r, k = sample.ranges, self.extinction
        with np.errstate(over='ignore', invalid='ignore'):
            seen = np.exp(-2.0 * k * r) >= self.WEAK_TARGET * (r / sample.high) ** 2
            spread = 0.02 * r * (1.0 - np.exp(-self.rain)) ** 2 if self.rain else np.zeros_like(r)
        r = np.where(seen, r, np.inf)
        ok = np.isfinite(r)
        r[ok] += spread[ok] * self.rng.normal(size=ok.sum())
        false = self.rng.random(r.shape) < 1.0 - np.exp(-0.4 * k)         # damladan erken donen isin
        near = sample.low + self.rng.exponential(2.0, r.shape)
        sample.ranges = np.where(false & (near < r), near, r)
