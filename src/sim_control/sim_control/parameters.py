"""Ayarlarin yapi taslari: Parameter (tek deger), Group (tiklenebilir kutu), Section (paneldeki sekme)."""
import math
from dataclasses import dataclass

TRUE = ('true', '1', 'evet', 'acik', 'on', 'yes')
FALSE = ('false', '0', 'hayir', 'kapali', 'off', 'no')


@dataclass(frozen=True)
class Parameter:
    key: str
    label: str
    default: object               # bool, int, float ya da str; turu ayarin turunu belirler
    low: float = 0.0
    high: float = 1.0
    step: float = 0.01
    unit: str = ''
    hint: str = ''
    choices: tuple = ()           # metin ayarlarinda: ((deger, etiket), ...)

    def parse(self, value):
        """Metin ya da sayiyi ayarin turune cevirir; gecersizse anlasilir bir ValueError verir"""
        if isinstance(self.default, bool):
            text = str(value).strip().lower()
            if text in TRUE:
                return True
            if text in FALSE:
                return False
            raise ValueError(f'{self.key} true ya da false olmalı (verilen: {value!r})')
        if isinstance(self.default, str):
            text = str(value).strip()
            if self.choices and text not in dict(self.choices):
                raise ValueError(f'{self.key} şunlardan biri olmalı: {", ".join(dict(self.choices))} '
                                 f'(verilen: {text!r})')
            return text
        try:
            number = float(value)
        except (TypeError, ValueError):
            raise ValueError(f'{self.key} sayı olmalı (verilen: {value!r})') from None
        if not math.isfinite(number) or not self.low <= number <= self.high:
            raise ValueError(f'{self.key} {self.low:g} ile {self.high:g} arasında olmalı (verilen: {value})')
        return int(round(number)) if isinstance(self.default, int) else number


@dataclass(frozen=True)
class Group:
    """Basliginda tik kutusu olan ayar grubu. switch: tik kutusunun anahtari ('' ise tik yoktur)"""
    title: str
    parameters: tuple = ()
    switch: str = ''
    enabled: bool = True          # tikin baslangic degeri
    hint: str = ''

    def all(self):
        head = (Parameter(self.switch, self.title, self.enabled, hint=self.hint),) if self.switch else ()
        return head + self.parameters


@dataclass(frozen=True)
class Section:
    title: str
    groups: tuple
    target: str                   # 'world': yeniden baslatinca gecerli; 'physics', 'sensors': aninda
    hint: str = ''
    single: bool = False          # ayni anda yalnizca bir grubun tiki acik olabilir


class Catalog:
    """Butun ayarlar; anahtarla erisilir: catalog['waves.height']"""

    def __init__(self, sections):
        self.sections = tuple(sections)
        self._parameters, self._target, self._rivals = {}, {}, {}
        for section in self.sections:
            ticks = [g.switch for g in section.groups] if section.single else ()
            self._rivals.update({key: [k for k in ticks if k != key] for key in ticks})
            for group in section.groups:
                for p in group.all():
                    if p.key in self._parameters:
                        raise ValueError(f'ayar iki kez tanımlanmış: {p.key}')
                    self._parameters[p.key] = p
                    self._target[p.key] = section.target

    def __getitem__(self, key):
        try:
            return self._parameters[key]
        except KeyError:
            raise KeyError(f'bilinmeyen ayar: {key}') from None

    def __contains__(self, key):
        return key in self._parameters

    def __iter__(self):
        return iter(self._parameters.values())

    def target(self, key):
        self[key]
        return self._target[key]

    def rivals(self, key):
        """key tiklenince tiki kalkacak ayarlar"""
        return self._rivals.get(key, ())

    def keys(self, target=None):
        return [k for k, t in self._target.items() if target in (None, t)]

    def defaults(self):
        return {p.key: p.default for p in self}
