"""Bir simulasyonun ayar takimi: dogrulama, dosyaya kaydetme, hazir ayarlar"""
import os

import yaml

from .catalog import CATALOG


def preset_folder():
    source = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'presets')
    if os.path.isdir(source):                 # kaynak klasorunden calisirken
        return source
    from ament_index_python.packages import get_package_share_directory
    return os.path.join(get_package_share_directory('sim_control'), 'presets')


def read(path):
    """Ayar dosyasinin icerigi; bozuksa anlasilir bir ValueError verir"""
    try:
        with open(path, encoding='utf-8') as f:
            data = yaml.safe_load(f) or {}
    except (OSError, UnicodeDecodeError, yaml.YAMLError) as e:
        raise ValueError(f'{path} okunamadı: {e}') from None
    if not isinstance(data, dict) or not isinstance(data.get('ayarlar') or {}, dict):
        raise ValueError(f'{path}: "ayarlar:" altında anahtar: değer satırları bekleniyordu')
    return data


def presets():
    """{ad: aciklama}"""
    out = {}
    for name in sorted(os.listdir(preset_folder())):
        if name.endswith('.yaml'):
            try:
                out[name[:-5]] = read(os.path.join(preset_folder(), name)).get('aciklama') or ''
            except ValueError as e:           # bozuk bir dosya paneli acilamaz hale getirmesin
                out[name[:-5]] = str(e)
    return out


# Tekneye ve bilgisayara ait ayarlar: panelde hazir ayar secilince oldugu gibi kalir
OWN = ('world.window', 'world.trees', 'world.boat', 'world.friction', 'payload.', 'motor.')


class SimulationConfig:
    def __init__(self, values=None):
        self.values = CATALOG.defaults()
        self.update(values or {})

    def __getitem__(self, key):
        return self.values[key]

    def __setitem__(self, key, value):
        if key not in CATALOG:
            raise ValueError(f'bilinmeyen ayar: {key}')
        self.values[key] = CATALOG[key].parse(value)

    def update(self, values):
        for key, value in values.items():
            self[key] = value

    def update_from_text(self, text):
        """'waves.height=0.3 wind.speed=5' bicimindeki metni uygular"""
        for item in text.replace(',', ' ').split():
            key, sep, value = item.partition('=')
            if not sep:
                raise ValueError(f'ayar=değer bekleniyordu, verilen: {item!r}')
            self[key] = value

    def of(self, target):
        """Yalnizca 'world', 'physics' ya da 'sensors' ayarlari"""
        return {k: self.values[k] for k in CATALOG.keys(target)}

    def changed(self):
        """Varsayilandan farkli olanlar"""
        return {p.key: self.values[p.key] for p in CATALOG if self.values[p.key] != p.default}

    @classmethod
    def load(cls, name):
        """Dosya yolu ya da hazir ayar adi. Dosyada olmayan ayarlar varsayilan kalir"""
        path = name if os.path.sep in name or name.endswith(('.yaml', '.yml')) \
            else os.path.join(preset_folder(), name + '.yaml')
        if not os.path.isfile(path):
            raise ValueError(f'ayar dosyası bulunamadı: {path}. Hazır ayarlar: {", ".join(presets())}')
        data = read(path)
        try:
            return cls(data.get('ayarlar') or {})
        except ValueError as e:
            raise ValueError(f'{path}: {e}') from None

    def with_preset(self, name):
        """Hazir ayarli yeni takim; tekneye ve bilgisayara ait ayarlar, hazir ayar degistirmiyorsa korunur"""
        new = type(self).load(name)
        for key, value in self.values.items():
            own = key.startswith(OWN) or key.endswith('_scale')
            if own and new[key] == CATALOG[key].default:
                new[key] = value
        return new

    def save(self, path, note=''):
        os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
        with open(path, 'w', encoding='utf-8') as f:
            yaml.safe_dump({'aciklama': note, 'ayarlar': self.changed()}, f, allow_unicode=True, sort_keys=False)
