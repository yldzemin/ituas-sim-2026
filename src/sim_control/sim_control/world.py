"""Secilen ortami, parkuru, tekneyi ve sensorleri Gazebo'nun okudugu dosyalara cevirir.

Yeni bir ortam eklemek icin Environment'tan turetip ENVIRONMENTS'a, panelde gorunmesi icin de catalog.py'deki
'world.environment' seceneklerine ekleyin.
"""
import math
import os
import xml.etree.ElementTree as ET
from dataclasses import dataclass

import yaml

from .course import COURSES, ITU
from .geometry import gps
from .sdf import Pose, xml


@dataclass(frozen=True)
class Boat:
    """ship.urdf'in olceklenmis hali. Sifir birakilan degerler URDF'teki gibi kalir"""
    height: float                             # m, suya birakilirken base_link yuksekligi
    scale: float = 1.0
    mass: float = 0.0                         # kg, toplam
    propeller: float = 0.0                    # m, cap
    thrust: float = 0.0                       # N, motor basina sinir


BOATS = {
    'ship': Boat(0.20),
    # 2025 reposundaki models/boat. Oradaki atalet (izz 1.5 kg m2) govde boyuna uymadigi icin olceklenerek bulunur
    'boat_2025': Boat(0.52, scale=2.0, mass=99.2, propeller=0.11, thrust=100.0),
}


class Environment:
    """Bos su: her yone uzanir, dibi duzdur. Butun ortamlarda x dogu, y kuzeydir"""
    origin = None                             # dunya orijininin enlem ve boylami; None: parkurun yarisildigi yer
    course = Pose(10.0, 0.0, 0.0)             # TEKNOFEST parkurunun yeri; acik suda 2025 dunyasiyla ayni

    def __init__(self, folder):
        self.folder = folder

    def build(self, world, config):
        """world: WorldBuilder"""


class Pond(Environment):
    """ITU goleti. TEKNOFEST parkuru ancak goletin uzun ekseni boyunca sigdigi icin 120 derece donuktur"""

    def __init__(self, folder):
        super().__init__(folder)
        with open(os.path.join(folder, 'models', 'itu_golet', 'golet.yaml')) as f:
            self.info = yaml.safe_load(f)
        self.origin = (self.info['latitude'], self.info['longitude'])
        self.course = Pose(*self.info['course_pose'])

    def build(self, world, config):
        with open(os.path.join(self.folder, 'models', 'itu_golet', 'model.sdf')) as f:
            model = ET.parse(f).getroot().find('model')
        for tag in ('uri', 'albedo_map'):
            for e in model.iter(tag):
                e.text = 'model://itu_golet/' + e.text
        link = model.find('link')
        if not config['world.trees']:
            for v in link.findall('visual'):
                if v.get('name') not in ('arazi', 'cevre'):
                    link.remove(v)
        world.add(model)
        # Su yalnizca golet cukurunda gorunsun; dip gorseli araziden gelir
        x0, x1, y0, y1 = self.info['water_box']
        world.limit_water(f'{(x0 + x1) / 2:g} {(y0 + y1) / 2:g} {(x1 - x0) / 2:g} {(y1 - y0) / 2:g}')
        world.hide_bottom()


ENVIRONMENTS = {'acik_su': Environment, 'golet': Pond}


def course_of(config, folder, environment=None):
    """Ayarlarda secili parkur, yoksa None. folder: sim_files/worlds"""
    kind = next((kind for key, kind in COURSES.items() if config[key]), None)
    return kind and kind(folder, config, environment or ENVIRONMENTS[config['world.environment']](folder))


class WorldBuilder:
    """Temel world dosyasini ayarlara gore tamamlar"""

    def __init__(self, config, base):
        """base: ornegin worlds/itu_golet.sdf. Yanindaki maps/ ve models/ klasorleri kullanilir"""
        self.config, self.base = config, base
        self.folder = os.path.dirname(os.path.abspath(base))
        self.root = ET.parse(base).getroot()
        self.world = self.root.find('world')
        if self.world is None:
            raise ValueError(f'{base} içinde <world> yok')
        self.warnings = []
        self.environment = ENVIRONMENTS[config['world.environment']](self.folder)
        self.course = course_of(config, self.folder, self.environment)
        self.origin = self.environment.origin or (self.course.origin if self.course else ITU)
        self._assemble()

    @property
    def start(self):
        """Teknenin baslangic yeri"""
        c = self.config
        if c['world.start_custom']:
            return Pose(c['world.start_x'], c['world.start_y'], math.radians(c['world.start_yaw']))
        return self.course.start if self.course else Pose()

    def points(self):
        """Parkurun GPS noktalari, gidis sirasiyla. Yarismada takimlara baslamadan verilir"""
        out = {}
        for name, p in (self.course.points if self.course else {}).items():
            lat, lon = gps(self.origin, p.x, p.y)
            out[name] = {'enlem': round(lat, 7), 'boylam': round(lon, 7), 'x': round(p.x, 2), 'y': round(p.y, 2)}
        return out

    def sun(self):
        """Gunese dogru birim vektor"""
        up, side = math.radians(self.config['world.sun_elevation']), math.radians(self.config['world.sun_azimuth'])
        return math.cos(up) * math.cos(side), math.cos(up) * math.sin(side), math.sin(up)

    # ------------------------------------------------------------ ortamlarin kullandigi islemler
    def add(self, element):
        self.world.append(element)

    def place(self, name, file, pose, height):
        """URDF ya da SDF dosyasindaki modeli dunyaya koyar"""
        self.add(xml(f'''<include><uri>file://{file}</uri><name>{name}</name>
          <pose>{pose.text(height)}</pose></include>'''))

    def limit_water(self, bounds):
        """Su bu dikdortgenin disinda cizilmez: merkez x y, yari boylar"""
        if self.water is not None:
            ET.SubElement(self.water, 'bounds').text = bounds

    def hide_bottom(self):
        bottom = self.world.find("model[@name='lake_bottom']/link")
        if bottom is not None and bottom.find('visual') is not None:
            bottom.remove(bottom.find('visual'))

    # ------------------------------------------------------------
    def _assemble(self):
        self.water = self.world.find("plugin[@name='ituas::WaterWorld']")
        if self.water is None:
            self.warnings.append(f'{self.base} içinde ituas::WaterWorld eklentisi yok: su ayarları uygulanamadı')
        else:
            for e in self.water.findall('param') + self.water.findall('bounds'):
                self.water.remove(e)
            for key, value in self.config.of('physics').items():
                ET.SubElement(self.water, 'param', name=key).text = f'{float(value):g}'
        bottom = self.world.find("model[@name='lake_bottom']/pose")
        if bottom is not None:
            bottom.text = f"0 0 {self.config['water.level'] - self.config['water.depth']:g} 0 0 0"

        pace = self.world.find('physics/real_time_factor')
        if pace is not None:
            pace.text = f"{self.config['world.speed']:g}"
        light = self.world.find("light[@name='sun']/direction")
        if light is not None:
            light.text = ' '.join(f'{-s:.5f}' for s in self.sun())

        self.environment.build(self, self.config)
        if self.course:
            self.course.build(self)
        for kind in ('imu', 'navsat'):
            if self.world.find(f"plugin[@filename='gz-sim-{kind}-system']") is None:
                name = {'imu': 'Imu', 'navsat': 'NavSat'}[kind]
                self.add(ET.Element('plugin', filename=f'gz-sim-{kind}-system', name=f'gz::sim::systems::{name}'))
        if self.world.find('spherical_coordinates') is None:
            lat, lon = self.origin
            self.add(xml(f'''<spherical_coordinates><surface_model>EARTH_WGS84</surface_model>
              <world_frame_orientation>ENU</world_frame_orientation>
              <latitude_deg>{lat}</latitude_deg><longitude_deg>{lon}</longitude_deg>
              <elevation>0</elevation><heading_deg>0</heading_deg></spherical_coordinates>'''))

    def text(self):
        ET.indent(self.root)
        return '<?xml version="1.0"?>\n' + ET.tostring(self.root, encoding='unicode')


class RobotBuilder:
    """Secilen teknenin URDF'i; tiklenmeyen sensorler cikarilir"""
    SENSORS = {'gpu_lidar': 'world.lidar', 'camera': 'world.camera', 'depth_camera': 'world.depth',
               'imu': 'world.imu', 'navsat': 'world.gps'}

    def __init__(self, config, urdf):
        self.boat = BOATS[config['world.boat']]
        self.root = ET.parse(urdf).getroot()
        for holder in self.root.findall('gazebo'):
            for sensor in holder.findall('sensor'):
                key = self.SENSORS.get(sensor.get('type'))
                if key and not config[key]:
                    self.root.remove(holder)
        self._set_friction(config['world.friction'])
        if self.boat.scale != 1.0:
            self._resize(self.boat.scale)
        if self.boat.mass:
            self._reweigh(self.boat.mass, self.boat.scale)
        for name, value in (('diameter', self.boat.propeller), ('max_forward', self.boat.thrust),
                            ('max_reverse', self.boat.thrust)):
            for e in self.root.iter(name) if value else ():
                e.text = str(value)

    def _set_friction(self, value):
        """Verilmezse Gazebo 1.0 kabul eder ve tekne carptigi duvara tirmanir"""
        for link in self.root.findall('link'):
            name, shapes = link.get('name'), link.findall('collision')
            for i, shape in enumerate(shapes):
                # SDF cevirici surtunmeyi yalnizca adi '<link>_collision' ile baslayan sekillere verir
                shape.set('name', f"{name}_collision_{shape.get('name') or i}")
            if shapes:
                self.root.append(xml(f'<gazebo reference="{name}"><mu1>{value:g}</mu1><mu2>{value:g}</mu2></gazebo>'))

    def _resize(self, scale):
        def times(e, name):
            if e.get(name):
                e.set(name, ' '.join(f'{scale * float(v):g}' for v in e.get(name).split()))
        for tag, names in (('origin', ['xyz']), ('mesh', ['scale']), ('box', ['size']),
                           ('cylinder', ['radius', 'length']), ('sphere', ['radius'])):
            for e in self.root.iter(tag):
                for name in names:
                    times(e, name)
        for hull in list(self.root.iter('plugin')):
            if hull.find('hull') is not None:
                ET.SubElement(hull, 'hull_scale').text = str(scale)

    def _reweigh(self, total, scale):
        """Butun ek kutle govdeye gider; atalet kutle ve boyun karesiyle olceklenir"""
        masses = {link.get('name'): float(link.find('inertial/mass').get('value'))
                  for link in self.root.findall('link') if link.find('inertial') is not None}
        base = self.root.find("link[@name='base_link']/inertial")
        mass = total - sum(m for name, m in masses.items() if name != 'base_link')
        for name, value in base.find('inertia').attrib.items():
            base.find('inertia').set(name, f"{float(value) * mass / masses['base_link'] * scale ** 2:g}")
        base.find('mass').set('value', f'{mass:g}')

    def sensors(self):
        """Sensor dugumunun tekneden bilmesi gerekenler (ROS parametreleri)"""
        def mount(joint):
            return [float(v) for v in self.root.find(f"joint[@name='{joint}']/origin").get('xyz').split()]
        found = {'mount.lidar': mount('lidar_joint'), 'mount.camera': mount('camera_joint')}
        motor = {e.tag: e.text for e in next(self.root.iter('thruster'))}
        # T = kt rho n^2 D^4
        turns = math.sqrt(float(motor['max_forward']) / (1000 * float(motor['thrust_coefficient']) * float(motor['diameter']) ** 4))
        found['full_speed'] = 2 * math.pi * turns
        lidar = next((s.find('lidar') for s in self.root.iter('sensor') if s.get('type') == 'gpu_lidar'), None)
        if lidar is not None:
            found['lidar_field'] = [float(lidar.find(p).text) for p in (
                'range/min', 'range/max', 'scan/horizontal/min_angle', 'scan/horizontal/max_angle',
                'scan/vertical/min_angle', 'scan/vertical/max_angle')]
        return found

    def text(self):
        return '<?xml version="1.0"?>\n' + ET.tostring(self.root, encoding='unicode')
