"""Yarisma parkurlari: samandiralar, iskele, havuz duvarlari, AR etiketleri ve engel tekne.

Yerler sim_files/worlds/maps altindaki YAML dosyalarindadir; yarismanin yeni cizimi cikinca yalnizca onlar degisir.
Yeni parkur: Course'tan turetip COURSES'e, paneldeki basligi icin catalog.py'deki parkur bolumune ekleyin.
"""
import math
import os
import random
import xml.etree.ElementTree as ET

import yaml

from .sdf import Pose, box, material, picture, screen, xml

GRAVITY = 9.8
WATER_DENSITY = 998.6                         # kg/m3, 18 C tatli su
ITU = (41.101948, 29.031219)                  # goletin enlem ve boylami

RED, YELLOW, BLACK = screen(155, 36, 35), screen(249, 168, 0), screen(14, 14, 16)        # RAL 3001, 1003, 9005
GREEN, WHITE, GRAY = screen(56, 255, 20), screen(230, 230, 230), screen(115, 117, 122)
LEAF = screen(40, 140, 50)                    # ICMTC'nin cizimlerindeki yesil


# ---------------------------------------------------------------- samandiralar
class Buoy:
    """Donel simetrik, zincirle bagli samandira. Alt siniflar sekli verir; z = 0 cizimdeki su cizgisidir"""
    profile = ()                              # (z, yaricap), asagidan yukari; z = 0 noktasi da olmalidir
    mesh = ''                                 # govdenin OBJ dosyasi; bos: kure
    pole = None                               # govdenin ustundeki direk: (yaricap, alt, ust)
    solids = ()                               # carpisma: (z, yaricap, boy); boy 0 ise kure
    center, roll, spin = -0.08, 0.02, 0.012   # m agirlik merkezi; kg basina atalet, m2 (yalpa, kendi ekseni)
    chain = 10.0                              # N, zincirin sudaki agirligi

    def __init__(self, *bands):
        """bands: asagidan yukari renk kusaklari, (ust siniri, renk). Govde ilk kusagin rengindedir"""
        self.bands = bands

    @property
    def radius(self):
        return max(r for _, r in self.profile)

    def volume(self):
        """Su cizgisinin altinda kalan hacim"""
        p = [q for q in self.profile if q[0] <= 0.0]
        return sum(math.pi * (b[0] - a[0]) / 3 * (a[1] ** 2 + a[1] * b[1] + b[1] ** 2) for a, b in zip(p, p[1:]))

    def _looks(self):
        """(yukseklik, sekil, renk)"""
        body = f'<mesh><uri>model://samandira/meshes/{self.mesh}.obj</uri></mesh>' if self.mesh \
            else f'<sphere><radius>{self.profile[len(self.profile) // 2][1]}</radius></sphere>'
        yield 0.0, body, self.bands[0][1]
        radius, low, high = self.pole or (0.0, 0.0, 0.0)
        for top, color in self.bands:
            top = min(top, high)
            if top > low:
                yield (low + top) / 2, _rod(radius, top - low), color
                low = top

    def build(self, name, pose, floating, mass=0.0):
        """mass 0: cizimdeki su cizgisinde yuzecek kutle"""
        mass = mass or WATER_DENSITY * self.volume() - self.chain / GRAVITY
        solids = ''.join(f'<collision name="c{i}"><pose>0 0 {z} 0 0 0</pose><geometry>{_rod(r, long)}</geometry></collision>'
                         for i, (z, r, long) in enumerate(self.solids))
        looks = ''.join(f'<visual name="v{i}"><pose>0 0 {z:.3f} 0 0 0</pose><geometry>{shape}</geometry>'
                        f'{material(color, 0.3)}</visual>' for i, (z, shape, color) in enumerate(self._looks()))
        plugin = f'''<plugin filename="libItuasBuoy.so" name="ituas::Buoy"><link>link</link>
          <profile>{'  '.join(f'{z} {r}' for z, r in self.profile)}</profile>
          <chain_weight>{self.chain}</chain_weight></plugin>'''
        return xml(f'''<model name="{name}">{'' if floating else '<static>true</static>'}<pose>{pose.text()}</pose>
          <link name="link">
            <inertial><pose>0 0 {self.center} 0 0 0</pose><mass>{mass:.3f}</mass><inertia>
              <ixx>{self.roll * mass:.4f}</ixx><iyy>{self.roll * mass:.4f}</iyy><izz>{self.spin * mass:.4f}</izz>
              <ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia></inertial>{solids}{looks}
          </link>{plugin if floating else ''}</model>''')


def _rod(radius, length):
    if not length:
        return f'<sphere><radius>{radius}</radius></sphere>'
    return f'<cylinder><radius>{radius}</radius><length>{length:.3f}</length></cylinder>'


class TeknofestBuoy(Buoy):
    mesh = 'samandira'
    solids = ((0, 0.3, 0), (-0.29, 0.21, 0), (0.6, 0.04, 0.8))
    center, roll, spin, chain = -0.3, 0.075, 0.03, 30.0

    def __init__(self, profile, color):
        super().__init__((1.0, color))
        self.profile = profile


class NjordBuoy(Buoy):
    """El kitabi 10.2 ve 10.3: govde 40 x 40 cm, yarisi suda; ustunde 14 cm capinda 40 cm silindir"""
    mesh = 'njord'
    profile = ((-0.2, 0.02), (-0.17, 0.075), (-0.11, 0.135), (-0.04, 0.18), (0.0, 0.194), (0.03, 0.2), (0.09, 0.19),
               (0.14, 0.155), (0.18, 0.105), (0.2, 0.07), (0.6, 0.07))
    pole = 0.07, 0.2, 0.6
    solids = ((0, 0.2, 0), (0.4, 0.07, 0.4))


class PointBuoy(Buoy):
    """Hakemin ara noktalari gormesi icin konan kucuk samandira. Boyu ve rengi el kitabinda yok"""
    profile = ((-0.1, 0.01), (-0.08, 0.06), (-0.04, 0.092), (0.0, 0.1), (0.04, 0.092), (0.08, 0.06), (0.1, 0.01))
    solids = ((0, 0.1, 0),)
    center, roll, spin, chain = -0.03, 0.005, 0.004, 3.0


class IcmtcBuoy(Buoy):
    """Kurallar sekil 4: genis taban, ustunde sutun. Olcusu yazmaz; boylar sekildeki kapi genisligine oranlandi"""
    mesh = 'icmtc'
    profile = ((-0.2, 0.2), (0.0, 0.2), (0.05, 0.2), (0.06, 0.095), (0.8, 0.095), (0.81, 0.055), (0.9, 0.055))
    solids = ((-0.075, 0.2, 0.25), (0.48, 0.095, 0.84))
    center, roll, spin = -0.12, 0.06, 0.015


class IcmtcYellow(PointBuoy):
    """Kurallar sekil 5: kucuk sari samandira. Olcusu yazmaz, sekilden oranlandi"""
    profile = ((-0.15, 0.02), (-0.12, 0.09), (-0.06, 0.137), (0.0, 0.15), (0.06, 0.137), (0.12, 0.09), (0.15, 0.02))
    solids = ((0, 0.15, 0),)
    center, roll, spin = -0.045, 0.011, 0.009


# ---------------------------------------------------------------- parkurlar
class Course:
    """Parkurun YAML dosyasini Gazebo modellerine cevirir. Eksenler: x cizimin sagi, y yukarisi"""
    kinds = {}                                # YAML'daki samandira adi -> Buoy
    begin = 0.0, 0.0, 0.0                     # YAML'da "start" yoksa teknenin yeri: x, y, derece

    def __init__(self, folder, config, environment):
        self.config = config
        with open(os.path.join(folder, 'maps', self.file())) as f:
            self.data = yaml.safe_load(f)
        self.origin = tuple(self.data.get('origin', ITU))          # acik suda GPS'in gosterecegi yer
        self.pose = self.place(environment)
        self.start = self.pose * Pose.degrees(*self.data.get('start', self.begin))
        self.points = {name: self.pose * Pose(*at) for name, at in self.data.get('points', {}).items()}

    def file(self):
        raise NotImplementedError

    def place(self, environment):
        places = self.data['place']
        return Pose.degrees(*places.get(self.config['world.environment'], places['acik_su']))

    def buoys(self):
        """Butun samandiralar: (model adi, Buoy, yeri)"""
        for kind, places in self.data.get('buoys', {}).items():
            for i, at in enumerate(places, 1):
                yield f'samandira_{kind}_{i:02d}', self.kinds[kind], self.pose * Pose(*at)

    def build(self, world):
        """world: WorldBuilder"""
        for name, shape, pose in self.buoys():
            world.add(shape.build(name, pose, self.config['world.buoys_float'], self.mass()))
        for name, (x, y, z, *size) in self.data.get('boxes', {}).items():
            world.add(box(name, self.pose * Pose(x, y), z + self.config['water.level'], size, GRAY))

    def mass(self):
        """Samandira kutlesi, kg. 0: cizimdeki su cizgisinde yuzecek kutle"""
        return 0.0

    def solids(self):
        """Samandira disindaki duran cisimler, haritada cizilir: (ad, yeri, x ve y yonundeki boyu)"""
        for name, (x, y, _, long, wide, _) in self.data.get('boxes', {}).items():
            yield name, self.pose * Pose(x, y), (long, wide)


class Teknofest(Course):
    """74 samandira ve iskele. Dosyasini tools/parkur_cikar.py uretir; hangi samandiralarin kapi oldugu hakem.yaml'da"""
    begin = -65.75, 4.24, 0.0                 # ilk kapinin onu
    TARGETS = {'kirmizi': 'kırmızı', 'koyu_yesil': 'yeşil', 'siyah': 'siyah'}

    def __init__(self, folder, config, environment):
        super().__init__(folder, config, environment)
        with open(os.path.join(folder, 'maps', 'teknofest', 'hakem.yaml')) as f:
            self.plan = yaml.safe_load(f)

    def file(self):
        return 'teknofest/parkur-teknofest.yaml'

    def place(self, environment):
        return environment.course

    def buoys(self):
        kinds = {name: TeknofestBuoy(self.data['profile'], color) for name, color in self.data['colors'].items()}
        for i, b in enumerate(self.data['buoys']):
            yield f'samandira_{i:02d}_{b["color"]}', kinds[b['color']], self.pose * Pose(b['x'], b['y'])

    def mass(self):
        return self.config['world.buoy_mass']

    def solids(self):
        dock = self.data['dock']
        yield 'iskele', self.pose * Pose(dock['x'], dock['y']), dock['size'][:2]

    def build(self, world):
        dock = self.data['dock']
        world.add(box('iskele', self.pose * Pose(dock['x'], dock['y']), dock['z'], dock['size'], (0.08, 0.08, 0.08)))
        super().build(world)


class Icmtc(Course):
    """Misir, ICMTC Autonomous Surface Vehicle Challenge. Her gorev ayri dosyadadir"""
    kinds = {'kirmizi': IcmtcBuoy((0.9, RED)), 'yesil': IcmtcBuoy((0.9, LEAF)), 'sari': IcmtcYellow((0.15, YELLOW))}
    PAINTS = {'kirmizi': RED, 'yesil': LEAF, 'sari': YELLOW, 'siyah': BLACK}
    BOARD = 1.6, 0.6                          # m, levhanin boyu ve eni
    SHIP = 1.8, 0.6                           # m, geminin boyu ve eni

    def file(self):
        return f'misir/gorev_{self.config["world.egypt_task"].replace(".", "_")}.yaml'

    def targets(self, kind):
        """kind: 'boards' ya da 'ships' -> {ad: Pose}"""
        return {name: self.pose * Pose.degrees(*at) for name, at in self.data.get(kind, {}).items()}

    def solids(self):
        for kind, prefix, size in (('boards', 'levha', self.BOARD[::-1]), ('ships', 'gemi', self.SHIP)):
            for name, pose in self.targets(kind).items():
                yield f'{prefix}_{name}', pose, size

    def build(self, world):
        super().build(world)
        for sign, pose in self.targets('boards').items():
            world.add(self._board(sign, pose))
        for color, pose in self.targets('ships').items():
            world.add(self._ship(color, pose))

    def _board(self, sign, pose):
        """Sekil 6: suda gri levha, ustundeki direkte beyaz tabela; tabela +x yonune bakar"""
        long, wide = self.BOARD
        base = f'<geometry><box><size>{wide} {long} 0.4</size></box></geometry>'
        return xml(f'''<model name="levha_{sign}"><static>true</static><pose>{pose.text(self.config['water.level'])}</pose>
          <link name="link"><collision name="c">{base}</collision><visual name="govde">{base}{material(GRAY)}</visual>
            <collision name="c1"><pose>0 0 0.75 0 0 0</pose><geometry><box><size>0.03 0.8 0.4</size></box></geometry></collision>
            <visual name="direk"><pose>-0.03 0 0.55 0 0 0</pose><geometry>{_rod(0.02, 0.7)}</geometry>{material(BLACK)}</visual>
            <visual name="tabela"><pose>0 0 0.75 0 0 0</pose>
              <geometry><box><size>0.02 0.8 0.4</size></box></geometry>{picture(f'icmtc_isaret/{sign}.png')}</visual>
          </link></model>''')

    def _ship(self, color, pose):
        """Sekil 7: yandan gorunusu cizimdeki gibi govde, egik burun ve kicta kabin"""
        long, wide = self.SHIP
        side = [(-long / 2, -0.15), (0.19 * long, -0.15), (long / 2, 0.45), (-long / 2, 0.45)]
        points = ''.join(f'<point>{x:.3f} {z:.3f}</point>' for x, z in side)
        cabin = f'<pose>{-0.33 * long:.3f} 0 0.65 0 0 0</pose><geometry><box><size>0.44 {wide - 0.1:.2f} 0.4</size></box></geometry>'
        hull = f'<pose>{-0.155 * long:.3f} 0 0.15 0 0 0</pose><geometry><box><size>{0.69 * long:.3f} {wide} 0.6</size></box></geometry>'
        bow = f'<pose>{0.33 * long:.3f} 0 0.3 0 0 0</pose><geometry><box><size>{0.33 * long:.3f} {wide} 0.3</size></box></geometry>'
        paint = material(self.PAINTS[color])
        return xml(f'''<model name="gemi_{color}"><static>true</static><pose>{pose.text(self.config['water.level'])}</pose>
          <link name="link"><collision name="c">{hull}</collision><collision name="c1">{bow}</collision>
            <collision name="c2">{cabin}</collision><visual name="kabin">{cabin}{paint}</visual>
            <visual name="govde"><pose>0 {wide / 2} 0 {math.pi / 2:.6f} 0 0</pose>
              <geometry><polyline>{points}<height>{wide}</height></polyline></geometry>{paint}</visual>
          </link></model>''')


class Njord(Course):
    """Norvec, Njord Challenge. Her gorev ayri dosyadadir"""
    kinds = {'kirmizi': NjordBuoy((0.6, RED)), 'yesil': NjordBuoy((0.6, GREEN)), 'nokta': PointBuoy((0.1, WHITE)),
             'kuzey': NjordBuoy((0.3, YELLOW), (0.6, BLACK)), 'guney': NjordBuoy((0.3, BLACK), (0.6, YELLOW)),
             'dogu': NjordBuoy((0.2, BLACK), (0.4, YELLOW), (0.6, BLACK)),
             'bati': NjordBuoy((0.2, YELLOW), (0.4, BLACK), (0.6, YELLOW))}
    TAG = 0.18                                # m, siyah karenin kenari (el kitabi 10.4)
    KNOT = 0.514444                           # m/s

    def __init__(self, folder, config, environment):
        super().__init__(folder, config, environment)
        if self.data.get('point_buoys'):
            self.data['buoys']['nokta'] = [at for name, at in self.data['points'].items() if '.' in name]

    def file(self):
        return f'norvec/gorev_{self.config["world.norway_task"].replace(".", "_")}.yaml'

    def build(self, world):
        super().build(world)
        for number, (x, y, z, yaw) in enumerate(self.data.get('tags', ())):
            world.add(self._tag(number, self.pose * Pose.degrees(x, y, yaw), z + self.config['water.level']))
        if 'otter' in self.data:
            self._otter(world, self.data['otter'], random.Random(self.config['world.norway_seed'] or None))

    def _tag(self, number, pose, z):
        """Beyaz kenari bir hucre olan ArUco levhasi; +x yonune bakar"""
        side = self.TAG * 8 / 6
        return xml(f'''<model name="etiket_{number}"><static>true</static><pose>{pose.text(z)}</pose>
          <link name="link"><visual name="v"><geometry><box><size>0.006 {side:.3f} {side:.3f}</size></box></geometry>
            {picture(f'ar_etiketi/etiket_{number}.png')}</visual></link></model>''')

    def _otter(self, world, plan, chance):
        """Engel tekne. berths: bos yanasma yerlerinden birinde durur; meet: teknenin rotasini keser"""
        if 'berths' in plan:
            pose, extra = self.pose * Pose.degrees(*chance.choice(plan['berths'])), xml('<static>true</static>')
        else:
            path, meet = self._collision(plan, chance)
            path, meet = [self.pose * p for p in path], self.pose * meet
            pose = Pose(path[0].x, path[0].y, math.atan2(path[1].y - path[0].y, path[1].x - path[0].x))
            extra = xml(f'''<plugin filename="libItuasVessel.so" name="ituas::Vessel"><target>boat</target>
              <path>{'  '.join(f'{p.x:.3f} {p.y:.3f}' for p in path)}</path>
              <meet>{meet.x:.3f} {meet.y:.3f}</meet><home>{self.start.x:.3f} {self.start.y:.3f}</home>
              <speed>{plan['knots'] * self.KNOT:.4f}</speed></plugin>''')
        with open(os.path.join(world.folder, 'models', 'otter', 'model.sdf')) as f:
            model = ET.parse(f).getroot().find('model')
        model.append(xml(f"<pose>{pose.text(self.config['water.level'])}</pose>"))
        model.append(extra)
        # Yeri /raw/otter/odom'da yayinlanir: hakem aradaki mesafeyi buradan olcer
        model.append(xml('''<plugin filename="gz-sim-odometry-publisher-system" name="gz::sim::systems::OdometryPublisher">
          <odom_frame>odom</odom_frame><robot_base_frame>otter</robot_base_frame><dimensions>3</dimensions>
          <odom_publish_frequency>10</odom_publish_frequency></plugin>'''))
        world.add(model)

    @staticmethod
    def _collision(plan, chance):
        """Yolun koseleri ve teknenin rotasini (y = 0) kestigi yer"""
        meet = Pose(chance.uniform(*plan['meet']), 0.0)
        if 'angle' in plan:                   # gorev 3.1: sancaktan, dumduz
            turned = Pose(meet.x, 0.0, math.radians(chance.uniform(*plan['angle'])))
            return [turned * Pose(-plan['before']), turned * Pose(plan['after'])], meet
        corner = Pose(meet.x, plan['side'])   # gorev 3.2: once karsidan paralel, sonra tekneye doner
        return [corner * Pose(plan['before']), corner, Pose(meet.x, plan['after'])], meet


COURSES = {'world.course_egypt': Icmtc, 'world.course_norway': Njord, 'world.course': Teknofest}
