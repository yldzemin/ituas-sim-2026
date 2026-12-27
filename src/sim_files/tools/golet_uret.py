#!/usr/bin/env python3
"""ITU goletinin modelini uretir: arazi, agaclar, binalar, kiyi carpisma kutulari.

Girdi, 2025 reposundaki iki dosyadir (golet.dae kayip oldugu icin model bunlardan yeniden kuruldu):
  models/parkur/meshes/parkur12.dae            Blender-OSM araziyi, su sinirini ve binalari icerir
  models/golet/materials/textures/overlay.png  ayni yerin uydu goruntusu

Kullanim:
  python3 golet_uret.py parkur12.dae overlay.png --out ../worlds/models/itu_golet \\
      --course ../worlds/maps/teknofest/parkur-teknofest.yaml

Koordinatlar: x dogu, y kuzey, z = 0 su yuzeyi. Orijin, goletin kiyidan en uzak noktasidir (tekne orada baslar).
Yukseklik haritasi 24 m aralikli ve golet yuzeyini duz gostermedigi icin kiyi seridi uydu/OSM sinirina gore
yeniden sekillendirilir. Su derinligi bilinmiyor: dip, kiyidan 1:3.4 egimle --depth metreye iner.
"""
import argparse
import os
import xml.etree.ElementTree as ET
from dataclasses import dataclass, field

import numpy as np
import yaml
from PIL import Image, ImageDraw
from scipy import interpolate, ndimage

NS = '{http://www.collada.org/2005/11/COLLADASchema}'


class ColladaScene:
    """DAE dosyasindaki isimli parcalar: kose (N,3), ucgen (M,3), doku koordinati (M,3,2) ya da None"""

    def __init__(self, path):
        root = ET.parse(path).getroot()
        self.parts = {}
        self._geometry = {g.get('id'): self._read(g.find(NS + 'mesh')) for g in root.iter(NS + 'geometry')}
        for scene in root.iter(NS + 'visual_scene'):
            for node in scene.findall(NS + 'node'):
                self._walk(node, np.eye(4))

    @staticmethod
    def _read(mesh):
        sources = {}
        for s in mesh.findall(NS + 'source'):
            data = s.find(NS + 'float_array')
            if data is not None:
                sources['#' + s.get('id')] = np.array(data.text.split(), float)
        position = next(i.get('source') for i in mesh.find(NS + 'vertices').findall(NS + 'input')
                        if i.get('semantic') == 'POSITION')
        faces, uvs = [], []
        for block in mesh.findall(NS + 'triangles') + mesh.findall(NS + 'polylist'):
            inputs = {i.get('semantic'): i for i in block.findall(NS + 'input')}
            stride = max(int(i.get('offset')) for i in inputs.values()) + 1
            index = np.array(block.find(NS + 'p').text.split(), int).reshape(-1, stride)
            faces.append(index[:, int(inputs['VERTEX'].get('offset'))].reshape(-1, 3))
            if 'TEXCOORD' in inputs:
                uv = sources[inputs['TEXCOORD'].get('source')].reshape(-1, 2)
                uvs.append(uv[index[:, int(inputs['TEXCOORD'].get('offset'))]].reshape(-1, 3, 2))
        return sources[position].reshape(-1, 3), np.vstack(faces), np.vstack(uvs) if uvs else None

    def _walk(self, node, matrix):
        local = node.find(NS + 'matrix')
        if local is not None:
            matrix = matrix @ np.array(local.text.split(), float).reshape(4, 4)
        for inst in node.findall(NS + 'instance_geometry'):
            v, f, uv = self._geometry[inst.get('url')[1:]]
            self.parts[node.get('name')] = ((np.c_[v, np.ones(len(v))] @ matrix.T)[:, :3], f, uv)
        for child in node.findall(NS + 'node'):
            self._walk(child, matrix)


@dataclass
class MeshWriter:
    """Koseleri ve ucgenleri biriktirip kucuk bir OBJ yazar"""
    v: list = field(default_factory=list)
    n: list = field(default_factory=list)
    uv: list = field(default_factory=list)
    f: list = field(default_factory=list)
    count: int = 0

    def add(self, vertices, normals, faces, uv=None):
        self.v.append(vertices)
        self.n.append(normals)
        self.f.append(np.asarray(faces) + self.count)
        if uv is not None:
            self.uv.append(uv)
        self.count += len(vertices)

    def write(self, path, digits=2):
        """Renk SDF'te verilir; bos malzeme yalnizca Gazebo'nun eksik malzeme uyarisini onler"""
        fmt = f'%.{digits}f'
        with open(os.path.join(os.path.dirname(path), 'bos.mtl'), 'w') as out:
            out.write('newmtl bos\nKd 1 1 1\n')
        with open(path, 'w') as out:
            out.write('mtllib bos.mtl\nusemtl bos\n')
            np.savetxt(out, np.vstack(self.v), 'v ' + ' '.join([fmt] * 3))
            if self.uv:
                np.savetxt(out, np.vstack(self.uv), 'vt %.4f %.4f')
            np.savetxt(out, np.vstack(self.n), 'vn %.2f %.2f %.2f')
            f = np.vstack(self.f) + 1
            if self.uv:
                np.savetxt(out, np.repeat(f, 3, axis=1), 'f ' + ' '.join(['%d/%d/%d'] * 3))
            else:
                np.savetxt(out, np.repeat(f, 2, axis=1), 'f ' + ' '.join(['%d//%d'] * 3))
        return sum(len(x) for x in self.f)


class Pond:
    """Su siniri ve ona gore duzeltilmis arazi yuksekligi"""
    # DAE orijininin gercek konumu: kiyi cizgisi OpenStreetMap'teki "Golet" (way 31774640) sinirina oturtularak
    # bulundu (olcek 0.9994, donme 0.1 derece, ortalama sapma 0.9 m)
    ORIGIN = (41.102500, 29.031139)
    CELL = 0.5            # m, sinir haritasinin cozunurlugu
    WATER_LEVEL = 18.0    # m, yukseklik haritasinda su yuzeyi

    def __init__(self, scene, depth):
        self.depth = depth
        terrain, faces, uv = scene.parts['Terrain']
        self.lo, self.hi = terrain[:, :2].min(0), terrain[:, :2].max(0)
        flat = np.c_[terrain[faces].reshape(-1, 3)[:, :2], np.ones(faces.size)]
        self.uv_map = np.linalg.lstsq(flat, uv.reshape(-1, 2), rcond=None)[0]
        self.dem = interpolate.CloughTocher2DInterpolator(terrain[:, :2], terrain[:, 2])
        self.water = scene.parts['None_water']
        size = np.ceil((self.hi - self.lo) / self.CELL).astype(int)
        canvas = Image.new('L', tuple(size))
        draw = ImageDraw.Draw(canvas)
        for tri in self.water[1]:
            draw.polygon([tuple((self.water[0][i, :2] - self.lo) / self.CELL) for i in tri], fill=1)
        self.mask = np.asarray(canvas).astype(bool)        # [y, x]
        inside = ndimage.distance_transform_edt(self.mask)
        self.shore = (ndimage.distance_transform_edt(~self.mask) - inside) * self.CELL   # + karada, - suda
        self.shore = ndimage.gaussian_filter(self.shore, 1.0)
        j, i = np.unravel_index(np.argmax(inside), inside.shape)
        self.center = self.lo + (np.array([i, j]) + 0.5) * self.CELL

    def geographic(self, x, y):
        """Enlem, boylam (derece); 1 km icinde hatasi milimetre duzeyinde"""
        lat = np.radians(self.ORIGIN[0])
        w = 1.0 - 6.69437999014e-3 * np.sin(lat) ** 2
        north, east = 6378137.0 * (1.0 - 6.69437999014e-3) / w ** 1.5, 6378137.0 / w ** 0.5 * np.cos(lat)
        return self.ORIGIN[0] + np.degrees(y / north), self.ORIGIN[1] + np.degrees(x / east)

    def distance(self, x, y):
        """Kiyiya uzaklik: karada arti, suda eksi"""
        x, y = np.broadcast_arrays(np.asarray(x, float), np.asarray(y, float))
        grid = [(np.atleast_1d(y) - self.lo[1]) / self.CELL - 0.5, (np.atleast_1d(x) - self.lo[0]) / self.CELL - 0.5]
        return ndimage.map_coordinates(self.shore, grid, order=1, mode='nearest').reshape(x.shape)

    def height(self, x, y):
        d = self.distance(x, y)
        bank = np.where(d < 0, np.maximum(d / 3.4, -self.depth), np.minimum(d / 3.4, 0.9))
        land = self.dem(np.clip(x, self.lo[0] + 0.1, self.hi[0] - 0.1),
                        np.clip(y, self.lo[1] + 0.1, self.hi[1] - 0.1)) - self.WATER_LEVEL
        w = np.clip((d - 8.0) / 35.0, 0.0, 1.0)
        w = w * w * (3.0 - 2.0 * w)
        z = bank * (1.0 - w) + land * w
        # Set arkasinda arazi su seviyesinin altina iner; su yuzeyi gorselinin kestigi kutuda bunu onle
        box = self.water_box(4.0)
        near = (x > box[0]) & (x < box[1]) & (y > box[2]) & (y < box[3]) & (d > 2.0)
        return np.where(near, np.maximum(z, 0.5), z)

    def water_box(self, margin=0.0):
        w = self.water[0]
        return [w[:, 0].min() - margin, w[:, 0].max() + margin, w[:, 1].min() - margin, w[:, 1].max() + margin]

    def texture(self, x, y):
        return np.c_[x, y, np.ones(len(x))] @ self.uv_map

    def outline(self):
        """Kiyi cizgisi: su ucgenlerinin yalnizca bir kez gecen kenarlari, sirali (N,2)"""
        v = self.water[0][:, :2].round(2)
        count = {}
        for tri in self.water[1]:
            for a, b in ((0, 1), (1, 2), (2, 0)):
                p, q = tuple(v[tri[a]]), tuple(v[tri[b]])
                if p != q:
                    count.setdefault(frozenset((p, q)), []).append((p, q))
        follow = {}
        for edges in count.values():
            if len(edges) == 1:
                follow.setdefault(edges[0][0], []).append(edges[0][1])
        loops = []
        while follow:
            start = next(iter(follow))
            loop, p = [start], start
            while p in follow:
                p2 = follow[p].pop()
                if not follow[p]:
                    del follow[p]
                p = p2
                if p == start:
                    break
                loop.append(p)
            loops.append(loop)
        return np.array(max(loops, key=len))


class PondModel:
    """Modelin butun dosyalarini yazar"""
    GREENS = [(0.10, 0.20, 0.06), (0.14, 0.25, 0.08), (0.07, 0.15, 0.05), (0.20, 0.27, 0.10)]

    def __init__(self, scene, image, depth, seed=3):
        self.scene, self.image = scene, image.convert('RGB')
        self.pond = Pond(scene, depth)
        self.rng = np.random.default_rng(seed)

    def local(self, x, y, z):
        return np.c_[x - self.pond.center[0], y - self.pond.center[1], z]

    def terrain(self, step):
        p = self.pond
        xs = np.linspace(p.lo[0] + 0.2, p.hi[0] - 0.2, int((p.hi[0] - p.lo[0]) / step))
        ys = np.linspace(p.lo[1] + 0.2, p.hi[1] - 0.2, int((p.hi[1] - p.lo[1]) / step))
        # Ufukta bosluk gorunmesin diye kenar yukseklikleri disariya uzatilir (ayri, dokusuz mesh)
        far = np.array([15, 40, 120, 300, 700.0])
        xs = np.r_[xs[0] - far[::-1], xs, xs[-1] + far]
        ys = np.r_[ys[0] - far[::-1], ys, ys[-1] + far]
        gx, gy = np.meshgrid(xs, ys)
        z = p.height(gx, gy)
        out = np.maximum.reduce([p.lo[0] - gx, gx - p.hi[0], p.lo[1] - gy, gy - p.hi[1], np.zeros_like(gx)])
        z = np.where(out > 0, np.maximum(z, -12.0) + 0.05 * np.minimum(out, 300.0), z)
        dzdy, dzdx = np.gradient(z, ys, xs)
        n = np.dstack([-dzdx, -dzdy, np.ones_like(z)])
        n /= np.linalg.norm(n, axis=2, keepdims=True)
        cx, cy = np.clip(gx, p.lo[0], p.hi[0]).ravel(), np.clip(gy, p.lo[1], p.hi[1]).ravel()
        uv = p.texture(cx, cy)
        w, k = len(xs), len(far)
        i, j = np.meshgrid(np.arange(w - 1), np.arange(len(ys) - 1))
        a = (j * w + i).ravel()
        inside = ((i >= k) & (i < w - 1 - k) & (j >= k) & (j < len(ys) - 1 - k)).ravel()
        meshes = []
        for part in (inside, ~inside):
            b = a[part]
            used, faces = np.unique(np.r_[np.c_[b, b + 1, b + w + 1], np.c_[b, b + w + 1, b + w]], return_inverse=True)
            mesh = MeshWriter()
            mesh.add(self.local(gx.ravel(), gy.ravel(), z.ravel())[used], n.reshape(-1, 3)[used],
                     faces.reshape(-1, 3), uv[used])
            meshes.append(mesh)
        return meshes

    def tree_spots(self, spacing=5.0):
        """Uydu goruntusunde koyu ve dokulu yerler agactir; yakin kiyi sik, uzak yamac seyrek"""
        p = self.pond
        img = np.asarray(self.image).astype(float).mean(2)
        dark = ndimage.gaussian_filter(img, 6)
        h, w = img.shape
        spots = []
        tries = p.lo + self.rng.random((60000, 2)) * (p.hi - p.lo)
        uv = p.texture(tries[:, 0], tries[:, 1])
        lum = dark[np.clip(((1 - uv[:, 1]) * h).astype(int), 0, h - 1), np.clip((uv[:, 0] * w).astype(int), 0, w - 1)]
        d = p.distance(tries[:, 0], tries[:, 1])
        walls = self.scene.parts['None_buildings'][0][:, :2]
        grid = {}
        for q, light, dist in zip(tries, lum, d):
            gap = spacing if dist < 40 else 1.9 * spacing
            if dist < 3.5 or light > 58 or np.min(np.hypot(*(walls - q).T)) < 6.0:
                continue
            key = tuple((q // (1.9 * spacing)).astype(int))
            close = [s for i in (-1, 0, 1) for j in (-1, 0, 1) for s in grid.get((key[0] + i, key[1] + j), [])]
            if all(np.hypot(*(s - q)) > gap for s in close):
                grid.setdefault(key, []).append(q)
                spots.append(q)
        return np.array(spots)

    @staticmethod
    def _blob():
        """Yirmi yuzlu: agac tepesi"""
        g = (1 + 5 ** 0.5) / 2
        v = np.array([(-1, g, 0), (1, g, 0), (-1, -g, 0), (1, -g, 0), (0, -1, g), (0, 1, g), (0, -1, -g),
                      (0, 1, -g), (g, 0, -1), (g, 0, 1), (-g, 0, -1), (-g, 0, 1)]) / np.hypot(1, g)
        f = np.array([(0, 11, 5), (0, 5, 1), (0, 1, 7), (0, 7, 10), (0, 10, 11), (1, 5, 9), (5, 11, 4),
                      (11, 10, 2), (10, 7, 6), (7, 1, 8), (3, 9, 4), (3, 4, 2), (3, 2, 6), (3, 6, 8),
                      (3, 8, 9), (4, 9, 5), (2, 4, 11), (6, 2, 10), (8, 6, 7), (9, 8, 1)])
        return v, f

    @staticmethod
    def _cone(sides=7):
        a = 2 * np.pi * np.arange(sides) / sides
        v = np.r_[np.c_[np.cos(a), np.sin(a), 0 * a], [(0, 0, 1)]]
        n = np.r_[np.c_[np.cos(a), np.sin(a), 0 * a + 0.4], [(0, 0, 1)]]
        f = [(i, (i + 1) % sides, sides) for i in range(sides)] + [(0, i + 1, i) for i in range(1, sides - 1)]
        return v, n / np.linalg.norm(n, axis=1, keepdims=True), np.array(f)

    def trees(self, spots):
        rng = self.rng
        crowns, trunk = [MeshWriter() for _ in self.GREENS], MeshWriter()
        blob, blob_f = self._blob()
        cone, cone_n, cone_f = self._cone()
        z = self.pond.height(spots[:, 0], spots[:, 1])
        for base, kind, size, turn in zip(self.local(spots[:, 0], spots[:, 1], z), rng.random(len(spots)),
                                          rng.normal(1.0, 0.18, len(spots)), rng.random(len(spots)) * 6.28):
            size = np.clip(size, 0.6, 1.5)
            group = crowns[rng.integers(len(crowns))]
            c, s = np.cos(turn), np.sin(turn)
            rot = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
            if kind < 0.35:                                                      # cam
                height = 9.0 * size
                for low, r in ((0.18, 2.1), (0.42, 1.6), (0.66, 1.0)):
                    v = cone @ rot.T * [r * size, r * size, height * 0.42]
                    group.add(v + base + [0, 0, height * low], cone_n @ rot.T, cone_f)
            else:                                                                # yaprakli
                height = 7.5 * size
                for _ in range(3):
                    r = size * rng.uniform(1.7, 2.5)
                    off = np.array([*rng.uniform(-1.3, 1.3, 2) * size, height * rng.uniform(0.55, 0.85)])
                    v = blob @ rot.T * [r, r, 0.85 * r] * rng.uniform(0.88, 1.12, (12, 1))
                    group.add(v + base + off, blob @ rot.T, blob_f)
            v = cone * [0.22 * size, 0.22 * size, height * 0.9]
            trunk.add(v + base - [0, 0, 0.3], cone_n, cone_f[:7])
        return crowns, trunk

    def buildings(self):
        """Her binayi kendi altindaki araziye oturtur"""
        walls, roofs = self.scene.parts['None_buildings'], self.scene.parts['None_buildings.001']
        out = []
        for v, f, _ in (walls, roofs):
            mesh = MeshWriter()
            tri = v[f].reshape(-1, 3)
            n = np.cross(tri[1::3] - tri[0::3], tri[2::3] - tri[0::3])
            n = np.repeat(n / np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-9), 3, axis=0)
            shift = self.pond.height(tri[:, 0], tri[:, 1]) - self.pond.dem(tri[:, 0], tri[:, 1])
            # Bir binanin butun koseleri ayni miktarda kaysin: 14 m icindeki koselerin ortalamasi
            near = np.linalg.norm(tri[:, None, :2] - tri[None, :, :2], axis=2) < 14.0
            shift = (near * np.nan_to_num(shift)[None]).sum(1) / near.sum(1)
            mesh.add(self.local(tri[:, 0], tri[:, 1], tri[:, 2] + shift), n, np.arange(len(tri)).reshape(-1, 3))
            out.append(mesh)
        return out

    def bank(self, length=6.0):
        """Kiyi boyunca egik kutular: tekne karaya oturabilsin. [x, y, z, egim, yon, boy]"""
        line = self.pond.outline()
        slope = np.arctan(1 / 3.4)
        boxes = []
        for a, b in zip(line, np.roll(line, -1, axis=0)):
            n = max(1, int(np.ceil(np.hypot(*(b - a)) / length)))
            for k in range(n):
                p, q = a + (b - a) * k / n, a + (b - a) * (k + 1) / n
                mid, along = (p + q) / 2, (q - p) / np.hypot(*(q - p))
                land = np.array([-along[1], along[0]])
                if self.pond.distance(*(mid + 1.5 * land)) < self.pond.distance(*(mid - 1.5 * land)):
                    land, along = -land, -along
                # Kutunun ust yuzu kiyi cizgisinden gecer, 3.5 m suya ve 1.5 m karaya uzanir
                c = mid - land * 1.0
                boxes.append([*(c - self.pond.center), -1.0 / 3.4 - 0.1, slope, np.arctan2(along[1], along[0]),
                              np.hypot(*(q - p)) + 0.4])
        return np.array(boxes)

    def fit_course(self, course):
        """Parkurun butunuyle suya sigdigi en ferah yerlesim: (x, y, yaw, kiyiya en az uzaklik)"""
        pts = np.array([[b['x'], b['y']] for b in course['buoys']])
        dock = course['dock']
        pts = np.r_[pts, [[dock['x'] + i * dock['size'][0] / 2, dock['y'] + j * dock['size'][1] / 2]
                          for i in (-1, 1) for j in (-1, 1)]]
        best = (0, 0, 0, -1e9)
        mid = pts.mean(0)
        for yaw in np.radians(np.arange(0, 360, 3)):
            c, s = np.cos(yaw), np.sin(yaw)
            r = (pts - mid) @ np.array([[c, s], [-s, c]])
            for x in np.arange(-90, 70, 3.0):
                for y in np.arange(-90, 90, 3.0):
                    clear = -self.pond.distance(r[:, 0] + x, r[:, 1] + y).max()
                    if clear > best[3]:
                        off = np.array([x, y]) - np.array([[c, -s], [s, c]]) @ mid - self.pond.center
                        best = (*off, yaw, clear)
        return best


SDF = '''<?xml version="1.0"?>
<!-- tools/golet_uret.py uretti; elle duzenlemeyin -->
<sdf version="1.9">
  <model name="itu_golet">
    <static>true</static>
    <link name="arazi">
      <visual name="arazi">
        <geometry><mesh><uri>meshes/arazi.obj</uri></mesh></geometry>
        <material>
          <diffuse>1 1 1 1</diffuse>
          <specular>0 0 0 1</specular>
          <pbr><metal><albedo_map>materials/uydu.jpg</albedo_map><metalness>0</metalness><roughness>1</roughness></metal></pbr>
        </material>
      </visual>
{visuals}
{collisions}
    </link>
  </model>
</sdf>
'''


def visual(name, mesh, color):
    rgb = ' '.join(f'{c:.2f}' for c in color)
    return (f'      <visual name="{name}">\n        <geometry><mesh><uri>meshes/{mesh}</uri></mesh></geometry>\n'
            f'        <material><ambient>{rgb} 1</ambient><diffuse>{rgb} 1</diffuse><specular>0 0 0 1</specular>'
            f'</material>\n      </visual>')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('dae')
    ap.add_argument('overlay')
    ap.add_argument('--out', required=True)
    ap.add_argument('--course', help='parkur.yaml: golete sigan yerlesimi hesapla')
    ap.add_argument('--depth', type=float, default=2.9, help='en derin nokta, m')
    ap.add_argument('--step', type=float, default=2.5, help='arazi izgara araligi, m')
    args = ap.parse_args()

    image = Image.open(args.overlay)
    model = PondModel(ColladaScene(args.dae), image, args.depth)
    for sub in ('meshes', 'materials'):
        os.makedirs(os.path.join(args.out, sub), exist_ok=True)
    mesh = lambda name: os.path.join(args.out, 'meshes', name)

    ground, around = model.terrain(args.step)
    print('arazi ucgen', ground.write(mesh('arazi.obj')), 'cevre', around.write(mesh('cevre.obj')))
    image.convert('RGB').save(os.path.join(args.out, 'materials', 'uydu.jpg'), quality=88)
    spots = model.tree_spots()
    crowns, trunk = model.trees(spots)
    visuals = [visual('cevre', 'cevre.obj', (0.11, 0.15, 0.08)), visual('govdeler', 'govde.obj', (0.20, 0.14, 0.09))]
    total = trunk.write(mesh('govde.obj'))
    for i, (crown, color) in enumerate(zip(crowns, model.GREENS)):
        total += crown.write(mesh(f'agac_{i}.obj'))
        visuals.append(visual(f'agac_{i}', f'agac_{i}.obj', color))
    print('agac', len(spots), 'ucgen', total)
    walls, roofs = model.buildings()
    walls.write(mesh('duvar.obj'))
    roofs.write(mesh('cati.obj'))
    visuals += [visual('duvarlar', 'duvar.obj', (0.72, 0.62, 0.52)), visual('catilar', 'cati.obj', (0.45, 0.22, 0.16))]

    boxes = model.bank()
    collisions = '\n'.join(
        f'      <collision name="kiyi_{i:03d}"><pose>{x:.2f} {y:.2f} {z:.3f} {tilt:.3f} 0 {yaw:.4f}</pose>'
        f'<geometry><box><size>{size:.2f} 5.2 0.2</size></box></geometry></collision>'
        for i, (x, y, z, tilt, yaw, size) in enumerate(boxes))
    with open(os.path.join(args.out, 'model.sdf'), 'w') as f:
        f.write(SDF.format(visuals='\n'.join(visuals), collisions=collisions))
    with open(os.path.join(args.out, 'model.config'), 'w') as f:
        f.write('<?xml version="1.0"?>\n<model>\n  <name>itu_golet</name>\n  <version>1.0</version>\n'
                '  <sdf version="1.9">model.sdf</sdf>\n  <author><name>ITUAS</name></author>\n'
                '  <description>ITU goleti: arazi, agaclar, binalar, kiyi. Harita verisi: OpenStreetMap '
                'katilimcilari (ODbL).'
                '</description>\n</model>\n')
    c, box = model.pond.center, model.pond.water_box(3.0)
    lat, lon = model.pond.geographic(*c)
    info = {'latitude': round(float(lat), 6), 'longitude': round(float(lon), 6),
            'water_box': [round(float(v), 1) for v in (box[0] - c[0], box[1] - c[0], box[2] - c[1], box[3] - c[1])],
            'depth': args.depth}
    if args.course:
        x, y, yaw, clear = model.fit_course(yaml.safe_load(open(args.course)))
        print(f'parkur yerlesimi: x {x:.1f} y {y:.1f} yaw {np.degrees(yaw):.0f} derece, kiyiya en az {clear:.1f} m')
        info['course_pose'] = [round(float(x), 2), round(float(y), 2), round(float(yaw), 4)]
        info['course_clearance'] = round(float(clear), 1)
    with open(os.path.join(args.out, 'golet.yaml'), 'w') as f:
        yaml.safe_dump(info, f, sort_keys=False)
    print('kiyi kutusu', len(boxes), info)


if __name__ == '__main__':
    main()
