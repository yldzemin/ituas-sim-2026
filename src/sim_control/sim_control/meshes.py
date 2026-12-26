"""Ucgen modeller: STL, OBJ ve DAE dosyalari ile temel sekiller. Hepsi (n, 6) dizi verir: konum ve yuzey normali"""
import functools
import math
import os
import xml.etree.ElementTree as ET

import numpy as np
from ament_index_python.packages import PackageNotFoundError, get_package_share_directory


def flat(triangles):
    """(n, 3, 3) ucgenler -> normalleri kendi duzleminden hesaplanmis (3n, 6) koseler"""
    triangles = np.asarray(triangles, np.float32).reshape(-1, 3, 3)
    if not len(triangles):
        raise ValueError('içinde üçgen yok')
    normals = np.cross(triangles[:, 1] - triangles[:, 0], triangles[:, 2] - triangles[:, 0])
    length = np.linalg.norm(normals, axis=1, keepdims=True)
    normals = np.divide(normals, length, out=np.zeros_like(normals), where=length > 0)
    return np.concatenate((triangles.reshape(-1, 3), np.repeat(normals, 3, axis=0)), axis=1)


# ---------------------------------------------------------------- dosyalar
def read_stl(path):
    with open(path, 'rb') as f:
        data = f.read()
    count = int(np.frombuffer(data[80:84], '<u4')[0]) if len(data) >= 84 else -1
    if len(data) == 84 + 50 * count:
        kind = np.dtype([('normal', '<f4', 3), ('corners', '<f4', (3, 3)), ('attribute', '<u2')])
        return flat(np.frombuffer(data, kind, offset=84)['corners'])
    corners = [line.split()[1:4] for line in data.decode(errors='replace').splitlines() if line.strip().startswith('vertex')]
    return flat(np.array(corners, np.float32))


def read_obj(path):
    points, triangles = [], []
    with open(path, errors='replace') as f:
        for line in f:
            word, *rest = line.split() or ('',)
            if word == 'v':
                points.append([float(v) for v in rest[:3]])
            elif word == 'f':                 # cokgenler yelpaze gibi ucgenlere bolunur; eksi sira sondan sayar
                corners = [int(v.split('/')[0]) for v in rest]
                corners = [c - 1 if c > 0 else len(points) + c for c in corners]
                triangles += [(corners[0], a, b) for a, b in zip(corners[1:], corners[2:])]
    return flat(np.array(points, np.float32)[np.array(triangles, int)])


def read_dae(path):
    root = ET.parse(path).getroot()
    space = root.tag[:root.tag.index('}') + 1] if '}' in root.tag else ''
    by_id = {e.get('id'): e for e in root.iter() if e.get('id')}

    def numbers(e):
        return np.array((e.text or '').split(), float)

    def triangles(geometry):
        out = []
        for part in geometry.iter():
            kind = part.tag[len(space):]
            if kind not in ('triangles', 'polylist'):
                continue
            inputs = part.findall(space + 'input')
            stride = 1 + max(int(i.get('offset')) for i in inputs)
            vertex = next(i for i in inputs if i.get('semantic') == 'VERTEX')
            position = next(i for i in by_id[vertex.get('source')[1:]].findall(space + 'input')
                            if i.get('semantic') == 'POSITION')
            points = numbers(by_id[position.get('source')[1:]].find(space + 'float_array')).reshape(-1, 3)
            order = numbers(part.find(space + 'p')).astype(int).reshape(-1, stride)[:, int(vertex.get('offset'))]
            if kind == 'polylist':
                fans, start = [], 0
                for n in numbers(part.find(space + 'vcount')).astype(int):
                    fans += [(start, start + k, start + k + 1) for k in range(1, n - 1)]
                    start += n
                order = order[np.array(fans, int).reshape(-1)]
            out.append(points[order])
        return out

    def walk(node, matrix):
        for e in node:
            kind = e.tag[len(space):]
            if kind == 'matrix':
                matrix = matrix @ numbers(e).reshape(4, 4)
            elif kind in ('translate', 'scale', 'rotate'):
                step, v = np.eye(4), numbers(e)
                if kind == 'translate':
                    step[:3, 3] = v
                elif kind == 'scale':
                    step[:3, :3] = np.diag(v)
                else:                         # Rodrigues: eksen ve derece
                    x, y, z = v[:3] / np.linalg.norm(v[:3])
                    k = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
                    a = math.radians(v[3])
                    step[:3, :3] += math.sin(a) * k + (1 - math.cos(a)) * k @ k
                matrix = matrix @ step
            elif kind == 'instance_geometry':
                for points in triangles(by_id[e.get('url')[1:]]):
                    found.append(points @ matrix[:3, :3].T + matrix[:3, 3])
            elif kind == 'node':
                walk(e, matrix)
            elif kind == 'instance_node':
                walk(by_id[e.get('url')[1:]], matrix)

    found, unit, up = [], root.find(f'{space}asset/{space}unit'), root.find(f'{space}asset/{space}up_axis')
    turn = {'Y_UP': [[1, 0, 0], [0, 0, -1], [0, 1, 0]], 'X_UP': [[0, -1, 0], [1, 0, 0], [0, 0, 1]]}
    start = np.eye(4)
    start[:3, :3] = np.array(turn.get(up.text.strip() if up is not None else '', np.eye(3)))
    start[:3, :3] *= float(unit.get('meter', 1)) if unit is not None else 1.0
    for scene in root.iter(space + 'visual_scene'):
        walk(scene, start)
    return flat(np.concatenate(found))


READERS = {'.stl': read_stl, '.obj': read_obj, '.dae': read_dae}


def locate(uri):
    """package://paket/yol, file:///yol ya da duz yol -> dosya yolu"""
    if uri.startswith('package://'):
        package, _, rest = uri[10:].partition('/')
        try:
            return os.path.join(get_package_share_directory(package), rest)
        except (PackageNotFoundError, ValueError):
            raise ValueError(f'{package} paketi bulunamadı') from None
    return uri[7:] if uri.startswith('file://') else uri


def load(uri):
    """Modeli okur; okunamazsa anlasilir bir ValueError verir"""
    path = locate(uri)
    name, reader = os.path.basename(path), READERS.get(os.path.splitext(path)[1].lower())
    if reader is None:
        raise ValueError(f'{name}: yalnızca {", ".join(READERS)} dosyaları gösterilebiliyor')
    try:
        return _read(reader, path, os.path.getmtime(path))
    except FileNotFoundError:
        raise ValueError(f'{name} bulunamadı') from None
    except Exception as e:                    # bozuk dosyada her sey olabilir
        raise ValueError(f'{name} okunamadı: {e}') from None


@functools.lru_cache(maxsize=64)
def _read(reader, path, _changed):
    return reader(path)


# ---------------------------------------------------------------- temel sekiller, hepsi 1 m
def _box():
    out = []
    for axis in range(3):
        for side in (-0.5, 0.5):
            a, b = np.eye(3)[(axis + 1) % 3], np.eye(3)[(axis + 2) % 3]
            c = side * np.eye(3)[axis]
            corners = [c + u * a + v * b for u, v in ((-.5, -.5), (.5, -.5), (.5, .5), (-.5, .5))]
            out += [corners[0], corners[1], corners[2], corners[0], corners[2], corners[3]]
    return flat(out)


def _round(profile, sides):
    """(yaricap, z) profilini z ekseni etrafinda dondurur; normaller yumusaktir"""
    angle = np.linspace(0, 2 * math.pi, sides + 1)
    ring = np.stack((np.cos(angle), np.sin(angle)), axis=1)
    out = []
    for (r0, z0), (r1, z1) in zip(profile, profile[1:]):
        low, high = (np.column_stack((r * ring, np.full(sides + 1, z))) for r, z in ((r0, z0), (r1, z1)))
        out.append(np.stack((low[:-1], low[1:], high[1:], low[:-1], high[1:], high[:-1]), axis=1).reshape(-1, 3))
    return np.concatenate(out)


def _sphere():
    angle = np.linspace(-math.pi / 2, math.pi / 2, 13)
    points = _round([(0.5 * math.cos(a), 0.5 * math.sin(a)) for a in angle], 24)
    return np.concatenate((points, 2 * points), axis=1).astype(np.float32)


BOX, SPHERE = _box(), _sphere()
CYLINDER = flat(_round([(0, -0.5), (0.5, -0.5), (0.5, 0.5), (0, 0.5)], 32))
# +x yonunde 1 m boyunda ok; kalinligi boyunun onda biri
ARROW = flat(_round([(0, 0), (0.05, 0), (0.05, 0.77), (0.1, 0.77), (0, 1)], 20)[:, [2, 0, 1]])
