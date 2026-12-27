#!/usr/bin/env python3
"""TEKNOFEST parkur DAE'sindeki samandiralarin yerini ve rengini, iskeleyi ve samandira seklini cikarir.

Boylece samandiralar tek parca sabit mesh yerine tek tek yuzen cisimler olarak kurulabilir.
Kullanim (worlds/maps/teknofest icinde): python3 ../../../tools/parkur_cikar.py parkur-teknofest.dae --out parkur-teknofest.yaml
"""
import argparse
import os
import xml.etree.ElementTree as ET

import numpy as np
import yaml

from golet_uret import MeshWriter

NS = '{http://www.collada.org/2005/11/COLLADASchema}'
COLORS = {'yesil': (0, 0.93, 0.11), 'sari': (1, 1, 0), 'kirmizi': (1, 0, 0), 'siyah': (0, 0, 0),
          'koyu_yesil': (0, 0.5, 0)}


def parts(path):
    root = ET.parse(path).getroot()
    effects = {'#' + e.get('id'): e for e in root.iter(NS + 'effect')}
    color = {}
    for m in root.iter(NS + 'material'):
        diffuse = next(effects[m.find(NS + 'instance_effect').get('url')].iter(NS + 'diffuse'))
        color['#' + m.get('id')] = [float(c) for c in diffuse.find(NS + 'color').text.split()[:3]]
    points = {}
    for g in root.iter(NS + 'geometry'):
        mesh = g.find(NS + 'mesh')
        ref = next(i.get('source') for i in mesh.find(NS + 'vertices').findall(NS + 'input')
                   if i.get('semantic') == 'POSITION')
        src = next(s for s in mesh.findall(NS + 'source') if '#' + s.get('id') == ref)
        points['#' + g.get('id')] = np.array(src.find(NS + 'float_array').text.split(), float).reshape(-1, 3)
    # Dugum matrislerini de izle
    def walk(node, matrix):
        local = node.find(NS + 'matrix')
        if local is not None:
            matrix = matrix @ np.array(local.text.split(), float).reshape(4, 4)
        for inst in node.findall(NS + 'instance_geometry'):
            v = points[inst.get('url')]
            target = next(inst.iter(NS + 'instance_material')).get('target')
            yield (np.c_[v, np.ones(len(v))] @ matrix.T)[:, :3], color[target]
        for ref in node.findall(NS + 'instance_node'):
            yield from walk(library[ref.get('url')], matrix)
        for child in node.findall(NS + 'node'):
            yield from walk(child, matrix)
    library = {'#' + n.get('id'): n for n in root.iter(NS + 'node') if n.get('id')}
    for scene in root.iter(NS + 'visual_scene'):
        for node in scene.findall(NS + 'node'):
            yield from walk(node, np.eye(4))


def lathe(profile, sides=20):
    """Profili eksen etrafinda dondurur"""
    z, r = np.array(profile).T
    a = 2 * np.pi * np.arange(sides) / sides
    slope = np.gradient(r, z)
    mesh = MeshWriter()
    v = np.vstack([np.c_[ri * np.cos(a), ri * np.sin(a), np.full(sides, zi)] for zi, ri in zip(z, r)])
    n = np.vstack([np.c_[np.cos(a), np.sin(a), np.full(sides, -s)] for s in np.clip(slope, -4, 4)])
    f = []
    for i in range(len(z) - 1):
        for k in range(sides):
            p, q = i * sides + k, i * sides + (k + 1) % sides
            f += [(p, q, q + sides), (p, q + sides, p + sides)]
    v = np.r_[v, [(0, 0, z[0]), (0, 0, z[-1])]]
    n = np.r_[n / np.linalg.norm(n, axis=1, keepdims=True), [(0, 0, -1), (0, 0, 1)]]
    top = (len(z) - 1) * sides
    f += [(len(v) - 2, (k + 1) % sides, k) for k in range(sides)]
    f += [(len(v) - 1, top + k, top + (k + 1) % sides) for k in range(sides)]
    mesh.add(v, n, f)
    return mesh


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('dae')
    ap.add_argument('--out', required=True)
    ap.add_argument('--mesh', help='samandira mesh dosyasi (obj)')
    args = ap.parse_args()
    buoys, dock, shape = [], None, None
    for v, rgb in parts(args.dae):
        lo, hi = v.min(0), v.max(0)
        c = (lo + hi) / 2
        if (hi - lo)[0] > 2.0:
            dock = {'x': round(float(c[0]), 2), 'y': round(float(c[1]), 2), 'z': round(float(c[2]), 2),
                    'size': [round(float(s), 2) for s in hi - lo]}
            continue
        name = min(COLORS, key=lambda k: np.abs(np.array(COLORS[k]) - rgb).sum())
        buoys.append({'x': round(float(c[0]), 2), 'y': round(float(c[1]), 2), 'color': name})
        if shape is None:
            z, r = v[:, 2], np.hypot(v[:, 0] - c[0], v[:, 1] - c[1])
            keys = np.unique(z.round(2))
            shape = [(float(k), float(r[np.abs(z - k) < 0.006].max())) for k in keys]
            # Ayni egrideki ara noktalari at (Douglas-Peucker'in tek boyutlu basit hali)
            keep = [0, len(shape) - 1]
            def split(a, b):
                za, ra, zb, rb = *shape[a], *shape[b]
                err = [abs(shape[i][1] - (ra + (shape[i][0] - za) / (zb - za) * (rb - ra))) for i in range(a + 1, b)]
                if err and max(err) > 0.008:
                    m = a + 1 + int(np.argmax(err))
                    keep.append(m)
                    split(a, m)
                    split(m, b)
            split(0, len(shape) - 1)
            shape = [[round(shape[i][0], 3), round(shape[i][1], 3)] for i in sorted(keep)]
    with open(args.out, 'w') as f:
        f.write(f'# tools/parkur_cikar.py, {os.path.basename(args.dae)} dosyasindan uretti\n')
        f.write('# profile: samandira kesiti, [z, yaricap] asagidan yukari (z = 0 su cizgisi)\n')
        yaml.safe_dump({'colors': {k: list(v) for k, v in COLORS.items()}, 'profile': shape, 'dock': dock,
                        'buoys': buoys}, f, sort_keys=False, default_flow_style=None)
    if args.mesh:
        os.makedirs(os.path.dirname(args.mesh), exist_ok=True)
        print('mesh ucgen', lathe(shape).write(args.mesh, digits=3))
    print(len(buoys), 'samandira, iskele', dock, '\nprofil', shape)


if __name__ == '__main__':
    main()
