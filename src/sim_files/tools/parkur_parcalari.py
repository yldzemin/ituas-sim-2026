#!/usr/bin/env python3
"""Parkurlarin samandira govdelerini (OBJ), ArUco etiketlerini ve isaret tabelalarini (PNG) uretir.

Samandiralarin kesiti sim_control/course.py'den okunur; orada degisince bu yeniden calistirilir.
Kullanim (workspace source edilmisken): python3 parkur_parcalari.py [--sozluk DICT_4X4_50]
"""
import argparse
import os

import cv2
import numpy as np

from golet_uret import MeshWriter
from sim_control.course import IcmtcBuoy, NjordBuoy, TeknofestBuoy, TeknofestTarget

MODELS = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'worlds', 'models')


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


def body(buoy):
    """Direksiz govde: direk ayri silindirlerle cizilir"""
    top = buoy.pole[1] if buoy.pole else buoy.profile[-1][0]
    return [p for p in buoy.profile if p[0] <= top]


def flag(wide, low, high):
    """Direge asili ucgen bayrak; iki yuzu de gorunur"""
    corners = np.array(((0, 0, low), (0, 0, high), (wide, 0, (low + high) / 2)))
    return np.vstack((corners, corners)), np.repeat(((0, -1, 0), (0, 1, 0)), 3, axis=0), [(0, 2, 1), (3, 4, 5)]


def tag(dictionary, number, cell=64):
    """Siyah kare 6, beyaz kenariyla 8 hucre"""
    cells = dictionary.markerSize + 2
    picture = np.full((cell * (cells + 2),) * 2, 255, np.uint8)
    picture[cell:-cell, cell:-cell] = cv2.aruco.drawMarker(dictionary, number, cell * cells)
    return picture


def sign(shape, color, high=256):
    """ICMTC'nin beyaz tabelasi: eni boyunun iki kati. color: BGR"""
    picture, c, r = np.full((high, 2 * high, 3), 255, np.uint8), np.array((high, high / 2)), 0.38 * high

    def fill(points, paint):
        cv2.fillPoly(picture, [np.round(np.array(points) * 16).astype(np.int32)], paint, cv2.LINE_AA, 4)

    def ring(center, radius, angles):
        return [center + radius * np.array((np.sin(a), -np.cos(a))) for a in angles]
    if shape == 'yildiz':
        turns = np.arange(10) * np.pi / 5
        fill([c + (r if i % 2 == 0 else 0.4 * r) * np.array((np.sin(a), -np.cos(a))) for i, a in enumerate(turns)], color)
    elif shape == 'hilal':
        around = np.linspace(0, 2 * np.pi, 90)
        fill(ring(c, r, around), color)
        fill(ring(c + (0.42 * r, 0), 0.8 * r, around), (255, 255, 255))
    else:
        for turn in (np.pi / 4, -np.pi / 4):
            along, side = np.array((np.cos(turn), np.sin(turn))), 0.22 * r * np.array((-np.sin(turn), np.cos(turn)))
            fill([c + r * along + side, c + r * along - side, c - r * along - side, c - r * along + side], color)
    return picture


SIGNS = {'kirmizi_hilal': ('hilal', (0, 0, 230)), 'kirmizi_yildiz': ('yildiz', (0, 0, 230)),
         'yesil_carpi': ('carpi', (80, 160, 0)), 'siyah_carpi': ('carpi', (20, 20, 20))}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--sozluk', default='DICT_4X4_50', help='OpenCV ArUco sozlugu')
    args = ap.parse_args()
    for buoy in (NjordBuoy, IcmtcBuoy, TeknofestBuoy, TeknofestTarget):
        mesh = lathe(body(buoy))
        if hasattr(buoy, 'flag'):
            mesh.add(*flag(*buoy.flag, buoy.pole[2]))
        print(buoy.mesh, mesh.write(os.path.join(MODELS, 'samandira', 'meshes', buoy.mesh + '.obj'), 3), 'ucgen')
    dictionary = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, args.sozluk))
    os.makedirs(os.path.join(MODELS, 'ar_etiketi'), exist_ok=True)
    for number in range(5):
        cv2.imwrite(os.path.join(MODELS, 'ar_etiketi', f'etiket_{number}.png'), tag(dictionary, number))
    os.makedirs(os.path.join(MODELS, 'icmtc_isaret'), exist_ok=True)
    for name, look in SIGNS.items():
        cv2.imwrite(os.path.join(MODELS, 'icmtc_isaret', name + '.png'), sign(*look))


if __name__ == '__main__':
    main()
