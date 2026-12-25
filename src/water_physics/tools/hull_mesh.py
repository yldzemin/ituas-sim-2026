#!/usr/bin/env python3
"""
Govde STL'inden su fizigi icin temiz, kapali ve az ucgenli bir ag (OBJ) uretir.

Neden gerekli?
  CAD'den cikan STL yuz binlerce ucgenli, ic yuzeyleri ve delikleri olan bir kabuktur. Su fizigi
  (BoatHydro eklentisi) kaldirma, dalga, surtunme ve ruzgar kuvvetlerini yuzey uzerinde basinc
  toplayarak hesaplar; bunun icin disari bakan, kapali ve sade bir yuzey gerekir.

Ne yapar?
  1. STL'i vokselleyip disaridan doldurarak dolu hacmi bulur (ic yuzeyler ve kucuk delikler onemsizlesir).
  2. Yuzerleri (tekne tek govdeli, katamaran ya da trimaran olabilir) ayirir ve gercek STL kesitlerinden
     boyuna istasyonlarla yeniden orer.
  3. Kalan parcalari (elektronik kutusu, lidar, motor ayagi, motor) kutularla temsil eder.
     Bunlar suda ve havada kunt cisim gibi direnc uretir.

Kullanim:
  python3 hull_mesh.py denemeas.003.stl --urdf ../ship.urdf \\
      --part denemeas.001.stl:leftmotor_link_joint:0.5 \\
      --part denemeas.002.stl:rightmotor_link_joint:0.5 --out ../hull/ship_hull.obj
  python3 hull_mesh.py denemeas.003.stl                  # sadece rapor

  --part STL:JOINT:CD   Baska linkteki parca (motor gibi). Konumu URDF'teki joint'ten okunur.
"""
import argparse
import math
import os
import re
import sys

import numpy as np
from scipy import ndimage

WATER = 1000.0


# --------------------------------------------------------------------------------------------- STL
def load_stl(path):
    """Ucgenleri (n, 3, 3) dizisi olarak dondurur (ikili ya da ASCII STL)."""
    data = open(path, 'rb').read()
    n = int(np.frombuffer(data[80:84], '<u4')[0]) if len(data) >= 84 else 0
    if len(data) == 84 + 50 * n and n:
        rec = np.dtype([('n', '<3f4'), ('v', '<(3,3)f4'), ('a', '<u2')])
        return np.frombuffer(data[84:], rec)['v'].astype(float)
    v = [tuple(map(float, s.split()[1:4])) for s in data.decode(errors='ignore').splitlines()
         if s.strip().startswith('vertex')]
    if not v:
        sys.exit(f'STL okunamadi: {path}')
    return np.array(v).reshape(-1, 3, 3)


def joint_origin(urdf_path, joint):
    """URDF'teki joint'in <origin> degerinden (konum, donus matrisi)."""
    m = re.search(rf'<joint\s+name="{re.escape(joint)}".*?</joint>', open(urdf_path).read(), re.S)
    if not m:
        sys.exit(f'{urdf_path} icinde joint yok: {joint}')
    xyz = re.search(r'<origin\b[^>]*xyz="([^"]+)"', m.group(0))
    rpy = re.search(r'<origin\b[^>]*rpy="([^"]+)"', m.group(0))
    t = np.array([float(v) for v in xyz.group(1).split()]) if xyz else np.zeros(3)
    r, p, y = [float(v) for v in rpy.group(1).split()] if rpy else (0.0, 0.0, 0.0)
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    rot = np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                    [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                    [-sp, cp * sr, cp * cr]])
    return t, rot


def inside_material(tris, xs, ys, zs):
    """Izgara noktalari kati malzemenin icinde mi? Her (x, z) icin +y yonunde tek isin atilir;
    noktadan sonra tek sayida yuzey varsa nokta malzemenin icindedir. Sonuc: (nx, nz, ny) bool."""
    near = (tris[:, :, 0].min(1) <= xs[-1]) & (tris[:, :, 0].max(1) >= xs[0]) \
        & (tris[:, :, 2].min(1) <= zs[-1]) & (tris[:, :, 2].max(1) >= zs[0]) & (tris[:, :, 1].max(1) >= ys[0])
    t = tris[near]
    a, b, c, y = t[:, 0][:, [0, 2]], t[:, 1][:, [0, 2]], t[:, 2][:, [0, 2]], t[:, :, 1]
    det = (b[:, 0] - a[:, 0]) * (c[:, 1] - a[:, 1]) - (c[:, 0] - a[:, 0]) * (b[:, 1] - a[:, 1])
    ok = np.abs(det) > 1e-14
    a, b, c, y, det = a[ok], b[ok], c[ok], y[ok], det[ok]
    x0, x1 = np.minimum(np.minimum(a, b), c)[:, 0], np.maximum(np.maximum(a, b), c)[:, 0]
    out = np.zeros((len(xs), len(zs), len(ys)), bool)
    for i, x in enumerate(xs):
        k = (x0 <= x) & (x1 >= x)
        A, B, C, Y, D = a[k], b[k], c[k], y[k], det[k]
        for j, z in enumerate(zs):
            u = ((x - A[:, 0]) * (C[:, 1] - A[:, 1]) - (C[:, 0] - A[:, 0]) * (z - A[:, 1])) / D
            v = ((B[:, 0] - A[:, 0]) * (z - A[:, 1]) - (x - A[:, 0]) * (B[:, 1] - A[:, 1])) / D
            h = (u >= 0) & (v >= 0) & (u + v <= 1)
            hit = np.unique(np.round(Y[h, 0] + u[h] * (Y[h, 1] - Y[h, 0]) + v[h] * (Y[h, 2] - Y[h, 0]), 6))
            out[i, j] = (len(hit) - np.searchsorted(hit, ys, side='right')) % 2 == 1
    return out


# --------------------------------------------------------------------------------- Dolu hacim (voksel)
class Solid:
    """STL kabugunun disaridan doldurulmus hali: hangi noktalar govdenin icinde?"""

    def __init__(self, tris, h):
        self.h = h
        self.org = tris.reshape(-1, 3).min(0) - 4 * h
        shape = np.ceil((tris.reshape(-1, 3).max(0) + 4 * h - self.org) / h).astype(int)
        shell = np.zeros(shape, bool)
        idx = ((self._sample(tris, h * 0.45) - self.org) / h).astype(int)
        shell[idx[:, 0], idx[:, 1], idx[:, 2]] = True
        # Bir voksel kalinlastir (CAD parcalari arasi ince araliklar kapansin), disini doldur, geri asindir
        thick = ndimage.binary_dilation(shell)
        lab, _ = ndimage.label(~thick)
        inside = lab != lab[0, 0, 0]
        self.mask = ndimage.binary_erosion(inside, iterations=1) | shell
        self.enclosed = self.mask & ~shell                  # disariya kapali ic hacim (su giremez)

    @staticmethod
    def _sample(tris, step):
        """Yuzeyi en fazla 'step' aralikli noktalarla ornekler."""
        e = np.stack([np.linalg.norm(tris[:, 1] - tris[:, 0], axis=1),
                      np.linalg.norm(tris[:, 2] - tris[:, 1], axis=1),
                      np.linalg.norm(tris[:, 0] - tris[:, 2], axis=1)]).max(0)
        n = np.maximum(1, np.ceil(e / step).astype(int))
        out = []
        for k in np.unique(n):
            t = tris[n == k]
            i, j = np.meshgrid(np.arange(k + 1), np.arange(k + 1), indexing='ij')
            ok = i + j <= k
            a, b = i[ok] / k, j[ok] / k
            out.append((t[:, None, 0] * (1 - a - b)[None, :, None] + t[:, None, 1] * a[None, :, None]
                        + t[:, None, 2] * b[None, :, None]).reshape(-1, 3))
        return np.concatenate(out)

    def fill_ratio(self, tris, lo, hi, n=18):
        """Kutunun su itecek kismi: kapali ic hacim + malzemenin kendisi. Acik borunun ici sayilmaz."""
        # Hafif kayik izgara: isinlar CAD kenarlarina denk gelmesin
        g = [lo[k] + (hi[k] - lo[k]) * (np.arange(m) + 0.5 + 0.013 * (k + 1)) / m for k, m in enumerate((n, 40, n))]
        ix = [np.clip(((g[k] - self.org[k]) / self.h).astype(int), 0, self.mask.shape[k] - 1) for k in range(3)]
        closed = self.enclosed[np.ix_(*ix)].transpose(0, 2, 1)
        return float((closed | inside_material(tris, *g)).mean())

    def coord(self, axis, i):
        return self.org[axis] + (np.asarray(i) + 0.5) * self.h

    def volume(self, mask=None):
        return float((self.mask if mask is None else mask).sum()) * self.h ** 3


# ----------------------------------------------------------------------------------------- Kapali ag
class Part:
    """Kapali bir parca. kind: 'hull' (ince govde) ya da 'bluff' (kunt cisim).

    fill: hacmin su iten orani (icinden su gecen motor ya da acik boru icin 1'den kucuk).
    """

    def __init__(self, name, kind, cd, verts, faces, fill=1.0):
        self.name, self.kind, self.cd, self.fill = name, kind, cd, fill
        self.v, self.f = np.asarray(verts, float), np.asarray(faces, int)
        t = self.v[self.f]
        self.vol = float(np.einsum('ij,ij->i', t[:, 0], np.cross(t[:, 1], t[:, 2])).sum() / 6)
        if self.vol < 0:                      # normaller disari baksin
            self.f, self.vol = self.f[:, ::-1], -self.vol

    def is_closed(self):
        e = np.concatenate([self.f[:, [0, 1]], self.f[:, [1, 2]], self.f[:, [2, 0]]])
        key = e[:, 0] * (len(self.v) + 1) + e[:, 1]
        rev = e[:, 1] * (len(self.v) + 1) + e[:, 0]
        return len(np.unique(key)) == len(key) and set(key) == set(rev)

    def submerged(self, z):
        """z=sabit su seviyesinin altinda kalan hacim ve hacim merkezi (kesin)."""
        t = self.v[self.f]
        tris = []
        for a in t:
            poly = []
            for k in range(3):
                p, q = a[k], a[(k + 1) % 3]
                if p[2] <= z:
                    poly.append(p)
                if (p[2] - z) * (q[2] - z) < 0:
                    poly.append(p + (q - p) * (z - p[2]) / (q[2] - p[2]))
            tris += [(poly[0], poly[i], poly[i + 1]) for i in range(1, len(poly) - 1)]
        if not tris:
            return 0.0, np.zeros(3)
        # Su yuzeyi kapagi: referans noktayi z duzlemine alinca kapagin katkisi sifir olur
        t = np.array(tris) - [0, 0, z]
        vol = np.einsum('ij,ij->i', t[:, 0], np.cross(t[:, 1], t[:, 2])) / 6
        v = vol.sum()
        if v < 1e-12:
            return 0.0, np.zeros(3)
        return float(v), (vol[:, None] * t.sum(1) / 4).sum(0) / v + [0, 0, z]


def box_part(name, lo, hi, cd, fill):
    v = [[(lo, hi)[(i >> k) & 1][k] for k in range(3)] for i in range(8)]
    f = [(0, 2, 3), (0, 3, 1), (4, 5, 7), (4, 7, 6), (0, 1, 5), (0, 5, 4),
         (2, 6, 7), (2, 7, 3), (0, 4, 6), (0, 6, 2), (1, 3, 7), (1, 7, 5)]
    return Part(name, 'bluff', cd, v, f, fill)


class HullLoft:
    """Bir yuzeri STL'in gercek kesitlerinden boyuna istasyonlarla orer."""

    def __init__(self, tris, name, xr, yr, zmax, stations, levels):
        self.tris, self.name, self.yr, self.zmax = tris, name, yr, zmax
        x0, x1 = xr
        # Istasyonlar pruvada siklasir: sekil orada hizli degisir
        s = np.linspace(0, 1, stations)
        self.xs = x0 + (x1 - x0) * (1 - (1 - s) ** 1.35)
        # Seviyeler omurgada siklasir: hafif tekne sadece oraya kadar batar
        self.s = np.linspace(0, 1, levels) ** 1.35

    def section(self, x):
        """x duzlemindeki dis hat dogru parcalari (m, 2, 2): (y, z)."""
        d = self.tris[:, :, 0] - x
        t, d = self.tris[(d.min(1) < 0) & (d.max(1) > 0)], d[(d.min(1) < 0) & (d.max(1) > 0)]
        seg = np.full((len(t), 2, 2), np.nan)
        cnt = np.zeros(len(t), int)
        for a, b in ((0, 1), (1, 2), (2, 0)):
            c = np.where((d[:, a] < 0) != (d[:, b] < 0))[0]
            w = (d[c, a] / (d[c, a] - d[c, b]))[:, None]
            p = t[c, a] + w * (t[c, b] - t[c, a])
            k = np.minimum(cnt[c], 1)
            seg[c, k] = p[:, 1:]
            cnt[c] += 1
        seg = seg[cnt >= 2]
        mid = seg[:, :, 0].mean(1)
        return seg[(mid > self.yr[0]) & (mid < self.yr[1]) & (seg[:, :, 1].min(1) < self.zmax)]

    @staticmethod
    def width(seg, z):
        """z seviyesindeki en dis y degerleri; kesisme yoksa None."""
        a, b = seg[:, 0], seg[:, 1]
        hit = (np.minimum(a[:, 1], b[:, 1]) <= z) & (np.maximum(a[:, 1], b[:, 1]) >= z)
        if not hit.any():
            return None
        a, b = a[hit], b[hit]
        dz = b[:, 1] - a[:, 1]
        w = np.where(np.abs(dz) > 1e-9, (z - a[:, 1]) / np.where(np.abs(dz) > 1e-9, dz, 1), 0.5)
        y = a[:, 0] + w * (b[:, 0] - a[:, 0])
        return y.min(), y.max()

    def width_near(self, seg, z):
        """STL'deki ince yariklara denk gelen seviyede en yakin gecerli genislik."""
        for dz in (0, 5e-4, -5e-4, 1e-3, -1e-3, 2e-3, -2e-3, 4e-3, -4e-3, 8e-3, -8e-3):
            w = self.width(seg, z + dz)
            if w is not None:
                return w
        sys.exit(f'{self.name}: z={z:.3f} seviyesinde kesit yok')

    def span(self, seg, dz=0.002):
        """Kesitin z araligi: dis hattin kesintisiz bulundugu en uzun bolum (kopuk parcalar sayilmaz)."""
        z0, z1 = seg[:, :, 1].min(), min(seg[:, :, 1].max(), self.zmax)
        n = max(3, int((z1 - z0) / dz))
        z = z0 + (z1 - z0) * (np.arange(n) + 0.5) / n
        ok = np.concatenate([[False], [self.width(seg, k) is not None for k in z], [False]])
        edge = np.flatnonzero(ok[1:] != ok[:-1]).reshape(-1, 2)
        if not len(edge):
            return 0.0, 0.0
        a, b = edge[np.argmax(edge[:, 1] - edge[:, 0])]
        return z0 + (z1 - z0) * a / n, z0 + (z1 - z0) * b / n

    def build(self):
        rows = []
        n = len(self.xs)
        for i, x in enumerate(self.xs):
            eps = (self.xs[-1] - self.xs[0]) * 1e-3      # uclarda duzlem STL'in tam kenarina gelmesin
            seg = self.section(x + (eps if i == 0 else -eps if i == n - 1 else 0.0))
            if len(seg) < 3:
                continue
            z0, z1 = self.span(seg)
            if z1 - z0 < 0.005:
                continue
            zs = z0 + (z1 - z0) * self.s
            q = np.clip(zs, z0 + (z1 - z0) * 0.004, z1 - (z1 - z0) * 0.004)
            rows.append((x, zs, np.array([self.width_near(seg, z) for z in q])))
        if len(rows) < 4:
            sys.exit(f'{self.name}: yeterli kesit cikarilamadi')
        # Kose noktalari: istasyon i, seviye j, taraf (0: y-, 1: y+)
        m = len(self.s)
        v = np.array([[x, w[j, k], zs[j]] for x, zs, w in rows for j in range(m) for k in (0, 1)])
        idx = lambda i, j, k: (i * m + j) * 2 + k                                    # noqa: E731
        f = []
        quad = lambda a, b, c, d: f.extend([(a, b, c), (a, c, d)])                    # noqa: E731
        for i in range(len(rows) - 1):
            for j in range(m - 1):
                quad(idx(i, j, 0), idx(i, j + 1, 0), idx(i + 1, j + 1, 0), idx(i + 1, j, 0))
                quad(idx(i, j, 1), idx(i + 1, j, 1), idx(i + 1, j + 1, 1), idx(i, j + 1, 1))
            quad(idx(i, 0, 0), idx(i + 1, 0, 0), idx(i + 1, 0, 1), idx(i, 0, 1))      # omurga seridi
            quad(idx(i, m - 1, 0), idx(i, m - 1, 1), idx(i + 1, m - 1, 1), idx(i + 1, m - 1, 0))
        for j in range(m - 1):                                                        # ayna kic, pruva
            quad(idx(0, j, 0), idx(0, j, 1), idx(0, j + 1, 1), idx(0, j + 1, 0))
            e = len(rows) - 1
            quad(idx(e, j, 0), idx(e, j + 1, 0), idx(e, j + 1, 1), idx(e, j, 1))
        return Part(self.name, 'hull', 0.0, v, f)


# ------------------------------------------------------------------------------------------- Uretici
class HullMeshBuilder:
    def __init__(self, stl, voxel, stations, levels):
        self.tris = load_stl(stl)
        self.solid = Solid(self.tris, voxel)
        self.stations, self.levels = stations, levels
        self.parts = []

    def split_pontoons(self):
        """Yuzerleri birbirinden ayiran en yuksek z duzlemi ve her yuzerin voksel maskesi."""
        m, h = self.solid.mask, self.solid.h
        coarse = m[::2, ::2, ::2]                            # arama icin 8 kat az voksel yeter
        below = np.cumsum(coarse.sum((0, 1)))

        def split(vox, k):
            lab, _ = ndimage.label(vox[:, :, :k])
            size = np.bincount(lab.ravel())[1:]
            return lab, [i + 1 for i in np.argsort(-size) if size[i] > 0.15 * size.sum()]

        best = (coarse.shape[2], 0)
        for k in range(coarse.shape[2], 0, -1):
            if below[k - 1] < 0.25 * below[-1]:              # cok alttan kesince sadece kirinti kalir
                break
            n = len(split(coarse, k)[1])
            if n > best[1]:
                best = (k, n)
        k = max(1, 2 * best[0] - 3)
        lab, big = split(m, k)
        while len(big) == best[1] and k < m.shape[2]:        # duzlemi tam izgarada en yukari tasi
            nxt = split(m, k + 1)
            if len(nxt[1]) < best[1]:
                break
            (lab, big), k = nxt, k + 1
        hulls = []
        for i in big:
            full = np.zeros_like(m)
            full[:, :, :k] = lab == i
            hulls.append(full)
        hulls.sort(key=lambda a: -self.solid.coord(1, np.where(a.any((0, 2)))[0]).mean())
        return self.solid.coord(2, k) - 0.5 * h, hulls

    def add_hulls(self):
        s = self.solid
        ztop, masks = self.split_pontoons()
        names = {1: ['center'], 2: ['left', 'right'], 3: ['left', 'center', 'right']}
        used = np.zeros_like(s.mask)
        for mask, nm in zip(masks, names.get(len(masks), [str(i) for i in range(len(masks))])):
            area = mask.sum((1, 2)) * s.h ** 2
            # Kic: en genis kesitten geriye, alan aniden dusene kadar yuru (motor braketi, boru sayilmaz)
            i0 = int(np.argmax(area))
            while i0 > 0 and area[i0 - 1] > max(0.6 * area[i0], 0.002 * area.max()):
                i0 -= 1
            tail = np.where(area > 0.002 * area.max())[0]
            x0 = s.coord(0, i0) - 0.5 * s.h
            y = s.coord(1, np.where(mask[i0:].any((0, 2)))[0])
            sel = (self.tris[:, :, 1].mean(1) > y[0] - s.h) & (self.tris[:, :, 1].mean(1) < y[-1] + s.h) \
                & (self.tris[:, :, 2].min(1) < ztop) & (self.tris[:, :, 0].max(1) > x0)
            x1 = min(self.tris[sel][:, :, 0].max(), s.coord(0, tail[-1]) + s.h) - 0.002
            t = self.tris[sel]
            flat = np.ptp(t[:, :, 0], axis=1) < 5e-4         # ayna kic: x'e dik duz ucgenler
            near = flat & (np.abs(t[:, 0, 0] - x0) < 2.5 * s.h)
            if near.any():                                   # kici STL'in gercek aynasina oturt
                w = np.linalg.norm(np.cross(t[near, 1] - t[near, 0], t[near, 2] - t[near, 0]), axis=1)
                o = np.argsort(t[near, 0, 0])
                x0 = float(t[near, 0, 0][o][np.searchsorted(np.cumsum(w[o]), 0.5 * w.sum())])
            loft = HullLoft(self.tris, f'hull_{nm}', (x0, x1), (y[0] - s.h, y[-1] + s.h), ztop,
                            self.stations, self.levels)
            self.parts.append(loft.build())
            keep = mask.copy()
            keep[:i0] = False
            used |= ndimage.binary_dilation(keep, iterations=2)
        return used

    def add_boxes(self, used, cd=1.05, min_volume=6e-5):
        """Yuzer disinda kalan parcalar (kutu, lidar, motor ayagi) -> kunt kutular."""
        s = self.solid
        rest = np.pad(s.mask & ~used, 6)
        rest = ndimage.binary_closing(rest, iterations=5)[6:-6, 6:-6, 6:-6] & ~used    # bos boru dolu sayilir
        rest = ndimage.binary_opening(rest, structure=np.ones((5, 5, 5)))              # ince saclar onemsiz
        lab, _ = ndimage.label(rest)
        out = []
        for i, sl in enumerate(ndimage.find_objects(lab), 1):
            out += self._fit_boxes(lab[sl] == i, [k.start for k in sl], min_volume)
        out.sort(key=lambda b: -b[2])
        for k, (lo, hi, _) in enumerate(out):
            self.parts.append(box_part(f'body_{k:02d}', lo, hi, cd, s.fill_ratio(self.tris, lo, hi)))

    def _fit_boxes(self, m, off, min_volume, depth=0):
        """Parcayi kutuyla temsil et; kutunun cogu bossa en iyi yerden ikiye bolup tekrar dene."""
        s = self.solid
        idx = np.where(m)
        if not len(idx[0]) or len(idx[0]) * s.h ** 3 < min_volume:
            return []
        lo = np.array([i.min() for i in idx])
        hi = np.array([i.max() + 1 for i in idx])
        m = m[lo[0]:hi[0], lo[1]:hi[1], lo[2]:hi[2]]
        off = np.asarray(off) + lo
        fill = m.mean()
        if fill < 0.85 and depth < 5:
            best = None
            for ax in range(3):
                n = m.shape[ax]
                for c in np.unique(np.linspace(1, n - 1, min(n - 1, 24)).astype(int)) if n > 2 else []:
                    a, b = np.split(m, [c], axis=ax)
                    vol = 0
                    for part in (a, b):
                        w = np.where(part)
                        if len(w[0]):
                            vol += np.prod([i.max() - i.min() + 1 for i in w])
                    if best is None or vol < best[0]:
                        best = (vol, ax, c)
            if best and best[0] < 0.93 * m.size:
                _, ax, c = best
                a, b = np.split(m, [c], axis=ax)
                o = off.copy()
                o[ax] += c
                return (self._fit_boxes(a, off, min_volume, depth + 1)
                        + self._fit_boxes(b, o, min_volume, depth + 1))
        # Kutu, parcanin gercek hacmini korusun: ince bosluklari kucultup merkezde tut
        size = np.array(m.shape) * s.h * fill ** (1 / 3)
        ctr = s.org + (off + np.array([i.mean() + 0.5 for i in np.where(m)])) * s.h
        return [(ctr - size / 2, ctr + size / 2, float(np.prod(size)))]

    def add_external(self, spec, urdf):
        """--part STL:JOINT:CD : baska linkteki parca (motor)."""
        stl, joint, cd = (spec.split(':') + ['1.0'])[:3]
        t, rot = joint_origin(urdf, joint)
        tris = load_stl(stl) @ rot.T + t
        p = tris.reshape(-1, 3)
        name = 'body_' + joint.replace('_link', '').replace('_joint', '')
        # Dairesel motor govdesi: kare kutunun on alani dairenin alanina esit olsun
        c, half = (p.min(0) + p.max(0)) / 2, (p.max(0) - p.min(0)) / 2
        half[1:] *= math.sqrt(math.pi / 4)
        fill = Solid(tris, float(half.min()) / 25).fill_ratio(tris, c - half, c + half)
        self.parts.append(box_part(name, c - half, c + half, float(cd), fill))

    # ------------------------------------------------------------------------------------ cikti
    def submerged(self, z):
        v, c = 0.0, np.zeros(3)
        for p in self.parts:
            pv, pc = p.submerged(z)
            v += pv * p.fill
            c += pv * p.fill * pc
        return v, (c / v if v > 0 else c)

    def draft_for(self, mass):
        lo = min(p.v[:, 2].min() for p in self.parts)
        hi = max(p.v[:, 2].max() for p in self.parts)
        for _ in range(40):
            mid = (lo + hi) / 2
            lo, hi = (mid, hi) if self.submerged(mid)[0] * WATER < mass else (lo, mid)
        return (lo + hi) / 2

    def report(self, masses):
        print(f'{"parca":22s} {"tur":6s} {"ucgen":>6s} {"hacim L":>8s} {"dolu %":>6s} {"kapali":>7s}   x araligi        '
              f'y araligi        z araligi')
        for p in self.parts:
            a, b = p.v.min(0), p.v.max(0)
            print(f'{p.name:22s} {p.kind:6s} {len(p.f):6d} {p.vol * 1000:8.2f} {100 * p.fill:6.0f} '
                  f'{"evet" if p.is_closed() else "HAYIR":>7s}   '
                  + '  '.join(f'{a[k]:+.3f}..{b[k]:+.3f}' for k in range(3)))
        hv = sum(p.vol for p in self.parts if p.kind == 'hull')
        print(f'Toplam: {sum(len(p.f) for p in self.parts)} ucgen, govde {hv * 1000:.1f} L, '
              f'voksel dolu hacim {self.solid.volume() * 1000:.1f} L')
        keel = min(p.v[:, 2].min() for p in self.parts if p.kind == 'hull')
        print('\nkutle kg | su cizgisi z | govde batmasi cm | hacim merkezi x, y, z')
        for m in masses:
            z = self.draft_for(m)
            _, c = self.submerged(z)
            print(f'{m:8.1f} | {z:+12.3f} | {100 * (z - keel):16.1f} | {c[0]:+.3f} {c[1]:+.3f} {c[2]:+.3f}')

    def write_obj(self, path, source):
        os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
        with open(path, 'w') as f:
            f.write(f'# {source} dosyasindan tools/hull_mesh.py ile uretildi; elle duzenlemeyin.\n'
                    '# "#@ parca" satirlarini BoatHydro eklentisi okur: ad, tur (hull/bluff), direnc katsayisi, '
                    'su iten hacim orani\n')
            base = 1
            for p in self.parts:
                f.write(f'#@ parca {p.name} {p.kind} {p.cd:.3f} {p.fill:.3f}\no {p.name}\n')
                f.writelines(f'v {a[0]:.5f} {a[1]:.5f} {a[2]:.5f}\n' for a in p.v)
                f.writelines(f'f {a[0] + base} {a[1] + base} {a[2] + base}\n' for a in p.f)
                base += len(p.v)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('stl')
    ap.add_argument('--out', help='yazilacak OBJ (verilmezse sadece rapor)')
    ap.add_argument('--urdf', help='--part joint konumlari icin URDF')
    ap.add_argument('--part', action='append', default=[], metavar='STL:JOINT:CD')
    ap.add_argument('--stations', type=int, default=19, help='boyuna istasyon sayisi')
    ap.add_argument('--levels', type=int, default=11, help='dikey seviye sayisi')
    ap.add_argument('--voxel', type=float, default=0.004, help='voksel boyu, m')
    ap.add_argument('--mass', type=float, nargs='*', default=[5.2, 10, 20, 35], help='rapor icin kutleler, kg')
    a = ap.parse_args()
    if a.part and not a.urdf:
        ap.error('--part icin --urdf gerekli')
    b = HullMeshBuilder(a.stl, a.voxel, a.stations, a.levels)
    b.add_boxes(b.add_hulls())
    for spec in a.part:
        b.add_external(spec, a.urdf)
    b.report(a.mass)
    bad = [p.name for p in b.parts if not p.is_closed()]
    if bad:
        sys.exit('HATA: kapali olmayan parca: ' + ', '.join(bad))
    if a.out:
        b.write_obj(a.out, os.path.basename(a.stl))
        print(f'\nYazildi: {a.out}')


if __name__ == '__main__':
    main()
