#!/usr/bin/env python3
"""
Govde STL'inden Gazebo Buoyancy (graded) icin hacim-koruyan kutu yigini uretir.

Neden kutu yigini?
  Gazebo'nun graded buoyancy modu kismen batmis hacmi <box>, <cylinder>, <sphere> vb.
  icin dogru hesaplar, <mesh> icin hic hesaplamaz. Govdeyi boyuna dilimlere ve yatay
  katmanlara bolup her parcayi AYNI HACIM ve AYNI HACIM MERKEZINE sahip bir kutuyla
  temsil edince, kaldirma kuvveti ve tork (trim/yalpa) gercek govde sekline uyar.

Kullanim:
  python3 hull_collision.py denemeas.003.stl                 # rapor + XML'i ekrana yaz
  python3 hull_collision.py denemeas.003.stl --mass 12       # 12 kg icin su cizgisi/trim
  python3 hull_collision.py denemeas.003.stl --write ../ship.urdf
      -> ship.urdf icindeki HULL_COLLISION_BEGIN / END isaretleri arasini degistirir
  python3 hull_collision.py denemeas.001.stl --tag LEFTMOTOR --sections 2 --layers 3 --top-layers 1 --joint leftmotor_link_joint --write ../ship.urdf
      -> LEFTMOTOR_COLLISION (motor linkinde) ve LEFTMOTOR_BUOYANCY (VRX, base_link'e gore)
         isaretlerinin arasini degistirir

  --target collision|buoyancy|both : --write ile neyin yazilacagi (varsayilan both)

Ayarlar:
  --sections N     boyuna dilim sayisi (varsayilan 8)
  --layers N       tunel tavanina kadar ince katman sayisi (varsayilan 8)
  --top-layers N   tunel tavaninin ustu icin kaba katman sayisi (varsayilan 2)
  --res N          tarama cozunurlugu, x yonunde isin sayisi (varsayilan 160)
  --mode M         envelope (varsayilan, kabuk modeller icin) veya solid
"""
import argparse, math, re, struct, sys
from collections import defaultdict

ap = argparse.ArgumentParser()
ap.add_argument("stl")
ap.add_argument("--sections", type=int, default=8)
ap.add_argument("--layers", type=int, default=8)
ap.add_argument("--top-layers", type=int, default=2)
ap.add_argument("--res", type=int, default=160)
ap.add_argument("--mass", type=float, default=None)
ap.add_argument("--density", type=float, default=1000.0)
ap.add_argument("--write", metavar="URDF")
ap.add_argument("--tag", default="HULL",
                help="URDF isaret adi: <!-- TAG_COLLISION_BEGIN --> ... <!-- TAG_COLLISION_END -->; "
                     "collision isimleri de tag ile baslar")
ap.add_argument("--target", choices=["both", "collision", "buoyancy"], default="both",
                help="--write ile neyin yazilacagi: collision kutulari, VRX buoyancy elemanlari ya da ikisi")
ap.add_argument("--link", default="base_link",
                help="VRX <buoyancy> elemanlarinin baglanacagi link (varsayilan base_link)")
ap.add_argument("--joint", default=None,
                help="STL baska bir linke aitse ve o link sabit joint ile --link'e bagliysa, joint adi. "
                     "Ofset ve donus URDF'teki bu joint'in <origin>'inden okunur.")
ap.add_argument("--mode", choices=["envelope", "solid"], default="envelope",
                help="envelope: dis yuzey zarfi (kabuk/ici bos modeller icin, varsayilan); "
                     "solid: kapali dolu govde, normallerle ic/dis ayrimi")
args = ap.parse_args()

# ------------------------------------------------------------------ STL oku
data = open(args.stl, "rb").read()
n = struct.unpack("<I", data[80:84])[0] if len(data) >= 84 else 0
tris = []
if len(data) == 84 + 50 * n:
    for i in range(n):
        v = struct.unpack("<9f", data[84 + 50*i + 12: 84 + 50*i + 48])
        tris.append((v[0:3], v[3:6], v[6:9]))
else:
    cur = []
    for line in data.decode(errors="ignore").splitlines():
        s = line.split()
        if s and s[0] == "vertex":
            cur.append(tuple(map(float, s[1:4])))
            if len(cur) == 3:
                tris.append(tuple(cur)); cur = []
if not tris:
    sys.exit("STL okunamadi")

pts = [p for t in tris for p in t]
mn = [min(p[i] for p in pts) for i in range(3)]
mx = [max(p[i] for p in pts) for i in range(3)]
H = mx[2] - mn[2]

NX = args.res
NY = max(8, round(NX * (mx[1] - mn[1]) / (mx[0] - mn[0])))
dx = (mx[0] - mn[0]) / NX
dy = (mx[1] - mn[1]) / NY
cell = dx * dy

# ------------------------------------------------------------------ dikey isinlar
# ucgenleri xy izgarasina dagit; dik duvarlari (xy izdusumu sifir) atla
bins = defaultdict(list)
for a, b, c in tris:
    d = (b[0]-a[0])*(c[1]-a[1]) - (c[0]-a[0])*(b[1]-a[1])
    if abs(d) < 1e-14:
        continue
    i0 = int((min(a[0], b[0], c[0]) - mn[0]) / dx); i1 = int((max(a[0], b[0], c[0]) - mn[0]) / dx)
    j0 = int((min(a[1], b[1], c[1]) - mn[1]) / dy); j1 = int((max(a[1], b[1], c[1]) - mn[1]) / dy)
    for i in range(max(i0, 0), min(i1, NX - 1) + 1):
        for j in range(max(j0, 0), min(j1, NY - 1) + 1):
            bins[(i, j)].append((a, b, c, d))

# isin konumlarini kenarlara denk gelmesin diye hafifce kaydir
JX, JY = 0.5 + 0.0137, 0.5 - 0.0211

def column_hits(i, j):
    """(z, isaret) listesi: isaret +1 = govdeye giris (normal asagi), -1 = cikis"""
    x = mn[0] + (i + JX) * dx
    y = mn[1] + (j + JY) * dy
    hits = []
    for a, b, c, d in bins.get((i, j), ()):
        l1 = ((b[0]-x)*(c[1]-y) - (c[0]-x)*(b[1]-y)) / d
        l2 = ((c[0]-x)*(a[1]-y) - (a[0]-x)*(c[1]-y)) / d
        l3 = 1 - l1 - l2
        if l1 >= 0 and l2 >= 0 and l3 >= 0:
            z = l1*a[2] + l2*b[2] + l3*c[2]
            # d > 0 -> ucgen xy'de saat yonu tersine -> normal +z (yukari) -> cikis
            hits.append((z, -1 if d > 0 else +1))
    hits.sort()
    # ayni z'de ayni yonlu cift vuruslari (ortak kenar) birlestir
    out = []
    for h in hits:
        if out and abs(out[-1][0] - h[0]) < 1e-7 and out[-1][1] == h[1]:
            continue
        out.append(h)
    return out

raw = {}
neg = pos = 0
for i in range(NX):
    for j in range(NY):
        h = column_hits(i, j)
        if h:
            raw[(i, j)] = h
            s = 0
            for _, sg in h:
                s += sg
                if s < 0: neg += 1; break
            else:
                pos += 1
flip = neg > pos  # normaller ice donukse tum isaretleri cevir

def intervals(h):
    """sarim sayisiyla ic araliklari: ust uste binen kabuklari birlesim olarak sayar"""
    out, depth, start = [], 0, None
    for z, sg in h:
        if flip: sg = -sg
        nd = depth + sg
        if depth <= 0 < nd: start = z
        if depth > 0 >= nd and start is not None:
            out.append((start, z)); start = None
        depth = nd
    return out, depth

cols = {}
bad = 0
for k, h in raw.items():
    zs = [z for z, _ in h]
    if args.mode == "envelope":
        # dis zarf: en alt yuzeyden en ust yuzeye kadar dolu say.
        # Kabuk (ic yuzeyi olan) modellerde suyun ittigi hacim budur.
        if len(zs) < 2:
            bad += 1
            continue
        cols[k] = [(zs[0], zs[-1])]
    else:
        iv, end_depth = intervals(h)
        if end_depth != 0:
            bad += 1
            iv = [(zs[0], zs[-1])] if len(zs) >= 2 else []
        if iv:
            cols[k] = iv

if not cols:
    sys.exit("Govde icinde hacim bulunamadi - STL kapali (watertight) mi?")

xc = lambda i: mn[0] + (i + JX) * dx
yc = lambda j: mn[1] + (j + JY) * dy

def mesh_volume_below(h):
    v = mxs = 0.0
    for (i, j), iv in cols.items():
        for z0, z1 in iv:
            l = max(0.0, min(z1, h) - z0)
            v += l * cell; mxs += l * cell * xc(i)
    return v, (mxs / v if v > 0 else float("nan"))

V_total, _ = mesh_volume_below(mx[2] + 1)

# ------------------------------------------------------------------ katmanlar
zb = min(iv[0][0] for iv in cols.values())
jm = round((0.5 * (mn[1] + mx[1]) - mn[1]) / dy - JY)
center = sorted(cols[(i, jj)][0][0] for i in range(NX) for jj in (jm - 1, jm, jm + 1) if (i, jj) in cols)
z_tunnel = center[len(center) // 2] if center else zb + 0.5 * H
if z_tunnel - zb < 0.15 * H:  # tunel yok (tek govde) -> alt yariyi ince katmanla
    z_tunnel = zb + 0.5 * H

edges = [zb + (z_tunnel - zb) * k / args.layers for k in range(args.layers + 1)]
top = [z_tunnel + (mx[2] - z_tunnel) * k / args.top_layers for k in range(1, args.top_layers + 1)]
edges += top
sec = [mn[0] + (mx[0] - mn[0]) * k / args.sections for k in range(args.sections + 1)]

# ------------------------------------------------------------------ kutulari olustur
boxes = []
for s in range(args.sections):
    ilist = [i for i in range(NX) if sec[s] <= xc(i) < sec[s + 1] or (s == args.sections - 1 and xc(i) >= sec[s])]
    for L in range(len(edges) - 1):
        za, zc = edges[L], edges[L + 1]
        # y profili: her y kolonundaki hacim
        prof = defaultdict(float)
        cells = []
        for i in ilist:
            for j in range(NY):
                iv = cols.get((i, j))
                if not iv: continue
                for z0, z1 in iv:
                    lo, hi = max(z0, za), min(z1, zc)
                    if hi > lo:
                        prof[j] += (hi - lo) * cell
                        cells.append((i, j, lo, hi))
        if not cells: continue
        # bitisik y gruplarina ayir (iki pontoon -> iki grup)
        js = sorted(prof)
        groups, g = [], [js[0]]
        for j in js[1:]:
            if j - g[-1] > 1: groups.append(g); g = [j]
            else: g.append(j)
        groups.append(g)
        for g in groups:
            gs = set(g)
            gc = [c for c in cells if c[1] in gs]
            V = sum((hi - lo) * cell for _, _, lo, hi in gc)
            if V < 1e-6: continue
            cx = sum((hi - lo) * cell * xc(i) for i, _, lo, hi in gc) / V
            cy = sum((hi - lo) * cell * yc(j) for _, j, lo, hi in gc) / V
            x0 = min(xc(i) for i, *_ in gc) - dx / 2; x1 = max(xc(i) for i, *_ in gc) + dx / 2
            z0 = min(lo for *_, lo, hi in gc); z1 = max(hi for *_, lo, hi in gc)
            lx, lz = x1 - x0, z1 - z0
            ly = V / (lx * lz)
            boxes.append(dict(cx=cx, cy=cy, cz=(z0 + z1) / 2, lx=lx, ly=ly, lz=lz, V=V))

# ------------------------------------------------------------------ dogrulama
def boxes_volume_below(h):
    v = mxs = 0.0
    for b in boxes:
        l = max(0.0, min(b["cz"] + b["lz"]/2, h) - (b["cz"] - b["lz"]/2))
        vv = b["lx"] * b["ly"] * l
        v += vv; mxs += vv * b["cx"]
    return v, (mxs / v if v > 0 else float("nan"))

def draft_for(m, fn):
    need = m / args.density
    lo, hi = zb, mx[2]
    for _ in range(60):
        mid = (lo + hi) / 2
        if fn(mid)[0] < need: lo = mid
        else: hi = mid
    return (lo + hi) / 2

print(f"Govde: x {mn[0]:.3f}..{mx[0]:.3f}  y {mn[1]:.3f}..{mx[1]:.3f}  z {mn[2]:.3f}..{mx[2]:.3f}")
print(f"Mod: {args.mode}   Tarama: {NX}x{NY} isin, {len(cols)} dolu kolon, {bad} sorunlu kolon"
      f"{'  (normaller ters, cevrildi)' if (flip and args.mode == 'solid') else ''}")
if bad > 0.02 * len(cols):
    print("UYARI: sorunlu kolon orani yuksek - STL'de delik veya ters yuzey olabilir.")
print(f"Toplam govde hacmi: {V_total*1000:.1f} L   kutu sayisi: {len(boxes)}"
      f"   kutularin hacmi: {sum(b['V'] for b in boxes)*1000:.1f} L")
print(f"Tunel tavani z ~ {z_tunnel:.3f}, omurga z = {zb:.3f}")

print("\nSu cizgisi | gercek govde       | kutu yigini        | fark")
print("  batma cm |   tasir kg  LCB x  |   tasir kg  LCB x  |  kg")
for k in range(1, 13):
    h = zb + (z_tunnel - zb) * k / 10
    vm, lm = mesh_volume_below(h)
    vb, lb = boxes_volume_below(h)
    print(f"  {100*(h-zb):7.1f}  | {vm*args.density:9.1f}  {lm:+.3f} | {vb*args.density:9.1f}  {lb:+.3f} | {(vb-vm)*args.density:+5.1f}")

if args.mass:
    hm = draft_for(args.mass, mesh_volume_below)
    hb = draft_for(args.mass, boxes_volume_below)
    _, lcb = boxes_volume_below(hb)
    print(f"\n{args.mass:.1f} kg icin: su cizgisi z = {hb:+.3f} (gercek govdede {hm:+.3f}), "
          f"batma {100*(hb-zb):.1f} cm")
    print(f"Tekne duz yuzsun istiyorsan agirlik merkezi x ~ {lcb:+.3f} olmali "
          f"(URDF <inertial><origin xyz=\"{lcb:.3f} ...\">)")

# ------------------------------------------------------------------ XML
tag = args.tag.upper()
pref = args.tag.lower()
src = args.stl.split('/')[-1]

lines = [f"    <!-- {src} : {len(boxes)} kutu, "
         f"{args.sections} dilim x {args.layers}+{args.top_layers} katman -->"]
for k, b in enumerate(boxes):
    lines += [
        f'    <collision name="{pref}_{k:03d}">',
        f'      <origin xyz="{b["cx"]:.4f} {b["cy"]:.4f} {b["cz"]:.4f}" rpy="0 0 0"/>',
        f'      <geometry><box size="{b["lx"]:.4f} {b["ly"]:.4f} {b["lz"]:.4f}"/></geometry>',
        f'    </collision>']
coll_xml = "\n".join(lines)

def joint_transform(urdf_text, joint):
    m = re.search(r'<joint\s+name="' + re.escape(joint) + r'".*?</joint>', urdf_text, re.S)
    if not m:
        sys.exit(f"URDF icinde joint bulunamadi: {joint}")
    o = re.search(r'<origin\b([^>]*)/?>', m.group(0))
    xyz, rpy = [0.0] * 3, [0.0] * 3
    if o:
        mx_ = re.search(r'xyz="([^"]+)"', o.group(1)); mr_ = re.search(r'rpy="([^"]+)"', o.group(1))
        if mx_: xyz = [float(v) for v in mx_.group(1).split()]
        if mr_: rpy = [float(v) for v in mr_.group(1).split()]
    return xyz, rpy

def rot(rpy, v):
    r, p, y = rpy
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    R = [[cy*cp, cy*sp*sr - sy*cr, cy*sp*cr + sy*sr],
         [sy*cp, sy*sp*sr + cy*cr, sy*sp*cr - cy*sr],
         [-sp,   cp*sr,            cp*cr]]
    return [sum(R[i][j] * v[j] for j in range(3)) for i in range(3)]

def buoy_xml(urdf_text):
    t, rpy = ([0.0] * 3, [0.0] * 3)
    if args.joint:
        t, rpy = joint_transform(urdf_text, args.joint)
    out = [f"      <!-- {src} : {len(boxes)} eleman, link {args.link}"
           + (f", joint {args.joint} ofseti uygulandi" if args.joint else "") + " -->"]
    for k, b in enumerate(boxes):
        c = rot(rpy, [b["cx"], b["cy"], b["cz"]])
        c = [c[i] + t[i] for i in range(3)]
        out += [
            f'      <buoyancy name="{pref}_{k:03d}">',
            f'        <link_name>{args.link}</link_name>',
            f'        <pose>{c[0]:.4f} {c[1]:.4f} {c[2]:.4f} {rpy[0]:.4f} {rpy[1]:.4f} {rpy[2]:.4f}</pose>',
            f'        <geometry><box><size>{b["lx"]:.4f} {b["ly"]:.4f} {b["lz"]:.4f}</size></box></geometry>',
            f'      </buoyancy>']
    return "\n".join(out)

def replace_block(u, kind, xml, indent):
    pat = re.compile(r"(<!-- " + tag + "_" + kind + r"_BEGIN -->).*?(<!-- " + tag + "_" + kind + r"_END -->)", re.S)
    u2, cnt = pat.subn(lambda m: m.group(1) + "\n" + xml + "\n" + indent + m.group(2), u)
    return u2, cnt

if args.write:
    u = open(args.write).read()
    done = []
    if args.target in ("both", "collision"):
        u, c1 = replace_block(u, "COLLISION", coll_xml, "    ")
        if c1 > 1: sys.exit(f"{tag}_COLLISION isaret cifti {c1} kez bulundu (tam 1 olmali)")
        if c1 == 1: done.append(f"{len(boxes)} collision")
        elif args.target == "collision": sys.exit(f"{args.write} icinde {tag}_COLLISION_BEGIN/END yok")
    if args.target in ("both", "buoyancy"):
        u, c2 = replace_block(u, "BUOYANCY", buoy_xml(u), "      ")
        if c2 > 1: sys.exit(f"{tag}_BUOYANCY isaret cifti {c2} kez bulundu (tam 1 olmali)")
        if c2 == 1: done.append(f"{len(boxes)} VRX buoyancy")
        elif args.target == "buoyancy": sys.exit(f"{args.write} icinde {tag}_BUOYANCY_BEGIN/END yok")
    if not done:
        sys.exit(f"{args.write} icinde {tag}_COLLISION ya da {tag}_BUOYANCY isaretleri yok")
    open(args.write, "w").write(u)
    print(f"\n{args.write} guncellendi: " + ", ".join(done) + " elemani.")
else:
    print("\n" + coll_xml)
