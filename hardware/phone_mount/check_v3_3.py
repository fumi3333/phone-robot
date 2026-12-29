"""v3.3 の検査。引数: gap（車体とのすき間） / phone（差し込みと抜け） / tyre（タイヤ・車軸） / lift（真上から降ろす時の当たり） / shift（位置が±1.5mmずれた時） / corner（鋭い内角）
車体は写真から起こした measure_v2_5/car_v3_3.py を使う。"""
import sys
from pathlib import Path
from build123d import Box, GeomType, Pos, import_step
D = Path(__file__).resolve().parent
sys.path.insert(0, str(D / "measure_v2_5"))
from car_v3_3 import parts
CAR = parts()
MOVABLE = "赤い基板（動かせる）"

def overlap(a, b):
    r = a.intersect(b)
    r = [] if r is None else (r if isinstance(r, list) else [r])
    return [s for x in r for s in x.solids() if s.volume > 1e-3]

def hits(m, skip=()):
    return {n: round(sum(h.volume for h in o), 1) for n, c in CAR.items() if n not in skip for o in [overlap(m, c)] if o}

mode = sys.argv[1]
load = lambda n: import_step(str(D / n)).solids()[0]
m = load("rc_phone_mount_v3_3_solid.step")
if mode == "gap":
    for n, q in CAR.items():
        print(n, round(m.distance_to(q), 2), "mm")
if mode == "phone":   # 四角い箱で代用。横から差す途中と、上・前・後ろへ動いた時にどこで止まるか
    from build123d import Axis, fillet
    for w, t in ((77.2, 7.9), (80, 10), (84, 14)):
        ph = Box(162.4, t, w); ph = fillet(ph.edges().filter_by(Axis.X), 2)
        y0 = 43.5; v = lambda dx=0, dy=0, dz=0: round(sum(h.volume for h in overlap(m, Pos(dx, y0 + dy, 42.05 + w / 2 + dz) * ph)), 1)
        print("スマホ", w, t, "差す途中", {d: v(d) for d in (0, 40, 80, 120)}, "車体", {d: hits(Pos(d, y0, 42.05 + w / 2) * ph) for d in (0, 80)},
              "動ける量 上 %.1f 前後 ±%.1f" % (85 - w, (15 - t) / 2), "それを1mm超えた時の食い込み", v(dz=86 - w), v(dy=(15 - t) / 2 + 1), v(dy=-(15 - t) / 2 - 1))
if mode == "tyre":    # 写真で測った後輪：内側の面 X±39.7、直径40.5、中心 Y29 Z5.5。誤差2mmを引いた大きさでも見る
    from build123d import Cylinder, Rot
    for nm, inn, r in (("測った値", 40.5, 20.65), ("2mm太く見た時", 38.5, 22.65)):
        print("後輪", nm, [round(m.distance_to(Pos(s * (inn + 8), 29.6, 5.6) * Rot(0, 90, 0) * Cylinder(r, 16)), 2) for s in (-1, 1)], "車軸", round(m.distance_to(Pos(0, 29.6, 5.6) * Rot(0, 90, 0) * Cylinder(3.6, 90)), 1))
    import math
    for a in (-30, 0, 30):
        print("前輪 切れ角", a, [round(m.distance_to(Pos(s * 44.9, 188.2, 5.6) * Rot(0, 0, a) * Rot(0, 90, 0) * Cylinder(20.9, 18.9)), 1) for s in (-1, 1)])
if mode == "lift":
    for d in (1, 3, 6, 10, 15, 20, 30):
        print("持ち上げ", d, hits(Pos(0, 0, d) * m, (MOVABLE,)))
if mode == "shift":
    for dx, dy in ((1.5, 0), (-1.5, 0), (0, 1.5), (0, -1.5)):
        print("ずれ", dx, dy, hits(Pos(dx, dy, 0.05) * m, (MOVABLE,)))
if mode == "corner":
    import numpy as np, trimesh
    for v in ("v3_2", "v3_3"):
        k = trimesh.load_mesh(str(D / f"rc_phone_mount_{v}_solid.stl"))
        a = np.degrees(k.face_adjacency_angles)
        bad = (~k.face_adjacency_convex) & (a > 20)
        e = k.vertices[k.face_adjacency_edges[bad]]
        ln = np.linalg.norm(e[:, 0] - e[:, 1], axis=1)
        print(v, "20度以上折れた内角の辺の合計", round(ln.sum(), 1), "mm")
        if v == "v3_3":
            for l, q, g in sorted(zip(ln, e, a[bad]), key=lambda t: -t[0])[:24]:
                print("  ", round(l, 1), round(g), np.round(q, 1).tolist())
    print("円筒面の半径", sorted({round(f.radius, 2) for f in m.faces() if f.geom_type == GeomType.CYLINDER}))
