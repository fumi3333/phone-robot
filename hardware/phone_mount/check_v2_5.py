"""v2.5 の検査。引数: gap（車体とのすき間） / lift（真上から降ろす時の当たり） / shift（位置が±1.5mmずれた時） / corner（鋭い内角） / v24（v2.4の食い込み）
車体は写真から起こした measure_v2_5/car_from_photos.py を使う。"""
import sys
from pathlib import Path
from build123d import Box, GeomType, Pos, import_step
D = Path(__file__).resolve().parent
sys.path.insert(0, str(D / "measure_v2_5"))
from car_from_photos import parts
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
m = load("rc_phone_mount_v2_4_solid.step" if mode == "v24" else "rc_phone_mount_v2_5_solid.step")
if mode == "v24":
    print("v2.4 の食い込み mm3", hits(m))
if mode == "gap":
    for n, c in CAR.items():
        print(n, round(m.distance_to(c), 2), "mm")
    for w, t in ((77.2, 7.9), (81, 12)):
        ph = Pos(0, 45.5, 48 + w / 2) * Box(162.4, t, w)
        print("スマホ", w, t, "食い込み", round(sum(h.volume for h in overlap(m, ph)), 2), "/ 車体と", {k: v for k, v in hits(ph).items()})
if mode == "lift":
    for d in (1, 3, 6, 10, 15, 20, 30):
        print("持ち上げ", d, hits(Pos(0, 0, d) * m, (MOVABLE,)))
if mode == "shift":
    for dx, dy in ((1.5, 0), (-1.5, 0), (0, 1.5), (0, -1.5)):
        print("ずれ", dx, dy, hits(Pos(dx, dy, 0.05) * m, (MOVABLE,)))
if mode == "corner":
    import numpy as np, trimesh
    for v in ("v2_4", "v2_5"):
        k = trimesh.load_mesh(str(D / f"rc_phone_mount_{v}_solid.stl"))
        a = np.degrees(k.face_adjacency_angles)
        bad = (~k.face_adjacency_convex) & (a > 20)
        e = k.vertices[k.face_adjacency_edges[bad]]
        ln = np.linalg.norm(e[:, 0] - e[:, 1], axis=1)
        print(v, "20度以上折れた内角の辺の合計", round(ln.sum(), 1), "mm")
        if v == "v2_5":
            for l, q, g in sorted(zip(ln, e, a[bad]), key=lambda t: -t[0])[:24]:
                print("  ", round(l, 1), round(g), np.round(q, 1).tolist())
    print("円筒面の半径", sorted({round(f.radius, 2) for f in m.faces() if f.geom_type == GeomType.CYLINDER}))
