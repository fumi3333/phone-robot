"""AE86 スマホ固定治具 v2.5：build123d で同じ形を作り、写真から起こした車体との食い込みを検査して書き出す。"""
import json
import sys
from pathlib import Path

import numpy as np
import trimesh
from build123d import (Axis, Cylinder, Edge, Face, Plane, Pos, Vector, Wire, export_step,
                       export_stl, extrude, fillet)

OUT = Path(__file__).resolve().parent
sys.path.insert(0, str(OUT / "Fusion360_Script" / "RCPhoneMount_v2_5"))
import mount_v2_5_geometry as G
sys.path.insert(0, str(OUT / "measure_v2_5"))
from car_from_photos import parts


def face(loops, to3d):
    wires = []
    for lp in loops:
        ed = []
        for s in G.rounded(lp):
            p = [Vector(*to3d(*q)) for q in s[1:]]
            ed.append(Edge.make_line(*p) if s[0] == "L" else Edge.make_three_point_arc(*p))
        wires.append(Wire(ed))
    return Face(wires[0], wires[1:])


def build():
    t = G.X_OUT - G.X_IN
    body = None
    for x0 in (G.X_IN, -G.X_OUT):
        f = face(G.SIDE, lambda y, z: (x0, y, z))
        s = extrude(f, amount=t, dir=(1, 0, 0))
        body = s if body is None else body + s
    items = [(pl, lp, start, ln) for n, pl, loops, start, ln in G.CROSS for lp in ([[q] for q in loops] if n.endswith("_Multi") else [loops])]
    for pl, loops, start, ln in items:
        if pl == "XY":
            s = extrude(face(loops, lambda x, y: (x, y, start)), amount=ln, dir=(0, 0, 1))
        elif pl == "YZ":
            s = extrude(face(loops, lambda y, z: (start, y, z)), amount=ln, dir=(1, 0, 0))
        else:
            s = extrude(face(loops, lambda x, z: (x, start, z)), amount=ln, dir=(0, 1, 0))
        body = body + s
    for x, y, r in G.HOLES:
        body = body - Pos(x, y, G.TOP - 2.5) * Cylinder(r, 12)
    for lp in G.POCKET:
        body = body - extrude(face([lp], lambda x, y: (x, y, G.BOSS_TOP - 1)), amount=G.POCKET_H + 1, dir=(0, 0, 1))
    for x, y, r in G.PINS:
        body = body + Pos(x, y, G.CASE_TOP - G.PIN_L / 2 + 0.5) * Cylinder(r, G.PIN_L + 1)
    body = body.clean()
    edges = [e for e in body.edges() if all(abs(abs(e.position_at(k).X) - G.X_OUT) < 1e-4 for k in (0, .5, 1))]
    return fillet(edges, G.EDGE_R)


def overlap(a, b):
    r = a.intersect(b)
    if r is None:
        return []
    r = r if isinstance(r, list) else [r]
    return [s for x in r for s in x.solids() if s.volume > 1e-3]


def main():
    m = build()
    assert len(m.solids()) == 1, len(m.solids())
    m = m.solids()[0]
    assert m.is_valid
    bb = m.bounding_box()
    print("volume cm3 %.3f" % (m.volume / 1000), "bbox", [round(v, 2) for v in (*bb.min, *bb.max)])
    for n, c in parts().items():
        v = sum(h.volume for h in overlap(m, c))
        if v:
            print("食い込み", n, round(v, 1), [[round(q, 1) for q in (*h.bounding_box().min, *h.bounding_box().max)] for h in overlap(m, c)])
    export_step(m, str(OUT / "rc_phone_mount_v2_5_solid.step"))
    export_stl(m, str(OUT / "rc_phone_mount_v2_5_solid.stl"), tolerance=0.05, angular_tolerance=0.2)
    f = m.rotate(Axis.X, 180)
    fb = f.bounding_box()
    f = f.translate((0, -fb.min.Y, -fb.min.Z))
    export_stl(f, str(OUT / "rc_phone_mount_v2_5_print_ready.stl"), tolerance=0.05, angular_tolerance=0.2)
    for n in ("solid", "print_ready"):
        k = trimesh.load_mesh(str(OUT / f"rc_phone_mount_v2_5_{n}.stl"))
        print(n, len(k.faces), "watertight", k.is_watertight, "winding", k.is_winding_consistent,
              "bodies", k.body_count, "extents", np.round(k.extents, 2), "euler", k.euler_number)


if __name__ == "__main__":
    main()
