"""86用スマホ固定台（1部品）。寸法はmm。P を直して実行すると STEP / STL / 図を作り直す。
座標: X=車の右、Y=前、Z=上。原点=中央の箱のボス2本の中点・ボスの上面。
車体の寸法は measure/photo_measure.py が写真から割り出した値（CAR）。
必要: pip install cadquery trimesh matplotlib
"""
import math, sys
from pathlib import Path
import cadquery as cq

CAR = dict(  # 写真測量の結果。±は measure/ の出力を参照
    boss_pitch=36.4, board=(-26, 27, -26.4, 13.7, -1.1),
    gear=(-18, 18, -65, -42, -2.0), bracket=(-14, 13.5, -59.4, -48.1, -0.6),
    mid_hole=(25.2, -61.5, -18.4), pad=(-22.9, 17.6, -71.8, -92.5, 17.4, 11.5),
    tyre_d=40.3, axle_y=-75.2, axle_z=-31.6, ground=-51.8,
)
P = dict(
    boss_pitch=36.4, boss_slot=3.0, boss_d=3.2, head_d=7.0, head_floor=2.5,
    phone_l=162.3, phone_h=77.2, phone_t=7.9, gap=2.6,   # Galaxy Note 10+（Samsung公表値）
    base_w=60.0, base_front=14.0, base_t=4.0,
    back=69.5, tray_l=76.0, tray_r=72.0, pad_h=3.0, btn_l=55.0, btn_r=20.0,
    wall_t=4.0, wall_h=32.0, lip_t=3.0, lip_h=5.0,
    rib_t=3.5, rib_len=30.0, rib_h=24.0,
    band_w=8.0, band_1=-12.0, band_2=50.0, mid_x=25.2, mid_y=61.5, m3=3.4,
)
p = P
Y0 = -p["back"]; Y1 = Y0+p["lip_t"]; Y2 = Y1+p["phone_t"]+p["gap"]; Y3 = Y2+p["wall_t"]
T = p["base_t"]; ZP = T+p["pad_h"]

def box(x0, x1, y0, y1, z0, z1):
    return cq.Workplane("XY").box(x1-x0, y1-y0, z1-z0, centered=False).translate((x0, y0, z0))
def cyl(x, y, z0, z1, d):
    return cq.Workplane("XY").center(x, y).circle(d/2).extrude(z1-z0).translate((0, 0, z0))
def slot(x, y, l, d, z0, z1):
    return cq.Workplane("XY").center(x, y).slot2D(l+d, d).extrude(z1-z0).translate((0, 0, z0))

def mount():
    w = p["base_w"]/2; l, r = -p["tray_l"], p["tray_r"]
    m = box(-w, w, Y0, p["base_front"], 0, T).union(box(l, r, Y0, Y3, 0, T))
    m = m.union(box(l, -p["btn_l"], Y0, Y3, T, ZP)).union(box(p["btn_r"], r, Y0, Y3, T, ZP))
    m = m.union(box(l, r, Y2, Y3, 0, ZP+p["wall_h"])).union(box(l, r, Y0, Y1, 0, ZP+p["lip_h"]))
    for x in (-w, w-p["rib_t"]):
        m = m.union(cq.Workplane("YZ").polyline([(Y3-1, T-1), (Y3+p["rib_len"], T-1), (Y3+p["rib_len"], T), (Y3-1, ZP+p["rib_h"])]).close().extrude(p["rib_t"]).translate((x, 0, 0)))
    for s in (-1, 1):
        x = s*p["boss_pitch"]/2
        m = m.cut(slot(x, 0, p["boss_slot"], p["boss_d"], -1, T+1)).cut(slot(x, 0, p["boss_slot"], p["head_d"], p["head_floor"], T+1))
        m = m.cut(cyl(s*p["mid_x"], -p["mid_y"], -1, ZP+1, p["m3"])).cut(cyl(s*p["mid_x"], -p["mid_y"], 2, ZP+1, 7))
        for y in (-49.5, -18):                                     # ESP32 を結束バンドで留める穴
            m = m.cut(box(s*20-2.5, s*20+2.5, y, y+2, -1, T+1))
    m = m.cut(box(-9, 9, -9, 9, -1, T+1))                          # 配線を箱へ落とす窓
    h = p["band_w"]/2
    for b in (p["band_1"], p["band_2"]):                           # 輪ゴムの溝（底面）と通し穴
        m = m.cut(box(b-h, b+h, Y0-1, Y3, -1, 1.5))
    b = p["band_1"]
    return m.cut(box(b-h, b+h, Y3, Y3+3.5, -1, T+1))

def phone():
    y = Y1+p["gap"]/2
    return box(-p["phone_l"]/2, p["phone_l"]/2, y, y+p["phone_t"], ZP, ZP+p["phone_h"])

def car():
    c = {}; b = CAR["board"]; g = CAR["gear"]; k = CAR["bracket"]; d = CAR["pad"]
    c["box"] = box(b[0], b[1], b[2], b[3], -20, b[4])
    for i, s in enumerate((-1, 1)): c["boss%d" % i] = cyl(s*CAR["boss_pitch"]/2, 0, -5, 0, 5.4)
    c["gear"] = box(g[0], g[1], g[2], g[3], -20, g[4]).union(box(-30, 29, -90, -41, -30, CAR["mid_hole"][2]))
    c["bracket"] = box(k[0], k[1], k[2], k[3], -3, k[4])
    c["pad"] = (cq.Workplane("YZ").polyline([(d[2], d[4]-4), (d[2], d[4]), (d[3], d[5]), (d[3], d[5]-4)]).close().extrude(d[1]-d[0]).translate((d[0], 0, 0)))
    for i, (x, y) in enumerate(((-54, CAR["axle_y"]), (37, CAR["axle_y"]), (-54, 78), (37, 78))):
        c["tyre%d" % i] = cq.Workplane("YZ").center(y, CAR["axle_z"]).circle(CAR["tyre_d"]/2).extrude(17).translate((x, 0, 0))
    c["floor"] = box(-45, 45, -100, 120, -40, -33)
    return c

vol = lambda a, b: sum(s.Volume() for s in a.intersect(b).solids().vals())
def checks(m):
    o = {"solids": m.solids().size(), "valid": m.val().isValid(), "volume_mm3": round(m.val().Volume(), 1)}
    b = m.val().BoundingBox(); o["size"] = tuple(round(v, 1) for v in (b.xlen, b.ylen, b.zlen)); o["PLA_g"] = round(m.val().Volume()*1.24e-3, 1)
    ph = phone(); C = car()
    o["phone_x_mount"] = round(vol(m, ph), 2)
    o["car_x_mount"] = {k: round(vol(m, v), 1) for k, v in C.items() if vol(m, v) > 0}
    o["car_x_phone"] = {k: round(vol(ph, v), 1) for k, v in C.items() if vol(ph, v) > 0}
    o["gap_to_car"] = {k: round(m.val().distance(C[k].val()), 1) for k in ("gear", "bracket", "pad", "tyre0", "tyre1")}
    L, H = p["phone_l"]/2, p["phone_h"]; cx = -L+31.5; cz = ZP+H-20; d = 100; g = d*math.tan(math.radians(30))
    fr = (cq.Workplane("XZ", origin=(cx, Y2-p["gap"]/2, cz)).rect(47, 30).workplane(offset=-d).rect(47+2*g, 30+2*g).loft())
    o["camera_blocked"] = round(vol(m, fr) + sum(vol(v, fr) for v in C.values()), 1)
    btn = box(-p["btn_l"]+.1, p["btn_r"]-.1, Y1+.1, Y2-.1, T+.1, ZP); o["button_zone_hit"] = round(vol(m, btn), 2)
    o["phone_cg_above_ground"] = round(ZP+H/2-CAR["ground"], 1)
    return o

if __name__ == "__main__":
    here = Path(sys.argv[1]) if len(sys.argv) > 1 else Path(__file__).parent
    m = mount(); ph = phone()
    for k, v in checks(m).items(): print(k, v)
    a = cq.Assembly(name="phone_mount_86")
    a.add(m, name="mount", color=cq.Color(.9, .45, .1)); a.add(ph, name="note10plus_dummy", color=cq.Color(.2, .4, .8, .5))
    for k, v in car().items(): a.add(v, name="car_"+k, color=cq.Color(.25, .25, .28))
    a.save(str(here/"phone_mount_86_assembly.step"))
    cq.exporters.export(m, str(here/"mount.step")); cq.exporters.export(m, str(here/"mount.stl"), tolerance=.05, angularTolerance=.2)
    import trimesh, numpy as np, matplotlib; matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection
    print("stl_watertight", trimesh.load(here/"mount.stl").is_watertight)
    def mesh(s):
        v, f = s.val().tessellate(.3, .3); return trimesh.Trimesh([q.toTuple() for q in v], f)
    parts = [(mesh(m), (.97, .52, .12), 1)]+[(mesh(ph), (.35, .55, .9), 2)]+[(mesh(v), (.42, .42, .47), 0) for v in car().values()]
    fig = plt.figure(figsize=(15, 6.5))
    for i, (el, az, show, ti) in enumerate([(24, 50, True, "front (camera side)"), (24, -125, True, "rear (screen side)"), (38, 50, False, "without phone")]):
        ax = fig.add_subplot(1, 3, i+1, projection="3d", proj_type="ortho"); fs, cs = [], []
        e, z = math.radians(el), math.radians(az); l = np.array([math.cos(e)*math.cos(z)*.5+.2, math.cos(e)*math.sin(z), .8]); l /= np.linalg.norm(l)
        for t, col, kind in parts:
            if kind == 2 and not show: continue
            t = t.subdivide_to_size(3.5); fs.append(t.triangles); cs.append(np.clip(np.outer(.5+.5*np.clip(t.face_normals@l, 0, 1), col), 0, 1))
        ax.add_collection3d(Poly3DCollection(np.concatenate(fs), facecolors=np.concatenate(cs), edgecolor="none"))
        ax.set_xlim(-85, 85); ax.set_ylim(-105, 125); ax.set_zlim(-52, 88); ax.set_box_aspect((170, 230, 140), zoom=1.4)
        ax.view_init(el, az); ax.set_axis_off(); ax.set_title(ti)
    plt.tight_layout(); plt.savefig(here/"preview.png", dpi=110)
