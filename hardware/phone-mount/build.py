"""86用スマホ固定台（2部品）。寸法はmm。P を直して実行すると STEP / STL を作り直す。
座標: X=車の右、Y=前、Z=上。原点=中央の黒い箱のネジ2本の中点・箱の上面。
必要: pip install cadquery trimesh matplotlib
"""
import math, sys
from pathlib import Path
import cadquery as cq

P = dict(
    # --- 実測して直す値（今は写真からの推定） ---
    box_screw_pitch=42.0,   # 箱の上面ネジ2本の中心間
    box_screw_slot=12.0,    # 上の推定ずれを吸収する長穴の動き幅（両端合計）
    box_screw_d=3.4,        # 箱のネジが通る穴
    # --- Galaxy Note 10+（Samsung公表 162.3 x 77.2 x 7.9） ---
    phone_l=162.3, phone_h=77.2, phone_t=7.9,
    gap=2.6,                # 前後のすき間。薄いゴムシートを貼る分
    # --- 台 ---
    rail_w=68.0, rail_front=10.0, rail_back=-146.0, rail_t=5.0,
    phone_y=-120.0,         # 受け皿の後ろ端の初期位置
    foot_w=60.0, foot_l=52.0, foot_t=5.0,
    tray_x0=-76.0, tray_x1=72.0, tray_t=4.0, pad=3.0,
    btn_x0=-55.0, btn_x1=20.0,  # ボタンを押さないよう床を下げる範囲（位置は推定）
    wall_t=4.0, wall_h=32.0, lip_t=3.0, lip_h=5.0,
    band_x=(-12.0, 50.0), band_w=8.0,
    m3=3.4,
)
p = P

def box(x0, x1, y0, y1, z0, z1):
    return cq.Workplane("XY").box(x1-x0, y1-y0, z1-z0, centered=False).translate((x0, y0, z0))

def cyl(x, y, z0, z1, d):
    return cq.Workplane("XY").center(x, y).circle(d/2).extrude(z1-z0).translate((0, 0, z0))

def slot(x, y, length, d, ang, z0, z1):
    return (cq.Workplane("XY").center(x, y).slot2D(length+d, d, ang)
            .extrude(z1-z0).translate((0, 0, z0)))

def rail():
    w = p["rail_w"]/2; t = p["rail_t"]
    r = box(-w, w, p["rail_back"], p["rail_front"], 0, t).edges("|Z").fillet(5)
    for s in (-1, 1):
        r = r.cut(slot(s*p["box_screw_pitch"]/2, 0, p["box_screw_slot"], p["box_screw_d"], 0, -1, t+1))
        r = r.cut(slot(s*18, -90, 60, p["m3"], 90, -1, t+1))      # 受け台の前後調整
    for x in (-27, -9, 9, 27):                                     # 後ろの高さ調整ネジ
        r = r.cut(cyl(x, -134, -1, t+1, p["m3"]))
    return r

def cradle():
    """局所座標: Y=0 が後ろ端、Z=0 が台の上面。"""
    ft = p["foot_t"]; z0 = ft; z1 = ft + p["tray_t"]; zp = z1 + p["pad"]
    y1 = p["lip_t"]; y2 = y1 + p["phone_t"] + p["gap"]; y3 = y2 + p["wall_t"]
    x0, x1 = p["tray_x0"], p["tray_x1"]
    c = box(-p["foot_w"]/2, p["foot_w"]/2, 0, p["foot_l"], 0, ft)
    c = c.union(box(x0, x1, 0, y3, z0, z1))                        # 床
    c = c.union(box(x0, p["btn_x0"], 0, y3, z1, zp)).union(box(p["btn_x1"], x1, 0, y3, z1, zp))
    c = c.union(box(x0, x1, y2, y3, z0, zp + p["wall_h"]))         # 前壁（カメラより下で止める）
    c = c.union(box(x0, x1, 0, y1, z0, zp + p["lip_h"]))           # 画面側の縁
    for x in (-28, 24.5):                                          # 三角リブ
        rib = (cq.Workplane("YZ").polyline([(y3-1, ft-1), (p["foot_l"]-2, ft-1), (y3-1, zp+24)])
               .close().extrude(3.5).translate((x, 0, 0)))
        c = c.union(rib)
    for bx in p["band_x"]:                                         # 輪ゴムの溝（床の下と前後の角）
        h = p["band_w"]/2
        if abs(bx) + h > p["foot_w"]/2:
            c = c.cut(box(bx-h, bx+h, -1, y3+1, z0-1, z0+1.5))
        else:                                                      # 足の上はトンネルにする
            c = c.cut(box(bx-h, bx+h, -1, y3+1, z0-1.0, z0+1.5))
    for sx in (-18, 18):
        for y in (27, 43):
            c = c.cut(cyl(sx, y, -1, ft+1, p["m3"]))
    return c, dict(zp=zp, y1=y1, y2=y2, y3=y3)

def phone(m):
    y = m["y2"] - p["gap"]/2 - p["phone_t"]
    return box(-p["phone_l"]/2, p["phone_l"]/2, y, y+p["phone_t"], m["zp"], m["zp"]+p["phone_h"])

def checks(c, r, m):
    out = {}
    out["cradle_solids"] = c.solids().size(); out["rail_solids"] = r.solids().size()
    out["cradle_valid"] = c.val().isValid(); out["rail_valid"] = r.val().isValid()
    vol = lambda a, b: sum(s.Volume() for s in a.intersect(b).solids().vals())
    out["phone_x_cradle_mm3"] = round(vol(c, phone(m)), 3)
    # カメラ群の推定範囲（端から8-55、上辺から5-35）の前に台が無いか。前へ60mm、30度広げて見る
    L, H = p["phone_l"]/2, p["phone_h"]
    cx = (-L+8 + -L+55)/2; cz = m["zp"] + H - 20; d = 60; g = d*math.tan(math.radians(30))
    fr = (cq.Workplane("XZ", origin=(cx, m["y2"]-p["gap"]/2, cz)).rect(47, 30)
          .workplane(offset=-d).rect(47+2*g, 30+2*g).loft())
    fr = fr.intersect(box(-200, 200, -50, 200, m["zp"]-7, 300))
    out["camera_view_blocked_mm3"] = round(vol(c, fr), 1)
    btn = box(p["btn_x0"]+.1, p["btn_x1"]-.1, m["y1"]+.1, m["y2"]-.1, m["zp"]-p["pad"]+.1, m["zp"])
    out["button_zone_hit_mm3"] = round(vol(c, btn), 3)
    out["usb_end_clear_mm"] = round(L - p["tray_x1"], 1)
    for n, s in (("cradle", c), ("rail", r)):
        b = s.val().BoundingBox()
        out[n+"_size"] = tuple(round(v, 1) for v in (b.xlen, b.ylen, b.zlen))
        out[n+"_PLA_solid_g"] = round(s.val().Volume()*1.24e-3, 1)
    return out

if __name__ == "__main__":
    here = Path(sys.argv[1]) if len(sys.argv) > 1 else Path(__file__).parent
    r = rail(); c, m = cradle()
    res = checks(c, r, m)
    for k, v in res.items(): print(k, v)
    T = (0, p["phone_y"], p["rail_t"])
    a = cq.Assembly(name="phone_mount_86")
    a.add(r, name="rail", color=cq.Color(.35, .35, .38))
    a.add(c.translate(T), name="cradle", color=cq.Color(.9, .45, .1))
    a.add(phone(m).translate(T), name="note10plus_dummy", color=cq.Color(.2, .4, .8, .5))
    a.save(str(here/"phone_mount_86_assembly.step"))
    for n, s in (("rail", r), ("cradle", c)):
        cq.exporters.export(s, str(here/f"{n}.step"))
        cq.exporters.export(s, str(here/f"{n}.stl"), tolerance=.05, angularTolerance=.2)
    cq.exporters.export(phone(m).translate(T), str(here/"_phone.stl"))
    cq.exporters.export(c.translate(T), str(here/"_cradle_pos.stl"))
    import trimesh, numpy as np, matplotlib; matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection
    for n in ("rail", "cradle"):
        t = trimesh.load(here/f"{n}.stl"); print(n, "stl_watertight", t.is_watertight)
    fig = plt.figure(figsize=(15, 6.5))
    for i, (el, az, ph, ti) in enumerate([(22, 55, True, "front view (camera side)"), (25, -60, True, "rear view (screen side)"), (28, 50, False, "without phone")]):
        ax = fig.add_subplot(1, 3, i+1, projection="3d", proj_type="ortho")
        fs, cs = [], []
        for f, col in (("rail.stl", (.45, .45, .5)), ("_cradle_pos.stl", (.95, .5, .12)), ("_phone.stl", (.35, .55, .9))):
            if f == "_phone.stl" and not ph: continue
            t = trimesh.load(here/f).subdivide_to_size(4); l = np.array([.3, .4, .85]) if az > 0 else np.array([.3, -.5, .8])
            s = .55+.45*np.clip(t.face_normals @ (l/np.linalg.norm(l)), 0, 1)
            fs.append(t.triangles); cs.append(np.clip(np.outer(s, col), 0, 1))
        ax.add_collection3d(Poly3DCollection(np.concatenate(fs), facecolors=np.concatenate(cs), edgecolor="none"))
        ax.set_xlim(-85, 85); ax.set_ylim(-150, 20); ax.set_zlim(-10, 100); ax.set_box_aspect((170, 170, 110), zoom=1.35)
        ax.view_init(el, az); ax.set_axis_off(); ax.set_title(ti)
    plt.tight_layout(); plt.savefig(here/"preview.png", dpi=110)
    for f in ("_phone.stl", "_cradle_pos.stl"): (here/f).unlink()
