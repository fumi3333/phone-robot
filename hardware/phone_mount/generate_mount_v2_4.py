"""
AE86 (Jozen 1/16) Smartphone Mount v2.4 - B-Rep Solid Generator (build123d)
Truss Braces + Protective ESP32 Arch (inner Z=66mm) + Ribbed Forward Runners (Y=60..158mm)
Exports:
  1. rc_phone_mount_v2_4_solid.step
  2. rc_phone_mount_v2_4_solid.stl
  3. rc_phone_mount_v2_4_print_ready.stl
  4. rc_mount_v2_4_with_chassis.png (4-view assembly & clearance check with AE86 chassis twin)
"""
from pathlib import Path
import numpy as np
import trimesh
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import matplotlib.font_manager as fm
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
from build123d import (
    Align, Axis, Box, BuildPart, BuildSketch, Cylinder, Locations, Mode, Plane,
    Polygon, RectangleRounded, chamfer, export_step, export_stl, extrude,
)

OUT = Path(__file__).resolve().parent
FONT_PATH = r"C:\Windows\Fonts\meiryob.ttc"
jp = fm.FontProperties(fname=FONT_PATH)
plt.rcParams["axes.unicode_minus"] = False

def build_v2_4():
    W, D, H = 68.0, 63.0, 116.0
    WALL, CAP, R_OUT = 3.0, 4.0, 4.5
    SLOT_Y0, SLOT_Y1, SLOT_Z0, SLOT_Z1, SHELF_T = 23.5, 38.5, 35.0, 112.0, 5.0
    AX_Y0, AX_Y1, AX_H = 10.0, 48.0, 30.0
    NOTCH_W, NOTCH_H = 50.0, 68.0
    FOOT_H = 2.5

    RUN_Y0, RUN_Y1, RUN_W, RUN_Z0, RUN_Z1 = 60.0, 158.0, 8.0, 28.0, 34.0
    RIB_W, RIB_Z1 = 2.5, 40.0
    TRUSS_T = 6.0
    ARCH_Y0, ARCH_Y1 = 90.0, 115.0

    with BuildPart() as part:
        # 1. Rear tower
        with BuildSketch(Plane.XY):
            with Locations((0, D / 2.0)):
                RectangleRounded(W, D, R_OUT)
        extrude(amount=H)
        chamfer(part.faces().sort_by(Axis.Z)[-1].edges(), length=0.9)

        # 2. Inner cavity
        with BuildSketch(Plane.XY):
            with Locations((0, D / 2.0)):
                RectangleRounded(W - 2*WALL, D - 2*WALL, max(0.8, R_OUT - WALL))
        extrude(amount=H - CAP, mode=Mode.SUBTRACT)

        # 3. Rear flat foot Z=0..2.5 (Y=46..61.5)
        with Locations((0, (46.0 + D - WALL*0.5)/2.0, 0)):
            Box(W - WALL, D - WALL*0.5 - 46.0, FOOT_H, align=(Align.CENTER, Align.CENTER, Align.MIN), mode=Mode.ADD)

        # 4a. Phone slot Y=23.5..38.5 Z=35..112
        with BuildSketch(Plane.YZ):
            with Locations(((SLOT_Y0 + SLOT_Y1)/2.0, (SLOT_Z0 + SLOT_Z1)/2.0)):
                RectangleRounded(SLOT_Y1 - SLOT_Y0, SLOT_Z1 - SLOT_Z0, 2.0)
        extrude(amount=W/2.0 + 4.0, both=True, mode=Mode.SUBTRACT)

        # 4b. Rear tire/axle notch Y=10..48 Z=0..30
        with BuildSketch(Plane.YZ):
            with Locations(((AX_Y0 + AX_Y1)/2.0, (AX_H - 2.0)/2.0)):
                RectangleRounded(AX_Y1 - AX_Y0, AX_H + 2.0, 2.0)
        extrude(amount=W/2.0 + 4.0, both=True, mode=Mode.SUBTRACT)

        # 4c. Phone shelf Z=30..35
        with Locations((0, (SLOT_Y0 + SLOT_Y1)/2.0, SLOT_Z0 - SHELF_T/2.0)):
            Box(W - WALL, SLOT_Y1 - SLOT_Y0, SHELF_T, align=(Align.CENTER, Align.CENTER, Align.CENTER), mode=Mode.ADD)

        # 5. Rear 2-hole protrusion notch W=50 H=68
        with Locations((0, WALL/2.0, NOTCH_H/2.0 - 1.0)):
            Box(NOTCH_W, WALL + 4.0, NOTCH_H + 2.0, align=(Align.CENTER, Align.CENTER, Align.CENTER), mode=Mode.SUBTRACT)

        # 6. Top expansion holes (4x M3 + 1x 1/4")
        cy, hz, hd = D/2.0, H - CAP/2.0, CAP + 4.0
        for dx, dy in [(-12,-12),(12,-12),(-12,12),(12,12)]:
            with Locations((dx, cy+dy, hz)):
                Cylinder(radius=1.7, height=hd, align=(Align.CENTER, Align.CENTER, Align.CENTER), mode=Mode.SUBTRACT)
        with Locations((0, cy, hz)):
            Cylinder(radius=3.25, height=hd, align=(Align.CENTER, Align.CENTER, Align.CENTER), mode=Mode.SUBTRACT)

        # 7. Forward ribbed runners (Y=60..158, Z=28..34 + outer rib Z=34..40)
        for sx in (-1.0, 1.0):
            cx_run = sx * (W/2.0 - RUN_W/2.0)
            with Locations((cx_run, (RUN_Y0+RUN_Y1)/2.0, (RUN_Z0+RUN_Z1)/2.0)):
                Box(RUN_W, RUN_Y1-RUN_Y0, RUN_Z1-RUN_Z0, align=(Align.CENTER, Align.CENTER, Align.CENTER), mode=Mode.ADD)
            cx_rib = sx * (W/2.0 - RIB_W/2.0)
            with Locations((cx_rib, (RUN_Y0+RUN_Y1)/2.0, (RUN_Z1+RIB_Z1)/2.0)):
                Box(RIB_W, RUN_Y1-RUN_Y0, RIB_Z1-RUN_Z1, align=(Align.CENTER, Align.CENTER, Align.CENTER), mode=Mode.ADD)

        # 8. Triangular diagonal truss braces
        for sx in (-1.0, 1.0):
            x_in = sx * (W/2.0 - TRUSS_T) if sx > 0 else -W/2.0
            with BuildSketch(Plane.YZ.offset(x_in)):
                Polygon([(59.0, 92.0), (63.0, 100.0), (152.0, 34.0), (141.0, 34.0)], align=None)
            extrude(amount=TRUSS_T, mode=Mode.ADD)

        # 9. Curved ESP32 protective arch (flush X=±34, legs down to Z=33, inner apex Z=66, outer apex Z=70)
        with BuildSketch(Plane.XZ.offset(-ARCH_Y0)):
            pts_out = [(34.0, 33.0)]
            for a in np.linspace(0, np.pi, 36):
                pts_out.append((34.0*np.cos(a), 36.0 + 34.0*np.sin(a)))
            pts_out.append((-34.0, 33.0))
            pts_out.append((-30.0, 33.0))
            for a in np.linspace(np.pi, 0, 36):
                pts_out.append((30.0*np.cos(a), 36.0 + 30.0*np.sin(a)))
            pts_out.append((30.0, 33.0))
            Polygon(pts_out, align=None)
        extrude(amount=-(ARCH_Y1 - ARCH_Y0), mode=Mode.ADD)

    return part.part

def main():
    solid = build_v2_4()
    bb = solid.bounding_box()
    print(f"Solids count: {len(solid.solids())}")
    print(f"Volume (cm^3): {solid.volume / 1000.0:.2f}")
    print(f"Size (mm):     ({bb.size.X:.2f}, {bb.size.Y:.2f}, {bb.size.Z:.2f})")

    step_p = OUT / "rc_phone_mount_v2_4_solid.step"
    stl_p = OUT / "rc_phone_mount_v2_4_solid.stl"
    pr_p = OUT / "rc_phone_mount_v2_4_print_ready.stl"
    export_step(solid, str(step_p))
    export_stl(solid, str(stl_p), tolerance=0.05, angular_tolerance=0.15)

    flipped = solid.rotate(Axis.X, 180)
    fbb = flipped.bounding_box()
    flipped = flipped.translate((0, -fbb.min.Y, -fbb.min.Z))
    export_stl(flipped, str(pr_p), tolerance=0.05, angular_tolerance=0.15)

    m = trimesh.load_mesh(str(stl_p))
    print(f"[STL] faces={len(m.faces)}, verts={len(m.vertices)}, watertight={m.is_watertight}, winding={m.is_winding_consistent}, extents={np.round(m.extents,1)}")

    # Render assembly overlay with AE86 chassis twin
    chassis_p = OUT / "chassis_twin" / "AE86_chassis_twin.stl"
    cm = trimesh.load_mesh(str(chassis_p)) if chassis_p.exists() else None
    light = np.array([0.45, 0.55, 0.72]); light /= np.linalg.norm(light)

    fig = plt.figure(figsize=(16, 11), facecolor="#0f172a")
    fig.suptitle("AE86 スマホ固定治具 v2.4 × 実機シャーシ干渉チェック（トラス筋交い＋アーチ内高66＋リブ付き前足）",
                 fontproperties=jp, color="#f8fafc", fontsize=14.5, y=0.975)
    views = [
        (22, -38, "① 斜め全体（トラス＋アーチ＋前足着地）"),
        (2, 0,    "② 右側面（配線・ESP32非接触／前足が前段へ着地）"),
        (4, -90,  "③ 後面（突起逃げ50×68／タイヤ逃げ0〜30）"),
        (86, -90, "④ 真上（幅68 vs タイヤ内側74.9／全長158）"),
    ]
    for idx, (e, a, ti) in enumerate(views, 1):
        ax = fig.add_subplot(2, 2, idx, projection="3d", facecolor="#1e293b")
        if cm is not None:
            ct = cm.vertices[cm.faces]
            ci = np.clip(0.32 + 0.68 * np.abs(cm.face_normals @ light), 0.2, 1.0)
            cc = np.column_stack([0.38*ci, 0.42*ci, 0.48*ci, np.full(len(cm.faces), 0.55)])
            ax.add_collection3d(Poly3DCollection(ct, facecolors=cc, edgecolors="none"))
        mt = m.vertices[m.faces]
        mi = np.clip(0.35 + 0.65 * np.abs(m.face_normals @ light), 0.2, 1.0)
        mc = np.column_stack([0.20*mi, 0.68*mi, 0.94*mi, np.full(len(m.faces), 0.85)])
        ax.add_collection3d(Poly3DCollection(mt, facecolors=mc, edgecolors="none"))
        ax.set_xlim(-68, 68); ax.set_ylim(-6, 212); ax.set_zlim(-16, 122)
        ax.set_box_aspect((136, 218, 138))
        ax.view_init(elev=e, azim=a)
        ax.set_title(ti, fontproperties=jp, color="#f8fafc", fontsize=11, pad=6)
        ax.tick_params(colors="#94a3b8", labelsize=7)
        ax.xaxis.pane.fill = False; ax.yaxis.pane.fill = False; ax.zaxis.pane.fill = False

    plt.tight_layout(rect=[0, 0, 1, 0.945])
    out_img = OUT / "rc_mount_v2_4_with_chassis.png"
    plt.savefig(str(out_img), dpi=150, facecolor="#0f172a")
    print("ASSEMBLY_IMG_OK", out_img)

if __name__ == "__main__":
    main()
