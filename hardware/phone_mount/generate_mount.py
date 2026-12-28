"""
AE86 (Jozen 1/16) Smartphone Mount v2.3 - True B-Rep Monoblock Solid Generator
Adds a 5mm-thick raised smartphone support shelf at Z=30..35mm (bottom stays open for axle & motor),
raises front motor cutout to 35mm, and raises total height to 116mm (77mm phone slot height).
Generates:
  1. rc_phone_mount_v2_3_solid.step
  2. rc_phone_mount_v2_3_solid.stl
  3. rc_phone_mount_v2_3_print_ready.stl
  4. rc_mount_v2_3_dimensions.png (4-view dimensioned 3D blueprint)
"""

from pathlib import Path
import numpy as np
import trimesh
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
from build123d import (
    Align,
    Axis,
    Box,
    BuildPart,
    BuildSketch,
    Cylinder,
    Locations,
    Mode,
    Plane,
    RectangleRounded,
    chamfer,
    export_step,
    export_stl,
    extrude,
)

OUT_DIR = Path(__file__).resolve().parent


def build_mount_v2_3(
    mount_w: float = 68.0,       # フード外幅 (mm)
    mount_d: float = 63.0,       # フード前後奥行 (mm) [Y=0: 後端, Y=63: 前端]
    total_h: float = 116.0,      # 全高 (mm) [Z=0: 基準面, Z=116: 天面]
    wall_t: float = 3.0,         # 壁厚 (mm)
    cap_t: float = 4.0,          # 天面厚 (mm)
    corner_r: float = 4.5,       # 外周4隅の角丸半径 (mm)
    foot_ext: float = 0.0,      # 左右安定フット張り出し幅 (片側mm -> 全幅 90mm)
    foot_h: float = 2.5,         # 左右安定フット厚み (mm)
    slot_y0: float = 23.5,       # スマホ横スリット後端 (mm)
    slot_y1: float = 38.5,       # スマホ横スリット前端 (幅 15.0mm)
    slot_z0: float = 35.0,       # スマホ受け棚の上面高さ (3.5cm!)
    slot_top_z: float = 112.0,   # スマホ横スリット上端高さ (有効高 77.0mm!)
    shelf_t: float = 5.0,        # スマホ受け棚の厚み (Z=30..35mm)
    axle_y1: float = 45.0,       # 車軸逃げ終了位置 (mm)
    axle_h: float = 30.0,        # 車軸逃げ高さ (mm)
    motor_cut_w: float = 50.0,   # 前面モーター抜き幅 (mm) [左右足各19mm]
    motor_cut_h: float = 68.0,   # 前面モーター抜き高さ (3.5cm!)
    rear_relief_w: float = 53.6, # 後面下端バンパー逃げ幅 (mm)
    rear_relief_h: float = 4.0,  # 後面下端バンパー逃げ高さ (mm)
):
    inner_w = mount_w - 2.0 * wall_t
    inner_d = mount_d - 2.0 * wall_t
    inner_r = max(0.8, corner_r - wall_t)
    cavity_h = total_h - cap_t
    slot_w = slot_y1 - slot_y0
    slot_cy = 0.5 * (slot_y0 + slot_y1)
    slot_h = slot_top_z - slot_z0
    slot_cz = 0.5 * (slot_z0 + slot_top_z)
    full_span_x = mount_w + 2.0 * foot_ext + 10.0

    with BuildPart() as part:
        # 1. 外殻モノブロック本体
        with BuildSketch(Plane.XY):
            with Locations((0, mount_d / 2.0)):
                RectangleRounded(mount_w, mount_d, corner_r)
        extrude(amount=total_h)

        top_face = part.faces().sort_by(Axis.Z)[-1]
        chamfer(top_face.edges(), length=0.9)

        # 2. (v2.3: outer feet removed; flat inner feet added after cavity cut)
        # 3. 内部くり抜き
        with BuildSketch(Plane.XY):
            with Locations((0, mount_d / 2.0)):
                RectangleRounded(inner_w, inner_d, inner_r)
        extrude(amount=cavity_h, mode=Mode.SUBTRACT)

        # 3b. Flat feet on chassis floor (Z=0..foot_h): rear full width + front pads beside protrusion notch
        with Locations((0, (1.5 + slot_y0) / 2.0)):
            Box(mount_w - wall_t, slot_y0 - 1.5, foot_h, align=(Align.CENTER, Align.CENTER, Align.MIN), mode=Mode.ADD)
        for sx in (-1.0, 1.0):
            with Locations((sx * (25.5 + 32.0) / 2.0, (45.0 + 60.0) / 2.0)):
                Box(6.5, 15.0, foot_h, align=(Align.CENTER, Align.CENTER, Align.MIN), mode=Mode.ADD)
        # 4a. スマホ横スリット (Z=35.0..112.0mm を左右貫通、角丸R2.5)
        with BuildSketch(Plane.YZ):
            with Locations((slot_cy, slot_cz)):
                RectangleRounded(slot_w, slot_h, 2.5)
        extrude(amount=full_span_x / 2.0, both=True, mode=Mode.SUBTRACT)

        # 4b. 車軸＆モーター下逃げ (Y=23.5..45.0, Z=0..22.0mm を左右貫通)
        axle_span_y = axle_y1 - slot_y0
        axle_cy = 0.5 * (slot_y0 + axle_y1)
        with BuildSketch(Plane.YZ):
            with Locations((axle_cy, (axle_h - 3.0) / 2.0)):
                RectangleRounded(axle_span_y, axle_h + 3.0, 2.5)
        extrude(amount=full_span_x / 2.0, both=True, mode=Mode.SUBTRACT)

        # 4c. スマホ受け棚ブリッジ (Z=30.0..35.0mm, Y=23.5..38.5mm, 両側壁へ結合)
        with Locations((0, slot_cy, slot_z0 - shelf_t / 2.0)):
            Box(
                mount_w - wall_t,
                slot_w,
                shelf_t,
                align=(Align.CENTER, Align.CENTER, Align.CENTER),
                mode=Mode.ADD,
            )

        # 5. 前面モーター抜き (Z=0..35.0mm, 中央幅30mm)
        with BuildPart(mode=Mode.SUBTRACT):
            with BuildSketch(Plane.XZ.offset(-mount_d - 2.0)):
                with Locations((0.0, (motor_cut_h - 4.0) / 2.0)):
                    RectangleRounded(motor_cut_w, motor_cut_h + 4.0, 3.0)
            extrude(amount=wall_t + 6.0)

        # 6. 後面下端バンパー逃げ (Z=0..4.0mm)
        with Locations((0, wall_t / 2.0, rear_relief_h / 2.0 - 1.0)):
            Box(
                rear_relief_w,
                wall_t + 4.0,
                rear_relief_h + 2.0,
                align=(Align.CENTER, Align.CENTER, Align.CENTER),
                mode=Mode.SUBTRACT,
            )

        # 7. 天面拡張マウント穴 (4x M3 + 1x 1/4")
        top_center_y = mount_d / 2.0
        hole_z = total_h - cap_t / 2.0
        hole_depth = cap_t + 4.0
        for dx, dy in [(-12.0, -12.0), (12.0, -12.0), (-12.0, 12.0), (12.0, 12.0)]:
            with Locations((dx, top_center_y + dy, hole_z)):
                Cylinder(radius=1.7, height=hole_depth, align=(Align.CENTER, Align.CENTER, Align.CENTER), mode=Mode.SUBTRACT)
        with Locations((0.0, top_center_y, hole_z)):
            Cylinder(radius=3.25, height=hole_depth, align=(Align.CENTER, Align.CENTER, Align.CENTER), mode=Mode.SUBTRACT)

    return part.part


def render_dimension_sheet(stl_path: Path, out_img: Path):
    mesh = trimesh.load_mesh(str(stl_path))
    verts, faces, normals = mesh.vertices, mesh.faces, mesh.face_normals
    tris = verts[faces]

    light = np.array([0.45, 0.55, 0.70])
    light /= np.linalg.norm(light)
    intensity = np.clip(0.32 + 0.68 * np.abs(normals @ light), 0.2, 1.0)
    base_rgb = np.array([0.18, 0.64, 0.92])
    colors = np.column_stack([
        np.clip(base_rgb[0] * intensity, 0, 1),
        np.clip(base_rgb[1] * intensity, 0, 1),
        np.clip(base_rgb[2] * intensity, 0, 1),
        np.ones(len(faces)),
    ])

    fig = plt.figure(figsize=(14, 10.5), facecolor="#0f172a")
    fig.suptitle(
        "AE86 Phone Mount v2.3 — Z=35mm Shelf, 30mm Tire Clearance, 68mm Front Notch (mm)",
        color="#f8fafc", fontsize=14, fontweight="bold", y=0.98
    )

    views = [
        (22, 48,   "1. Front-Right Iso (50x68mm Front Notch)"),
        (22, -132, "2. Rear-Left Iso (Flat Feet 2.5mm & Rear Relief)"),
        (2,  0,    "3. Side View (Shelf at Z=35mm / Open Z=0..30mm)"),
        (88, -90,  "4. Top View (W=68 / No Side Flange / 4xM3 + 1/4\")"),
    ]

    for idx, (elev, azim, title) in enumerate(views, 1):
        ax = fig.add_subplot(2, 2, idx, projection="3d", facecolor="#1e293b")
        poly = Poly3DCollection(tris, facecolors=colors, edgecolors="none")
        ax.add_collection3d(poly)
        ax.set_xlim(-56, 56)
        ax.set_ylim(-24, 86)
        ax.set_zlim(0, 122)
        ax.set_box_aspect((112, 110, 122))
        ax.view_init(elev=elev, azim=azim)
        ax.set_title(title, color="#e2e8f0", fontsize=11, fontweight="bold", pad=6)

        if idx == 3:
            # Highlight Z=35mm shelf level in bright amber
            ax.plot([36, 36], [10, 50], [35, 35], color="#fbbf24", linewidth=2.5)
            ax.text(42, 42, 37, "Shelf Top: 35mm", color="#fde68a", fontsize=9, fontweight="bold")
            ax.plot([36, 36], [23.5, 38.5], [112, 112], color="#34d399", linewidth=2.0)
            ax.text(42, 31, 113, "Slot H=77mm (112mm)", color="#6ee7b7", fontsize=8.5, fontweight="bold")
            ax.text(42, 40, 12, "Tire/Axle Open 0..30mm", color="#fca5a5", fontsize=8.5, fontweight="bold")
        if idx == 1:
            ax.text(0, 68, 37, "Front Notch: 50x68mm", color="#fde68a", fontsize=8.5, fontweight="bold")

        ax.set_xlabel("X (mm)", color="#94a3b8", fontsize=8)
        ax.set_ylabel("Y (mm)", color="#94a3b8", fontsize=8)
        ax.set_zlabel("Z (mm)", color="#94a3b8", fontsize=8)
        ax.tick_params(colors="#94a3b8", labelsize=7)
        ax.xaxis.pane.fill = False
        ax.yaxis.pane.fill = False
        ax.zaxis.pane.fill = False

    plt.tight_layout(rect=[0, 0, 1, 0.95])
    plt.savefig(str(out_img), dpi=160, facecolor="#0f172a")


def main():
    solid = build_mount_v2_3()
    bb = solid.bounding_box()
    print(f"Solids count: {len(solid.solids())}")
    print(f"Volume (cm^3): {solid.volume / 1000.0:.2f}")
    print(f"Size (mm):     ({bb.size.X:.2f}, {bb.size.Y:.2f}, {bb.size.Z:.2f})")

    step_path = OUT_DIR / "rc_phone_mount_v2_3_solid.step"
    stl_path = OUT_DIR / "rc_phone_mount_v2_3_solid.stl"
    print_stl_path = OUT_DIR / "rc_phone_mount_v2_3_print_ready.stl"
    sheet_path = OUT_DIR / "rc_mount_v2_3_dimensions.png"

    export_step(solid, str(step_path))
    export_stl(solid, str(stl_path), tolerance=0.02, angular_tolerance=0.1)

    flipped = solid.rotate(Axis.X, 180)
    fbb = flipped.bounding_box()
    flipped = flipped.translate((0, -fbb.min.Y, -fbb.min.Z))
    export_stl(flipped, str(print_stl_path), tolerance=0.02, angular_tolerance=0.1)

    for p in [stl_path, print_stl_path]:
        m = trimesh.load_mesh(str(p))
        print(
            f"[{p.name}] faces={len(m.faces)}, verts={len(m.vertices)}, "
            f"is_watertight={m.is_watertight}, is_winding_consistent={m.is_winding_consistent}, "
            f"euler={m.euler_number}, extents={m.extents.round(2).tolist()}"
        )
        assert m.is_watertight and m.is_winding_consistent

    render_dimension_sheet(stl_path, sheet_path)
    print("SHEET_OK", sheet_path)


if __name__ == "__main__":
    main()
