"""
AE86 (Jozen 1/16) Smartphone Mount v2 - True B-Rep Monoblock Solid Generator
Generates:
  1. rc_phone_mount_v2_solid.step       (ISO 10303-21 STEP solid for Autodesk Fusion Free / FreeCAD)
  2. rc_phone_mount_v2_solid.stl        (Watertight high-res mesh in vehicle-mounted orientation)
  3. rc_phone_mount_v2_print_ready.stl  (Upside-down orientation: flat top cap on print bed for support-free FDM printing)
"""

from pathlib import Path
import trimesh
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


def build_mount(
    mount_w: float = 68.0,       # フード外幅 (mm)
    mount_d: float = 63.0,       # フード前後奥行 (mm) [Y=0: 後端, Y=63: 前端]
    total_h: float = 112.0,      # 全高 (mm) [Z=0: シャーシ基準面, Z=112: 天面]
    wall_t: float = 3.0,         # 壁厚 (mm)
    cap_t: float = 4.0,          # 天面厚 (mm)
    corner_r: float = 4.5,       # 外周4隅の角丸半径 (mm)
    foot_ext: float = 11.0,      # 左右安定フットの張り出し幅 (片側mm -> 全幅 90mm)
    foot_h: float = 3.5,         # 左右安定フットの厚み (mm)
    slot_y0: float = 23.5,       # スマホ横スリット後端 (後端からの距離 mm)
    slot_y1: float = 38.5,       # スマホ横スリット前端 (幅 15.0mm 汎用余裕)
    slot_top_z: float = 106.0,   # スマホ横スリット上端高さ (mm) [Z=24窪み + 82mm]
    axle_y1: float = 45.0,       # 車軸逃げ終了位置 (mm) [slot_y1..45.0 の下側を抜く]
    axle_h: float = 18.0,        # 車軸逃げ高さ (mm)
    motor_cut_w: float = 30.0,   # 前面モーター抜き幅 (mm) [左右に各19mmの太足]
    motor_cut_h: float = 30.8,   # 前面モーター抜き高さ (mm)
    rear_relief_w: float = 53.6, # 後面下端バンパー逃げ幅 (mm)
    rear_relief_h: float = 4.0,  # 後面下端バンパー逃げ高さ (mm)
):
    inner_w = mount_w - 2.0 * wall_t
    inner_d = mount_d - 2.0 * wall_t
    inner_r = max(0.8, corner_r - wall_t)
    cavity_h = total_h - cap_t
    slot_w = slot_y1 - slot_y0
    slot_cy = 0.5 * (slot_y0 + slot_y1)
    full_span_x = mount_w + 2.0 * foot_ext + 10.0

    with BuildPart() as part:
        # 1. 外殻モノブロック本体 (X: -W/2..W/2, Y: 0..D, Z: 0..H)
        with BuildSketch(Plane.XY):
            with Locations((0, mount_d / 2.0)):
                RectangleRounded(mount_w, mount_d, corner_r)
        extrude(amount=total_h)

        # 天面外周を滑らかに面取り (0.9mm: 逆さま印刷時のベッド剥がれ・象の足も防止)
        top_face = part.faces().sort_by(Axis.Z)[-1]
        chamfer(top_face.edges(), length=0.9)

        # 2. 左右の安定フット（リア側 Y: 0..slot_y0、全幅 90mm、角丸）
        foot_total_w = mount_w + 2.0 * foot_ext
        foot_d = slot_y0
        with BuildSketch(Plane.XY):
            with Locations((0, foot_d / 2.0)):
                RectangleRounded(foot_total_w, foot_d, 3.0)
        extrude(amount=foot_h, mode=Mode.ADD)

        # 3. 内部くり抜き（下から被せるコップ状中空構造 Z: 0..H-cap_t）
        with BuildSketch(Plane.XY):
            with Locations((0, mount_d / 2.0)):
                RectangleRounded(inner_w, inner_d, inner_r)
        extrude(amount=cavity_h, mode=Mode.SUBTRACT)

        # 4. スマホ横通し汎用スリット（左右貫通、上端は R2.5 角丸で割れ防止）
        with BuildSketch(Plane.YZ):
            with Locations((slot_cy, (slot_top_z - 4.0) / 2.0)):
                RectangleRounded(slot_w, slot_top_z + 4.0, 2.5)
        extrude(amount=full_span_x / 2.0, both=True, mode=Mode.SUBTRACT)

        # 5. 車軸を通す逃げ（Y: slot_y0..axle_y1, Z: 0..axle_h を左右貫通、角丸 R2.5）
        axle_span_y = axle_y1 - slot_y0
        axle_cy = 0.5 * (slot_y0 + axle_y1)
        with BuildSketch(Plane.YZ):
            with Locations((axle_cy, (axle_h - 3.0) / 2.0)):
                RectangleRounded(axle_span_y, axle_h + 3.0, 2.5)
        extrude(amount=full_span_x / 2.0, both=True, mode=Mode.SUBTRACT)

        # 6. 前面モーター抜き（太足のコの字：前面壁 Y=mount_d 側の中央下のみアーチ角丸カット）
        with BuildPart(mode=Mode.SUBTRACT):
            with BuildSketch(Plane.XZ.offset(-mount_d - 2.0)):
                with Locations((0.0, (motor_cut_h - 4.0) / 2.0)):
                    RectangleRounded(motor_cut_w, motor_cut_h + 4.0, 3.0)
            extrude(amount=wall_t + 6.0)

        # 7. 後面下端バンパー逃げ（後面壁 Y=0 側の下端 4mm × 幅 53.6mm のみカット）
        with Locations((0, wall_t / 2.0, rear_relief_h / 2.0 - 1.0)):
            Box(
                rear_relief_w,
                wall_t + 4.0,
                rear_relief_h + 2.0,
                align=(Align.CENTER, Align.CENTER, Align.CENTER),
                mode=Mode.SUBTRACT,
            )

        # 8. 天面拡張マウント穴（本物の貫通穴: 4x M3 [φ3.4mm] + 中央 1/4" カメラネジ穴 [φ6.5mm]）
        top_center_y = mount_d / 2.0
        hole_z = total_h - cap_t / 2.0
        hole_depth = cap_t + 4.0
        for dx, dy in [(-12.0, -12.0), (12.0, -12.0), (-12.0, 12.0), (12.0, 12.0)]:
            with Locations((dx, top_center_y + dy, hole_z)):
                Cylinder(
                    radius=1.7,  # φ3.4mm (M3 clearance)
                    height=hole_depth,
                    align=(Align.CENTER, Align.CENTER, Align.CENTER),
                    mode=Mode.SUBTRACT,
                )
        with Locations((0.0, top_center_y, hole_z)):
            Cylinder(
                radius=3.25,  # φ6.5mm (1/4"-20 tripod screw clearance)
                height=hole_depth,
                align=(Align.CENTER, Align.CENTER, Align.CENTER),
                mode=Mode.SUBTRACT,
            )

    return part.part


def main():
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    solid = build_mount()

    solids = solid.solids()
    bb = solid.bounding_box()
    print(f"Solids count: {len(solids)}")
    print(f"Volume (cm^3): {solid.volume / 1000.0:.2f}")
    print(f"Size (mm):     ({bb.size.X:.2f}, {bb.size.Y:.2f}, {bb.size.Z:.2f})")

    step_path = OUT_DIR / "rc_phone_mount_v2_solid.step"
    stl_path = OUT_DIR / "rc_phone_mount_v2_solid.stl"
    print_stl_path = OUT_DIR / "rc_phone_mount_v2_print_ready.stl"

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
        assert m.is_watertight, f"{p.name} is NOT watertight!"
        assert m.is_winding_consistent, f"{p.name} winding is NOT consistent!"


if __name__ == "__main__":
    main()
