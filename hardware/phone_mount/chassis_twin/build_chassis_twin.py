"""
AE86 (Jozen 1/16) Chassis Digital Twin - B-Rep CAD (build123d)
Reproduced from 4 calibrated orthographic photos (OpenCV 3.83/3.50 px/mm) + user direct ruler measurements.
Coordinate system:
  X = Left/Right (center = 0)
  Y = Rear bumper tip = 0  -> Front bumper tip = 204.4 mm
  Z = Chassis bottom = 0   -> Desk ground = -13.0 mm
Exports:
  1. AE86_chassis_twin.step  (for Autodesk Fusion: ファイル > 開く / 挿入)
  2. AE86_chassis_twin.stl
  3. AE86_chassis_3D_reproduction.png (4-view color-coded CAD reproduction + full dimensions)
  4. AE86_chassis_measurements.json (structured record with source tags: 実測 / 写真校正 / 推定)
"""
import json
from pathlib import Path
import numpy as np
import trimesh
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import matplotlib.font_manager as fm
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
from build123d import Align, Axis, Box, BuildPart, Cylinder, Locations, Mode, export_step, export_stl

OUT = Path(__file__).resolve().parent
FONT_PATH = r"C:\Windows\Fonts\meiryob.ttc"
jp = fm.FontProperties(fname=FONT_PATH)
plt.rcParams["axes.unicode_minus"] = False

# Calibrated dimensions (mm) [Z=0 is chassis bottom, ground Z=-13]
D = {
    "meta": {
        "name": "AE86 (Jozen 1/16) Chassis Digital Twin",
        "origin": "X=0 center, Y=0 rear bumper tip, Z=0 chassis bottom (desk ground Z=-13.0)",
        "calibration": "side_R=3.83 px/mm (ruler & phi40 tire match 0.2%), rear=3.50 px/mm",
        "accuracy_note": "実測=±0.5mm / 写真校正=±2〜3mm / 推定=形状近似",
    },
    "chassis": {
        "total_length": {"mm": 204.4, "src": "写真校正"},
        "wheelbase": {"mm": 148.0, "src": "写真校正"},
        "rear_axle_y": {"mm": 29.5, "src": "写真校正"},
        "front_axle_y": {"mm": 177.5, "src": "写真校正"},
        "ground_to_bottom": {"mm": 13.0, "src": "実測"},
        "ground_to_axle": {"mm": 20.0, "src": "実測"},
        "tire_diameter": {"mm": 40.0, "src": "実測"},
        "tire_width": {"mm": 19.4, "src": "写真校正"},
        "total_width_outer_tires": {"mm": 113.7, "src": "写真校正"},
        "inner_tire_gap": {"mm": 74.9, "src": "写真校正"},
        "rear_bumper_width": {"mm": 100.6, "src": "写真校正"},
        "side_wall_rail_top_z": {"mm": 20.2, "src": "写真校正"},
    },
    "rear_assembly": {
        "motor_box_width": {"mm": 62.0, "src": "写真校正"},
        "motor_box_y0": {"mm": 16.0, "src": "写真校正"},
        "motor_box_y1": {"mm": 62.1, "src": "写真校正"},
        "motor_box_top_z": {"mm": 45.2, "src": "写真校正"},
        "block_2hole_y0": {"mm": 16.4, "src": "写真校正"},
        "block_2hole_y1": {"mm": 32.1, "src": "写真校正"},
        "block_2hole_base_width": {"mm": 34.3, "src": "写真校正"},
        "block_2hole_top_width": {"mm": 45.1, "src": "写真校正"},
        "block_2hole_top_z_user": {"mm": 65.0, "src": "実測"},
        "block_2hole_top_z_photo": {"mm": 56.7, "src": "写真校正"},
    },
    "electronics": {
        "esp32_y0": {"mm": 98.7, "src": "写真校正"},
        "esp32_y1": {"mm": 135.2, "src": "写真校正"},
        "esp32_width": {"mm": 28.0, "src": "一般仕様"},
        "esp32_top_z": {"mm": 44.2, "src": "写真校正"},
        "red_driver_y": {"mm": 85.6, "src": "写真校正"},
        "red_driver_top_z": {"mm": 54.9, "src": "写真校正"},
        "wire_loop_highest_z": {"mm": 60.4, "src": "写真校正"},
    },
    "front_assembly": {
        "flat_ledge_y0": {"mm": 144.4, "src": "写真校正"},
        "flat_ledge_y1": {"mm": 160.1, "src": "写真校正"},
        "flat_ledge_top_z": {"mm": 28.0, "src": "写真校正"},
        "steering_deck_width": {"mm": 68.0, "src": "推定"},
    },
}

with open(OUT / "AE86_chassis_measurements.json", "w", encoding="utf-8") as f:
    json.dump(D, f, ensure_ascii=False, indent=2)

# Helper to build colored sub-meshes + unified B-Rep CAD compound
def make_box(w, d, h, x=0.0, y=0.0, z=0.0):
    with BuildPart() as p:
        with Locations((x, y, z)):
            Box(w, d, h, align=(Align.CENTER, Align.MIN, Align.MIN))
    return p.part

def make_tire(x_center, y_center, z_center=7.0, r=20.0, w=19.4):
    with BuildPart() as p:
        with Locations((x_center, y_center, z_center)):
            Cylinder(radius=r, height=w, rotation=(0, 90, 0), align=(Align.CENTER, Align.CENTER, Align.CENTER))
    return p.part

parts_named = []
# 1. Chassis main floor tub (Y=0..204.4, Z=0..6mm approx base plate)
parts_named.append(("chassis_base", make_box(70.0, 204.4, 6.0, 0, 0, 0), "#334155"))
# Rear & front bumpers
parts_named.append(("rear_bumper", make_box(100.6, 14.0, 10.0, 0, 0, 0), "#475569"))
parts_named.append(("front_bumper", make_box(96.0, 18.0, 8.0, 0, 186.4, 0), "#475569"))
# Side walls (rails along chassis edges)
for sx in (-1, 1):
    parts_named.append((f"side_rail_{sx}", make_box(4.0, 130.0, 20.2, sx * 34.0, 42.0, 0), "#475569"))
# 2. Rear motor housing (W=62, Y=16..62.1, Z=0..45.2)
parts_named.append(("rear_motor_box", make_box(62.0, 46.1, 45.2, 0, 16.0, 0), "#64748b"))
# 3. Rear 2-hole protrusion block (base W=34.3, top flange W=45.1, Z=0..65.0 user-measured max)
parts_named.append(("rear_2hole_pillar", make_box(34.3, 15.7, 61.0, 0, 16.4, 0), "#f59e0b"))
parts_named.append(("rear_2hole_flange", make_box(45.1, 15.7, 4.0, 0, 16.4, 61.0), "#fbbf24"))
# 4. Front flat ledge behind front wheels (thumb/index-finger landing zone)
parts_named.append(("front_flat_ledge", make_box(72.0, 15.7, 28.0, 0, 144.4, 0), "#38bdf8"))
# Front steering deck
parts_named.append(("front_steering_deck", make_box(68.0, 32.0, 22.0, 0, 160.1, 0), "#475569"))
# 5. Battery / mid-deck bump (under ESP32)
parts_named.append(("mid_battery_box", make_box(58.0, 74.0, 28.0, 0, 62.1, 0), "#475569"))
# 6. ESP32 board (Y=98.7..135.2, top Z=44.2)
parts_named.append(("esp32_pcb", make_box(28.0, 36.5, 4.0, 0, 98.7, 40.2), "#10b981"))
# 7. Red motor driver board (mounted sideways on right)
parts_named.append(("red_driver_board", make_box(16.0, 20.0, 14.0, 24.0, 76.0, 40.9), "#ef4444"))
# 8. Highest wire clearance envelope (Z=44..60.4)
parts_named.append(("wire_clearance_env", make_box(42.0, 42.0, 16.4, 0, 78.0, 44.0), "#fca5a5"))
# 9. Four tires (phi 40, width 19.4, outer 113.7, inner 74.9 -> center X=±47.15)
for y_ax, lbl in [(29.5, "rear"), (177.5, "front")]:
    for sx, sl in [(-1, "L"), (1, "R")]:
        parts_named.append((f"tire_{lbl}_{sl}", make_tire(sx * 47.15, y_ax), "#0f172a"))

# Export combined B-Rep STEP & STL (for Autodesk Fusion import)
with BuildPart() as full_twin:
    for _, shape, _ in parts_named:
        full_twin.part = full_twin.part + shape if full_twin.part is not None else shape

step_path = OUT / "AE86_chassis_twin.step"
stl_path = OUT / "AE86_chassis_twin.stl"
export_step(full_twin.part, str(step_path))
export_stl(full_twin.part, str(stl_path), tolerance=0.25, angular_tolerance=0.2)
print("EXPORTED", step_path.name, step_path.stat().st_size, "bytes")
print("EXPORTED", stl_path.name, stl_path.stat().st_size, "bytes")

# Render color-coded 4-view reproduction image using trimesh per sub-part
def hex_to_rgb(h):
    h = h.lstrip("#")
    return np.array([int(h[i:i+2],16)/255.0 for i in (0,2,4)])

light = np.array([0.45, 0.55, 0.72]); light /= np.linalg.norm(light)
part_meshes = []
for name, shape, col_hex in parts_named:
    tmp = OUT / f"_tmp_{name}.stl"
    export_stl(shape, str(tmp), tolerance=0.35, angular_tolerance=0.25)
    m = trimesh.load_mesh(str(tmp))
    tmp.unlink()
    alpha = 0.35 if name == "wire_clearance_env" else (0.95 if "tire" in name else 0.88)
    part_meshes.append((name, m, hex_to_rgb(col_hex), alpha))

fig = plt.figure(figsize=(16, 11.2), facecolor="#0f172a")
fig.suptitle("AE86 (Jozen 1/16) 実機シャーシ 3Dデジタルツイン（4面写真＋定規校正からCAD再現 / Fusion読込用STEP対応）",
             fontproperties=jp, color="#f8fafc", fontsize=14.5, y=0.975)

views = [
    (22, -40, "① 斜め全体（橙=2つ穴突起 / 緑=ESP32 / 赤=ドライバ・配線枠 / 水色=前足着地段）"),
    (2, 0,    "② 右側面（ホイールベース148 / 全長204 / 配線最高Z=60 / 突起Z=65）"),
    (4, -90,  "③ 後面（全幅113.7 / タイヤ内74.9 / モーター箱62 / 突起幅45.1）"),
    (86, -90, "④ 真上（後端=Y:0 → 前端=Y:204.4 / 前足段 Y=144〜160）"),
]

for idx, (elev, azim, title) in enumerate(views, 1):
    ax = fig.add_subplot(2, 2, idx, projection="3d", facecolor="#1e293b")
    for name, m, rgb, alpha in part_meshes:
        tris = m.vertices[m.faces]
        inten = np.clip(0.35 + 0.65 * np.abs(m.face_normals @ light), 0.25, 1.0)
        cols = np.column_stack([rgb[0]*inten, rgb[1]*inten, rgb[2]*inten, np.full(len(m.faces), alpha)])
        ax.add_collection3d(Poly3DCollection(tris, facecolors=cols, edgecolors="none"))
    ax.set_xlim(-68, 68)
    ax.set_ylim(-6, 212)
    ax.set_zlim(-16, 82)
    ax.set_box_aspect((136, 218, 98))
    ax.view_init(elev=elev, azim=azim)
    ax.set_title(title, fontproperties=jp, color="#f8fafc", fontsize=10.5, pad=6)
    ax.set_xlabel("X (mm)", color="#94a3b8", fontsize=8)
    ax.set_ylabel("Y (mm)", color="#94a3b8", fontsize=8)
    ax.set_zlabel("Z (mm)", color="#94a3b8", fontsize=8)
    ax.tick_params(colors="#94a3b8", labelsize=7)
    ax.xaxis.pane.fill = False
    ax.yaxis.pane.fill = False
    ax.zaxis.pane.fill = False

plt.tight_layout(rect=[0, 0, 1, 0.945])
img_path = OUT / "AE86_chassis_3D_reproduction.png"
plt.savefig(str(img_path), dpi=150, facecolor="#0f172a")
print("SAVED", img_path)
