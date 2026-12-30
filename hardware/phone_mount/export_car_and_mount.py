"""車体（写真と実測から起こした3D）と治具 v3.8 を、組んだ位置のまま1つの STEP に書き出す。Fusion で部品ごとに名前と色が付いて開く。"""
import sys
from pathlib import Path
from build123d import Color, Compound, Part, Solid, export_step, import_step, scale
D = Path(__file__).resolve().parent; sys.path.insert(0, str(D/"measure_v2_5"))
import car_detailed as CD
kids = []
for n, s, c in CD.model():
    s = s if isinstance(s, Compound) else Compound(children=[s]) if isinstance(s, (Solid, Part)) else Compound(s)
    s = scale(s, by=1.02, about=(0, 0, 0)); s.label = n; s.color = Color(c); kids.append(s)   # 定規入りの写真に合わせる倍率（検査と同じ）
m = import_step(str(D/"rc_phone_mount_v3_8_solid.step")).solids()[0]; m.label = "スマホ固定治具 v3.8"; m.color = Color("#ff8a1f"); kids.append(m)
out = D/"AE86_car_and_mount_v3_8.step"; export_step(Compound(label="AE86_車体と治具_v3.8", children=kids), str(out))
b = Compound(children=[k for k in kids]).bounding_box(); print(len(kids), "部品", out.stat().st_size, [round(v, 1) for v in b.size])
