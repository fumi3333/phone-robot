"""測ってほしい場所の図（../measure_sheet/）。数字は今の3D（1.02倍後）の値。"""
import json, base64; from pathlib import Path
import numpy as np, matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.collections import PolyCollection
from matplotlib.patches import FancyBboxPatch, Circle, Rectangle
from matplotlib.colors import to_rgb
plt.rcParams["font.family"] = "Meiryo"
H = Path(__file__).resolve().parent; OUT = H.parent/"measure_sheet"
D = json.loads((H/"car_detailed_mesh.json").read_text(encoding="utf-8"))
src = (H/"car_view.py").read_text(encoding="utf-8"); i = src.index("ZONE = ["); import ast, re
for j in range(i+8, len(src)):
    if src[j] == "]":
        try: ZONE = ast.literal_eval(src[i+7:j+1]); break
        except SyntaxError: pass
def color(m):
    for z in ZONE:
        if re.search(z[3], m["n"]): return z[2]
    return m["c"]
def draw(ax, a, b, d, sign, clip, skip=""):
    P, C, Z = [], [], []
    for m in D:
        if skip and any(s in m["n"] for s in skip.split("|")): continue
        v = np.frombuffer(base64.b64decode(m["v"]), "<f4").reshape(-1, 3)*1.02; t = np.frombuffer(base64.b64decode(m["i"]), "<u4").reshape(-1, 3); q = v[t]
        n = np.cross(q[:, 1]-q[:, 0], q[:, 2]-q[:, 0]); l = np.linalg.norm(n, axis=1); k = (l > 1e-9) & (n[:, d]*sign > 0); q, n = q[k], n[k]/l[k, None]
        c = np.array(to_rgb(color(m))); s = .72+.28*np.abs(n[:, d]); P.append(q[:, :, [a, b]]); C.append(1-(1-c[None]*s[:, None])*.75); Z.append(q[:, :, d].max(1)*sign)
    P, C, Z = map(np.concatenate, (P, C, Z)); o = np.argsort(Z, kind="stable")
    ax.add_collection(PolyCollection(P[o], facecolors=C[o], edgecolors=C[o], linewidths=.3)); ax.set_xlim(*clip[0]); ax.set_ylim(*clip[1]); ax.set_aspect("equal"); ax.axis("off")
RED = "#d3202a"
def dim(ax, p, q, no, at, txt=""):
    ax.annotate("", p, q, arrowprops=dict(arrowstyle="<->", color=RED, lw=2.2, shrinkA=0, shrinkB=0), zorder=9)
    m = ((p[0]+q[0])/2, (p[1]+q[1])/2); ax.plot([m[0], at[0]], [m[1], at[1]], color=RED, lw=1, zorder=8)
    ax.text(*at, f"{no}{'  '+txt if txt else ''}", color="white", fontsize=14, weight="bold", ha="center", va="center", zorder=10, bbox=dict(boxstyle="round,pad=.3", fc=RED, ec="white"))
def ext(ax, *l):
    for p, q in l: ax.plot([p[0], q[0]], [p[1], q[1]], color=RED, lw=1, ls=":", zorder=8)
# 1枚目：スマホとネジ
f, ax = plt.subplots(figsize=(11, 8)); ax.set_xlim(-25, 215); ax.set_ylim(-75, 105); ax.set_aspect("equal"); ax.axis("off"); ax.set_title("1枚目　スマホ（ケースを付けたまま）とネジ", fontsize=17, weight="bold", loc="left")
ax.add_patch(FancyBboxPatch((3, 3), 156, 74, boxstyle="round,pad=3", fc="#cfe6f7", ec="#345", lw=1.5)); ax.text(95, 52, "画面側から見た図（カメラは裏）", ha="center", fontsize=12)
for x in (12, 25, 38): ax.add_patch(Circle((x, 67), 5, fc="none", ec="#345", ls="--"))
ax.add_patch(Rectangle((35, -2), 22, 2.5, fc="#333")); ax.add_patch(Rectangle((65, -2), 11, 2.5, fc="#333")); ax.text(63, 4, "音量・電源ボタン", fontsize=10, ha="center")
ax.add_patch(Rectangle((178, 0), 9, 80, fc="#cfe6f7", ec="#345", lw=1.5)); ax.text(182, 97, "横から", ha="center", fontsize=11)
dim(ax, (178, 86), (187, 86), "1", (203, 88)); dim(ax, (166, 0), (166, 80), "2", (169, 40)); dim(ax, (0, 88), (44, 88), "3", (22, 97)); ext(ax, ((44, 88), (44, 62)), ((0, 88), (0, 80)))
dim(ax, (0, -10), (35, -10), "4a", (14, -18)); dim(ax, (0, -26), (76, -26), "4b", (45, -34)); ext(ax, ((35, -10), (35, 0)), ((76, -26), (76, 0)), ((0, -26), (0, 0)))
ax.add_patch(Rectangle((135, -48), 5, 17, fc="#bbb", ec="#333")); ax.add_patch(Rectangle((120, -45), 15, 0, fc="#bbb")); ax.add_patch(Rectangle((140, -43), 40, 7, fc="#d8d8d8", ec="#333"))
dim(ax, (140, -56), (180, -56), "5a", (160, -65)); dim(ax, (189, -43), (189, -36), "5b", (201, -39.5)); dim(ax, (127, -48), (127, -31), "5c", (114, -39.5)); ax.text(140, -26, "ネジ：前と中の4本とも", fontsize=11, ha="center")
f.savefig(OUT/"1_phone_screw.png", dpi=110, bbox_inches="tight"); plt.close(f)
# 2枚目：真上（前が上）
f, ax = plt.subplots(figsize=(10, 14)); draw(ax, 0, 1, 2, 1, ((-78, 78), (-14, 172)), "ESP|MX1508|赤い基板|配線|線|ピン|コンデンサ"); ax.set_title("2枚目　真上から（前が上）", fontsize=17, weight="bold", loc="left")
dim(ax, (-26.5, 126), (26.5, 126), "6", (0, 132)); dim(ax, (-28.9, 114.7), (28.9, 114.7), "7", (0, 108)); dim(ax, (-29.7, 148.6), (29.7, 148.6), "8", (0, 142.5))
dim(ax, (60, 114.7), (60, 148.6), "9", (68, 131)); ext(ax, ((28.9, 114.7), (60, 114.7)), ((29.7, 148.6), (60, 148.6))); dim(ax, (-60, 63.2), (-60, 114.7), "10", (-69, 89)); ext(ax, ((-28.9, 63.2), (-60, 63.2)), ((-28.9, 114.7), (-60, 114.7)))
dim(ax, (-28.9, 57), (28.9, 57), "11", (0, 69)); dim(ax, (-40.5, 12), (40.5, 12), "12", (0, 3)); dim(ax, (-23.6, 26), (17.6, 26), "13", (-3, 33)); dim(ax, (-44, 139.7), (-44, 148.6), "14", (-55, 147)); ext(ax, ((-36, 139.7), (-44, 139.7)), ((-33, 148.6), (-44, 148.6)))
f.savefig(OUT/"2_top.png", dpi=90, bbox_inches="tight"); plt.close(f)
# 3枚目：横（後ろ半分、右側から。前が右）
f, ax = plt.subplots(figsize=(13, 8)); draw(ax, 1, 2, 0, 1, ((-6, 125), (-10, 74)), "タイヤ|ホイール|後輪|ハブ|車軸|側壁|耳|枠|ESP|MX1508|赤い基板|配線|線|ピン|コンデンサ|バンパー"); ax.set_title("3枚目　右の横から（右が前。タイヤと枠は消した図）", fontsize=17, weight="bold", loc="left")
dim(ax, (35.7, 40), (46.5, 40), "15", (58, 52)); dim(ax, (35.7, 62), (37.7, 62), "16", (48, 66)); ext(ax, ((35.7, 62), (35.7, 50)), ((37.7, 62), (37.7, 56)))
dim(ax, (6, 20.9), (6, 57.9), "17", (0, 40)); ext(ax, ((6, 57.9), (34, 57.9)), ((6, 20.9), (16, 20.9))); dim(ax, (10, 2.45), (10, 20.9), "18", (2, 11)); dim(ax, (103, 14.3), (103, 25.6), "19", (94, 30)); ext(ax, ((103, 25.6), (111, 25.6)))
f.savefig(OUT/"3_side.png", dpi=95, bbox_inches="tight"); plt.close(f)

