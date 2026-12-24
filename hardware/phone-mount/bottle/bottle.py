"""ペットボトルで作るスマホ押さえ。車体の測定値から側面の型紙(A4・実寸PDF)と確認図を作る。
座標は ../build.py と同じ。ボトルを縦半分に割り、底の面をスマホの前に立てて、車体に上からかぶせる。
"""
import sys, math, numpy as np
from pathlib import Path
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon, Circle, Rectangle
sys.dont_write_bytecode = True
here = Path(__file__).parent; sys.path.insert(0, str(here.parent)); from build import CAR, P
plt.rcParams["font.family"] = "BIZ UDGothic"
pad_y = CAR["pad"][2]; t = P["phone_t"]; soft = 1.0           # 黒い台に1mmのゴム
ph1 = pad_y+soft; ph2 = ph1+t; wall = ph2+soft               # スマホの後面・前面・ボトルの底の面
ph0 = CAR["gear"][4]                                         # スマホ下端 = ギアボックス上面
top, front, tab_y, tab_z, tab_x = 30.0, 14.0, -12.7, -33.3, 50.0
r = CAR["tyre_d"]/2+5; ay, az = CAR["axle_y"], CAR["axle_z"]  # タイヤの逃げは半径+5mm
keep, z_front, bot = 15.0, 3.0, tab_z-6
yn = ay+r                                                    # 逃げの前端
a = np.linspace(math.acos((wall-ay)/r), 0, 24)
notch = [(ay+r*math.cos(q), az+r*math.sin(q)) for q in a]     # 円弧（上から前へ）
side = [(wall, top)]+notch+[(yn, bot), (front, bot), (front, z_front), (wall+keep, top)]
cam_z, cam_y = ph0+P["phone_h"]-20, ph2
ang = min(math.degrees(math.atan2(cam_z-z, y-cam_y)) for y, z in ((wall+keep, top), (front, z_front)))
W = 0.196*9.8; h = P["phone_h"]/2
print("スマホ 後面y %.1f 前面y %.1f / 底の面 y %.1f / 銀の金具の後端 y %.1f" % (ph1, ph2, wall, CAR["bracket"][2]))
print("台と金具の間 %.1fmm、スマホ %.1fmm" % (CAR["bracket"][2]-pad_y, t))
print("押さえの高さ(スマホ下端から) 前 %.0f 後 %.0f / スマホ重心 %.0f" % (top-ph0, CAR["pad"][4]-ph0, h))
print("カメラ下端より下 %.1fmm / 視界が欠け始める下向き角 %.0f度" % (ph0+P["phone_h"]-35-top, ang))
for g in (0.5, 1.0): print("%.1fG で前へ倒れる力を上端で受ける %.2fN" % (g, W*g*h/(top-ph0)))
print("耳の穴 左右 %.0fmm / 側面の丈 %.1fmm" % (2*tab_x, top-bot))
def sheet(ax, ox, oy, sg, name):
    q = lambda p: (ox+sg*(p[0]-wall), oy+p[1]-bot)
    ax.add_patch(Polygon([q(p) for p in side], fc="#fff1df", ec="k", lw=1.2))
    ax.add_patch(Circle(q((tab_y, tab_z)), 1.75, fc="w", ec="r", lw=1))
    x, y = q((tab_y, tab_z)); ax.text(x, y+3.5, "結束バンドの穴", ha="center", fontsize=7, color="r")
    x, y = q((wall, top)); ax.text(x+sg*2.5, y-19, "ボトルの底の側", rotation=90, ha="center", va="center", fontsize=8)
    x, y = q((-22, -8)); ax.text(x, y, name+"側面\n（上の辺をボトルの角に合わせる）", ha="center", va="center", fontsize=8)
fig = plt.figure(figsize=(210/25.4, 297/25.4)); ax = fig.add_axes([0, 0, 1, 1]); ax.set_xlim(0, 210); ax.set_ylim(0, 297); ax.axis("off")
ax.text(15, 281, "86用 ペットボトル押さえ 型紙（A4・倍率100%で印刷）", fontsize=13)
ax.text(15, 274, "黒い線で切る。印刷したら下の線が50mmか定規で確かめる。", fontsize=9)
ax.plot([15, 65], [260, 260], "k", lw=1.5); [ax.plot([v, v], [258, 262], "k", lw=1.5) for v in (15, 65)]; ax.text(40, 262.5, "50mm", ha="center", fontsize=9)
sheet(ax, 15, 175, 1, "右"); sheet(ax, 195, 175, -1, "左")
bw = 100; fx, fy = 55, 108; hh = top-notch[0][1]
ax.add_patch(Rectangle((fx, fy), bw, hh, fc="#e6f2ff", ec="k", lw=1.2))
ax.text(fx+bw/2, fy+hh/2, "ボトルの底の面（スマホの前に立つ壁）\n幅はボトルなり、高さ %.0fmm" % hh, ha="center", va="center", fontsize=9)
for i, s in enumerate(["1. ボトルの底を残して縦半分に割る（底の面が壁、左右が側面。天井は底から%.0fmmだけ残す）" % keep,
    "2. 型紙どおりに側面を切る。丸いくぼみは後輪の逃げ",
    "3. 上からかぶせ、車体の左右の耳の穴（ボディを留めていた穴）に結束バンドで留める",
    "4. 黒い台とスマホの間に1mmほどのゴムを貼り、スマホを差して輪ゴムで黒い台側へ引く"]): ax.text(15, 90-i*8, s, fontsize=9)
ax.text(15, 50, "寸法は写真からの計算値（誤差1〜3mm）。先に厚紙で当ててから切る。", fontsize=9)
fig.savefig(here/"template_A4.pdf"); fig.savefig(here/"template_A4.png", dpi=80); plt.close(fig)
fig, ax = plt.subplots(figsize=(11, 6.2)); g = "#6b6f76"
b, d = CAR["board"], CAR["pad"]
ax.add_patch(Rectangle((b[2], -20), b[3]-b[2], 20, fc="#c9ccd1", ec=g)); ax.text(-6, -11, "中央の箱", ha="center", fontsize=10)
ax.add_patch(Rectangle((-65, -20), 23, 18, fc="#c9ccd1", ec=g)); ax.text(-49, -16, "ギアボックス", ha="center", fontsize=9)
ax.add_patch(Polygon([(d[2], d[4]), (d[3], d[5]), (d[3], -20), (d[2], -20)], fc="#8b9099", ec=g)); ax.text(-82, 2, "黒い台", ha="center", color="w", fontsize=10)
for y in (ay, 78): ax.add_patch(Circle((y, az), CAR["tyre_d"]/2, fc="#50545b", ec="k", alpha=.55))
ax.add_patch(Rectangle((ph1, ph0), t, P["phone_h"], fc="#8fb8ee", ec="#2a5ca8")); ax.text(-92, 58, "スマホ（横向き）\n画面は後ろ", ha="center", fontsize=10)
ax.add_patch(Polygon(side, fc="#ff9d2e", ec="#c25f00", alpha=.45, lw=2)); ax.text(-30, 6, "ペットボトル", color="#a34f00", fontsize=12)
ax.plot(tab_y, tab_z, "ro", ms=7); ax.text(tab_y+3, tab_z-1.5, "耳の穴に結束バンド", color="r", fontsize=10)
ax.plot([cam_y, cam_y+75], [cam_z, cam_z-75*math.tan(math.radians(ang))], "--", color="#2a8a3e"); ax.plot(cam_y, cam_z, "o", color="#2a8a3e"); ax.text(-25, 36, "カメラからボトルの縁が見え始める線", color="#2a8a3e", fontsize=10)
ax.plot([-105, 110], [CAR["ground"]]*2, color="k", lw=1); ax.annotate("前", (108, 65), (85, 65), arrowprops=dict(arrowstyle="->"), fontsize=12, va="center")
ax.set_xlim(-112, 112); ax.set_ylim(-55, 82); ax.set_aspect("equal"); ax.axis("off"); fig.tight_layout(); fig.savefig(here/"side_view.png", dpi=110)
