"""ペットボトルで作るスマホ押さえ。車体の測定値から型紙(A4・実寸PDF)と確認図を作る。
座標は ../build.py と同じ（X右 Y前 Z上）。2L角型を、広い面を上にして寝かせ、底の面をスマホの前に立てる。
側面の下の舌を内へ折って車体の耳（水平な板、縦の穴）に載せ、結束バンドで留める。
"""
import sys, math, numpy as np
from pathlib import Path
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon, Circle, Rectangle, FancyBboxPatch
sys.dont_write_bytecode = True
here = Path(__file__).parent; sys.path.insert(0, str(here.parent)); from build import CAR, P
plt.rcParams["font.family"] = "BIZ UDGothic"
# 容器メーカー・販売店が公表している2L角型の外寸（幅, 奥行, 高さ）。出典は ../README.md
BOTTLES = [("小林硝子 飲料2L角耐熱", 106.5, 87.4, 303.6), ("ホクモウ 2.0L角形", 107.0, 88.0, 304.0), ("ホクモウ 2.0L角形広口", 106.0, 89.0, 306.0)]
BW, BD = 107.0, 88.0
# 耳: 穴の中心は measure/、外周は chassis-top-full.jpg の画素から読んだ値（±1〜3mm）
EAR = dict(hole=(50.0, -12.7), z=-33.3, x=(46.5, 53.0), y=(-23.2, 0.5))
TYRE_X = 35.0                                                # 後輪の内側の面
pad_y = CAR["pad"][2]; t = P["phone_t"]; soft = 1.0           # 黒い台に1mmのゴム
ph1 = pad_y+soft; ph2 = ph1+t; wall = ph2+soft               # スマホの後面・前面・ボトルの底の面
ph0 = CAR["gear"][4]                                         # スマホ下端 = ギアボックス上面
top, front, keep, z_front, low = 30.0, 14.0, 15.0, 3.0, -22.0
fold, tongue, tw = EAR["z"], 6.0, 20.0                       # 折り線、舌の長さ、舌の幅
t0, t1 = EAR["hole"][1]-tw/2+1.3, EAR["hole"][1]+tw/2+1.3
r = CAR["tyre_d"]/2+5; ay, az = CAR["axle_y"], CAR["axle_z"]  # タイヤの逃げは半径+5mm
a = np.linspace(math.acos((wall-ay)/r), math.asin((low-az)/r), 24)
notch = [(ay+r*math.cos(q), az+r*math.sin(q)) for q in a]
side = [(wall, top)]+notch+[(t0, low), (t0, fold-tongue), (t1, fold-tongue), (t1, low), (front, low), (front, z_front), (wall+keep, top)]
hh = top-notch[0][1]; win_w, win_z = 60.0, 1.0               # 壁の下の窓（ギアボックスと銀の金具の逃げ）
win_h = win_z-notch[0][1]; in_hole = BW/2-EAR["hole"][0]; up_hole = 4.0
cam_z, cam_y = ph0+P["phone_h"]-20, ph2
ang = min(math.degrees(math.atan2(cam_z-z, y-cam_y)) for y, z in ((wall+keep, top), (front, z_front)))
W = 0.196*9.8; h = P["phone_h"]/2; need = top-fold+tongue

def check(name, ok, s): print(("OK  " if ok else "NG  ")+name+": "+s); assert ok, name
check("スマホが入る", CAR["bracket"][2]-pad_y > t+2*soft, "台と金具の間 %.1f、スマホ+ゴム %.1f" % (CAR["bracket"][2]-pad_y, t+2*soft))
for n, w, d, _ in BOTTLES:
    check(n, d > need+8 and EAR["x"][0]+2 < w/2-in_hole < EAR["x"][1]-1.5 and w/2 >= EAR["x"][1]-.5, "奥行 %.1f ≧ 要る丈 %.1f+角8、耳の穴とのずれ %.2f" % (d, need, w/2-in_hole-EAR["hole"][0]))
check("壁とギア・金具", win_z > max(CAR["gear"][4], CAR["bracket"][4]) and win_w/2 > CAR["gear"][1]+5, "窓の上端 z %.1f、ギア %.1f、金具 %.1f" % (win_z, CAR["gear"][4], CAR["bracket"][4]))
dmin = min(math.dist((ay, az), (p[0]+(q[0]-p[0])*s, p[1]+(q[1]-p[1])*s)) for p, q in zip(side, side[1:]+side[:1]) for s in np.linspace(0, 1, 50))-CAR["tyre_d"]/2
check("側面とタイヤ", dmin > 4.9, "すき間 %.1f" % dmin)
check("舌が耳の壁の間", t0 > EAR["y"][0]+1 and t1 < EAR["y"][1]-1, "舌 %.1f〜%.1f、耳 %.1f〜%.1f" % (t0, t1, *EAR["y"]))
check("カメラ", ph0+P["phone_h"]-35 > top, "壁はカメラ下端より %.1f 下、下向き %.0f度まで写らない" % (ph0+P["phone_h"]-35-top, ang))
for g in (0.5, 1.0):
    F = W*g*h/(top-ph0); print("    %.1fG: 壁の上端 %.2fN、結束バンド片側 %.1fN" % (g, F, F*(top-fold)/2/(t1-EAR["hole"][1])))
print("    側面の丈 %.1f（折り線まで %.1f）、切り落とす幅 %.1f、壁の高さ %.1f 窓 %.0f×%.1f" % (need, top-fold, BD-need, hh, win_w, win_h))

def sheet(ax, ox, oy, sg, name):
    b = fold-tongue; q = lambda p: (ox+sg*(p[0]-wall), oy+p[1]-b)
    ax.add_patch(Polygon([q(p) for p in side], fc="#fff1df", ec="k", lw=1.2))
    ax.plot(*zip(q((t0, fold)), q((t1, fold))), "--", color="b", lw=1.2)
    x, y = q((t1, fold)); ax.text(x+sg*2, y, "青い点線で\n内へ折る", color="b", fontsize=7, va="center", ha="left" if sg > 0 else "right")
    for z in (fold-in_hole, fold+up_hole): ax.add_patch(Circle(q((EAR["hole"][1], z)), 1.75, fc="w", ec="r", lw=1))
    x, y = q((wall, top)); ax.text(x+sg*3, y-17, "ボトルの底の側", rotation=90, ha="center", va="center", fontsize=8)
    x, y = q((-24, -7)); ax.text(x, y, name+"側面（外から見た形）\n上の辺＝机に置いた面", ha="center", va="center", fontsize=8)
fig = plt.figure(figsize=(210/25.4, 297/25.4)); ax = fig.add_axes([0, 0, 1, 1]); ax.set_xlim(0, 210); ax.set_ylim(0, 297); ax.axis("off")
T = lambda x, y, s, f=8.5, **k: ax.text(x, y, s, fontsize=f, **k)
T(15, 282, "86用 ペットボトル押さえ 型紙（A4・倍率100%で印刷）", 13)
ax.plot([145, 195], [272, 272], "k", lw=1.5); [ax.plot([v, v], [270, 274], "k", lw=1.5) for v in (145, 195)]; T(170, 267, "定規で50mmか確かめる", 8, ha="center")
T(15, 272, "1. ボトルを選ぶ（2Lの角型）", 11)
k = .4; bx, by = 24, 226; ax.add_patch(FancyBboxPatch((bx+4, by+4), BW*k-8, BD*k-8, boxstyle="round,pad=4", fc="#e6f2ff", ec="k"))
ax.annotate("", (bx, by-3), (bx+BW*k, by-3), arrowprops=dict(arrowstyle="<->")); T(bx+BW*k/2, by-7.5, "幅 105〜109mm", ha="center")
ax.annotate("", (bx-3, by), (bx-3, by+BD*k), arrowprops=dict(arrowstyle="<->")); T(bx-6.5, by+BD*k/2, "奥行 80mm以上", rotation=90, va="center", ha="center")
T(bx+BW*k/2, by+BD*k/2, "底から見た形\n胴のいちばん\n太い所を測る", 8, ha="center", va="center")
T(82, 258, "公表されている2L角型の外寸（mm）", 9)
for i, (n, w, d, H) in enumerate(BOTTLES): T(84, 251-i*6, n); T(134, 251-i*6, "幅%.1f × 奥行%.1f × 高さ%.0f" % (w, d, H))
T(82, 230, "丸いボトルは使えない。\n指で押してすぐへこむ薄いボトルは避ける。\n飲み物の銘柄ごとの寸法は公表が見つからない。家にある物を定規で測る。", va="center")
T(15, 208, "2. 切る（黒い線で切る、赤い丸は直径3.5mmの穴）", 11)
sheet(ax, 15, 133, 1, "右"); sheet(ax, 195, 133, -1, "左")
fx, fy = 15, 84; c = fx+BW/2
ax.add_patch(Polygon([(fx, fy), (fx, fy+hh), (fx+BW, fy+hh), (fx+BW, fy), (c+win_w/2, fy), (c+win_w/2, fy+win_h), (c-win_w/2, fy+win_h), (c-win_w/2, fy)], fc="#e6f2ff", ec="k", lw=1.2))
T(c, fy+(hh+win_h)/2, "ボトルの底の面（スマホの前に立つ壁）\n下の窓はギアボックスと銀の金具の逃げ", ha="center", va="center")
s = .2; mx, my = 131, 98; ax.add_patch(Polygon([(mx, my), (mx+50, my), (mx+58, my+6), (mx+61, my+6), (mx+61, my+BD*s-6), (mx+58, my+BD*s-6), (mx+50, my+BD*s), (mx, my+BD*s)], fc="w", ec="k", lw=.8))
ax.add_patch(Polygon([(mx+(p[0]-wall)*s, my+(top-p[1])*s) for p in side], fc="#ffce94", ec="#c25f00", lw=1))
T(mx, 122, "広い面を下にして机に置く。\n色の所だけ残る", 8); T(mx+34, my+7.5, "切り落とす", 7.5); T(mx+61, 91, "口", 8, ha="center"); T(mx, 91, "底", 8)
for x, title, L in ((15, "手順", ["ボトルの広い面を下にして机に置く。その面が後で上になる",
        "型紙の上の辺を机に、底の側をボトルの底に合わせて写す", "広い面は、底から15mmの帯だけ残す", "側面と窓を切り、舌を内へ折る",
        "車体にかぶせ、舌を耳の板に載せる。耳の穴の位置を\n下からペンで写してから、舌に穴を開ける", "結束バンドを、耳の穴→舌の穴→側面の穴→耳の外側の順に\n通して締める", "黒い台に1mmほどのゴムを貼り、スマホを差して\n輪ゴムで黒い台へ引く"]),
        (112, "厚紙で先に当てて見る所", ["舌が、耳の前後の小さな壁の間に入るか", "側面が後輪に触れないか（手で回す）", "壁の窓が、ギアボックスと銀の金具に当たらないか", "黒い台と壁の間に、ゴムとスマホが入るか（約10mm）", "カメラの画面に、壁や帯が写らないか"])):
    T(x, 75, title, 11); y = 68
    for i, l in enumerate(L): T(x, y, "%d. " % (i+1)+l.replace("\n", "\n    "), 7.6, va="top"); y -= 5.2+3.6*l.count("\n")
T(112, 32, "寸法は写真からの計算値（1〜3mmずれることがある）。\n実物では試していない。必ず厚紙で当ててから切る。", 8, color="r")
fig.savefig(here/"template_A4.pdf"); fig.savefig(here/"template_A4.png", dpi=130); plt.close(fig)

fig, ax = plt.subplots(figsize=(11, 6.2)); g = "#6b6f76"
b, d = CAR["board"], CAR["pad"]
ax.add_patch(Rectangle((b[2], -20), b[3]-b[2], 20, fc="#c9ccd1", ec=g)); ax.text(-6, -11, "中央の箱", ha="center", fontsize=10)
ax.add_patch(Rectangle((-65, -20), 23, 18, fc="#c9ccd1", ec=g)); ax.text(-51, -16, "ギアボックス", ha="center", fontsize=9)
ax.add_patch(Polygon([(d[2], d[4]), (d[3], d[5]), (d[3], -20), (d[2], -20)], fc="#8b9099", ec=g)); ax.text(-82, 2, "黒い台", ha="center", color="w", fontsize=10)
for y in (ay, 78): ax.add_patch(Circle((y, az), CAR["tyre_d"]/2, fc="#50545b", ec="k", alpha=.55))
ax.add_patch(Rectangle((ph1, ph0), t, P["phone_h"], fc="#8fb8ee", ec="#2a5ca8")); ax.text(-92, 58, "スマホ（横向き）\n画面は後ろ", ha="center", fontsize=10)
flat = [p for p in side if p[1] >= fold]; i = flat.index((t0, low)); flat[i+1:i+1] = [(t0, fold), (t1, fold)]
ax.add_patch(Polygon(flat, fc="#ff9d2e", ec="#c25f00", alpha=.45, lw=2)); ax.text(-30, 6, "ペットボトル", color="#a34f00", fontsize=12)
ax.add_patch(Rectangle((EAR["y"][0], fold-2), EAR["y"][1]-EAR["y"][0], 2, fc="k")); ax.plot([EAR["hole"][1]]*2, [fold-5, fold+up_hole], "r", lw=3)
ax.text(5, fold-4, "耳の板に舌を載せ、\n結束バンドで縛る", color="r", fontsize=10, va="center")
ax.plot([cam_y, cam_y+75], [cam_z, cam_z-75*math.tan(math.radians(ang))], "--", color="#2a8a3e"); ax.plot(cam_y, cam_z, "o", color="#2a8a3e"); ax.text(-25, 36, "カメラからボトルの縁が見え始める線", color="#2a8a3e", fontsize=10)
ax.plot([-105, 110], [CAR["ground"]]*2, color="k", lw=1); ax.annotate("前", (108, 65), (85, 65), arrowprops=dict(arrowstyle="->"), fontsize=12, va="center")
ax.set_xlim(-112, 112); ax.set_ylim(-55, 82); ax.set_aspect("equal"); ax.axis("off"); fig.tight_layout(); fig.savefig(here/"side_view.png", dpi=110)
