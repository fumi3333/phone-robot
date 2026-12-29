"""AE86 スマホ固定治具 v2.7 の寸法（mm）。Fusion用スクリプトと build123d の検証が同じ値を読む。

座標: X=車幅(中心0) / Y=後ろ→前 / Z=車体の底0。車体の寸法は 12/28・12/29 の写真から（measure_v2_5/、±1〜2mm）。
スマホ（Galaxy Note 10+、162.3×77.2×7.9）は横から溝に差す。上下・前後は枠で止まり、横はバンド2本で止める。
2つ穴の台は後ろの輪と左右の当てで囲い、治具は耳の穴（X±48, Y88.6）へ結束バンドで引き下ろす。
"""
import math

# --- 車体側
CASE_TOP = 20.5     # 後ろのケースの上面
BOSS_TOP = 17.8     # 前輪のすぐ後ろのネジ台の上面
BOSS = (29.1, 146.0)

# --- 治具
X_IN, X_OUT = 27.5, 35.5        # 側面フレームの内面・外面。後輪の内側の面は約40
SEAT, SLOT_TOP = 42.0, 123.0    # 溝の高さ81（本体77.2。ケース込みで80まで）
SLOT_Y0, SLOT_Y1 = 36.0, 49.0   # 溝の前後13（本体7.9。すき間はスポンジで詰める）
TOP = 129.0
BACK_Y0, FRONT_Y1 = 28.0, 57.0  # 後ろの柱の後面、前の柱の前面
RAIL_Z0, RAIL_Z1 = 30.0, 40.0   # 後輪の上端26と中のネジ台25より上を通す腕
RING_Y0, RING_Y1 = 1.5, 9.5     # 2つ穴の台の後ろ（板の後端11.7）を回る輪
FOOT_Y0, FOOT_Y1 = 138.0, 146.8
LEG_IN, LEG_Y1 = 19.5, 67.0     # ケース上面に立つ足。モーターのカバーは X-17〜16
TIE_Z0, TIE_Z1 = 43.0, 53.0
PEG_Z0, PEG_Z1 = 70.0, 76.0     # 横止めバンドを掛ける出っ張り
STUB_TOP = 82.0                 # 側面フレーム側の前の柱。これより上は内側へ寄せ、背面カメラを避ける
STRAP_Y, STRAP_W = 88.6, 6.0    # 結束バンドの溝
EDGE_R = 1.5

GROOVE = [(44.8, SEAT, 0), (44.8, SEAT - 1.5, 0), (40.2, SEAT - 1.5, 0), (40.2, SEAT, 0)]   # 音量・電源ボタンを押さないための溝

# (Y, Z, 角の半径)。側面フレームの外形1本。前側が開いた形で、内側の前柱と天井の腕でつながって輪になる
SIDE = [[
    (RING_Y0, RAIL_Z0, 3.0), (FOOT_Y0, RAIL_Z0, 4.0), (FOOT_Y0, BOSS_TOP, 2.5), (FOOT_Y1, BOSS_TOP, 2.5), (FOOT_Y1, RAIL_Z1, 4.0),
    (STRAP_Y + STRAP_W / 2, RAIL_Z1, 0), (STRAP_Y + STRAP_W / 2, RAIL_Z1 - 1.2, 0), (STRAP_Y - STRAP_W / 2, RAIL_Z1 - 1.2, 0), (STRAP_Y - STRAP_W / 2, RAIL_Z1, 0),
    (80.0, RAIL_Z1, 5.0), (FRONT_Y1, 64.0, 4.0), (FRONT_Y1, PEG_Z0, 1.5), (FRONT_Y1 + 5, PEG_Z0, 2.0), (FRONT_Y1 + 5, PEG_Z1, 2.0), (FRONT_Y1, PEG_Z1, 1.5),
    (FRONT_Y1, STUB_TOP, 3.0), (SLOT_Y1, STUB_TOP, 3.0), (SLOT_Y1, SEAT, 3.0), *GROOVE, (SLOT_Y0, SEAT, 3.0),
    (SLOT_Y0, SLOT_TOP, 4.0), (FRONT_Y1, SLOT_TOP, 0), (FRONT_Y1, TOP, 3.0), (BACK_Y0, TOP, 4.0),
    (BACK_Y0, PEG_Z1, 1.5), (BACK_Y0 - 5, PEG_Z1, 2.0), (BACK_Y0 - 5, PEG_Z0, 2.0), (BACK_Y0, PEG_Z0, 1.5), (BACK_Y0, 62.0, 4.0), (12.0, RAIL_Z1, 5.0), (RING_Y0, RAIL_Z1, 3.0),
]]

E = X_IN + 1.0  # 側面フレームへ1mm重ねる


def leg(s):
    """XZ断面。ケースの上面に立つ足。外側は後輪を避けて上がる"""
    return [(s * LEG_IN, CASE_TOP, 1.5), (s * X_IN, CASE_TOP, 1.5), (s * X_IN, RAIL_Z0, 4.0), (s * (X_IN + 6), RAIL_Z0, 0),
            (s * (X_IN + 6), RAIL_Z0 + 1, 0), (s * E, RAIL_Z0 + 1, 0), (s * E, RAIL_Z1, 0), (s * LEG_IN, RAIL_Z1, 0)]


def root(s, y, d, r):
    """横の部材の面(Y=y)と側面フレームの内面がつくる内角を埋める、凹んだ丸み（XY断面）。d は部材から離れる向き"""
    return [(s * E, y - d, 0), (s * E, y + d * r, 0), (s * X_IN, y + d * r, 0), (s * X_IN, y, r),
            (s * (X_IN - r), y, 0), (s * (X_IN - r), y - d, 0)]


# YZ断面。溝の底・前の柱・天井が1続き。X 19.5〜27.5
PORTAL = [[(SLOT_Y0, RAIL_Z0 + 4, 0), (FRONT_Y1, RAIL_Z0 + 4, 0), (FRONT_Y1, TOP, 3.0), (BACK_Y0, TOP, 4.0), (BACK_Y0, SLOT_TOP, 0),
           (SLOT_Y1, SLOT_TOP, 4.0), (SLOT_Y1, SEAT, 3.0), *GROOVE, (SLOT_Y0, SEAT, 0)]]
# XZ断面。左右をつなぐ梁（溝の前側の下／溝の後ろ側で台の上／台の後ろの輪）
TIE = [[(-LEG_IN - 1, RAIL_Z0 + 5, 0), (-LEG_IN, RAIL_Z0 + 5, 0), (-LEG_IN, TIE_Z0, 5.0), (LEG_IN, TIE_Z0, 5.0), (LEG_IN, RAIL_Z0 + 5, 0), (LEG_IN + 1, RAIL_Z0 + 5, 0),
        (LEG_IN + 1, TIE_Z1 + 8, 0), (LEG_IN, TIE_Z1 + 8, 0), (LEG_IN, TIE_Z1, 5.0), (-LEG_IN, TIE_Z1, 5.0), (-LEG_IN, TIE_Z1 + 8, 0), (-LEG_IN - 1, TIE_Z1 + 8, 0)]]
BACK = [[(-E, 55, 0), (-X_IN, 55, 0), (-X_IN, 61, 5.0), (X_IN, 61, 5.0), (X_IN, 55, 0), (E, 55, 0),
         (E, 77, 0), (X_IN, 77, 0), (X_IN, 70, 5.0), (-X_IN, 70, 5.0), (-X_IN, 77, 0), (-E, 77, 0)]]
RING = [[(-E, RAIL_Z0, 0), (E, RAIL_Z0, 0), (E, RAIL_Z1, 0), (-E, RAIL_Z1, 0)]]
# XY断面。2つ穴の台（X -23.1〜17.3）の左右の当て。すき間1.3
PAD = [[(-E, 27.0, 0), (-X_IN, 27.0, 0), (-24.4, 29.0, 1.0), (-24.4, SLOT_Y0, 1.0), (-E, SLOT_Y0, 0)],
       [(E, 21.0, 0), (X_IN, 21.0, 0), (18.6, 29.0, 1.0), (18.6, SLOT_Y0, 1.0), (E, SLOT_Y0, 0)]]
# 左の足の前：ケースの前の縁(Y62)に掛かって、後ろへずれるのを止める
HOOK = [[(63.3, 15.0, 1.0), (LEG_Y1, 15.0, 1.0), (LEG_Y1, RAIL_Z0, 0), (63.3, RAIL_Z0, 0)]]



def cap(s, d, r=5.0):
    """天井の下の内角を埋める丸み（XZ断面）。d は柱から離れる向き（+1 外、-1 内）"""
    x = lambda v: s * (X_IN + d * v)
    return [(x(-1), SLOT_TOP + 1, 0), (x(r), SLOT_TOP + 1, 0), (x(r), SLOT_TOP, 0), (x(0), SLOT_TOP, r), (x(0), SLOT_TOP - r, 0), (x(-1), SLOT_TOP - r, 0)]


# (名前, 平面, 輪郭, 開始, 長さ)
CROSS = [
    ("02_Legs_R4_Multi", "XZ", [leg(1), leg(-1)], SLOT_Y0, LEG_Y1 - SLOT_Y0),
    ("03_Portal_R", "YZ", PORTAL, LEG_IN, E - LEG_IN),
    ("04_Portal_L", "YZ", PORTAL, -E, E - LEG_IN),
    ("05_Tie_Beam_R5", "XZ", TIE, SLOT_Y1, FRONT_Y1 - SLOT_Y1),
    ("06_Back_Beam_R5", "XZ", BACK, BACK_Y0, SLOT_Y0 - BACK_Y0),
    ("07_Rear_Ring", "XZ", RING, RING_Y0, RING_Y1 - RING_Y0),
    ("08_Ring_Roots_R5_Multi", "XY", [root(s, RING_Y1, 1, 5.0) for s in (1, -1)], RAIL_Z0, RAIL_Z1 - RAIL_Z0),
    ("09_Block_Pads_Multi", "XY", PAD, 44.0, 14.0),
    ("10_Case_Hook_L", "YZ", HOOK, -X_IN, X_IN - LEG_IN),
    ("11_Post_Roots_R4_Multi", "XY", [root(s, FRONT_Y1, 1, 4.0) for s in (1, -1)], RAIL_Z1 - 1, 19.0),
    ("12_Leg_Roots_R4_Multi", "XY", [root(s, LEG_Y1, 1, 4.0) for s in (1, -1)], RAIL_Z0, RAIL_Z1 - RAIL_Z0),
    ("13_Cap_Rear_R5_Multi", "XZ", [cap(s, -1) for s in (1, -1)], BACK_Y0, SLOT_Y0 - BACK_Y0),
    ("14_Cap_Front_R5_Multi", "XZ", [cap(s, 1) for s in (1, -1)], SLOT_Y1, FRONT_Y1 - SLOT_Y1),
]
# 前の足の裏のくぼみ：ネジの頭の逃げ。前へ抜ける
POCKET_R, POCKET_H = 2.9, 1.3
POCKET = [[(s * BOSS[0] - POCKET_R, BOSS[1] - POCKET_R - 0.6, 2.4), (s * BOSS[0] + POCKET_R, BOSS[1] - POCKET_R - 0.6, 2.4),
           (s * BOSS[0] + POCKET_R, FOOT_Y1 + 1, 0), (s * BOSS[0] - POCKET_R, FOOT_Y1 + 1, 0)] for s in (1, -1)]


def rounded(poly):
    """[(a,b,r)] → [('L',p,q) | ('A',p,mid,q)]。角の丸みを円弧に置き換えた閉じた輪郭"""
    n, cor = len(poly), []
    for i in range(n):
        (px, py, _), (x, y, r), (qx, qy, _) = poly[i - 1], poly[i], poly[(i + 1) % n]
        if r <= 0:
            cor.append(((x, y), None, (x, y), 0.0))
            continue
        a, b = math.hypot(px - x, py - y), math.hypot(qx - x, qy - y)
        u, v = ((px - x) / a, (py - y) / a), ((qx - x) / b, (qy - y) / b)
        half = math.acos(max(-1, min(1, u[0] * v[0] + u[1] * v[1]))) / 2
        t = r / math.tan(half)
        w = (u[0] + v[0], u[1] + v[1])
        wl = math.hypot(*w)
        d = r / math.sin(half) - r
        cor.append(((x + u[0] * t, y + u[1] * t), (x + w[0] / wl * d, y + w[1] / wl * d),
                    (x + v[0] * t, y + v[1] * t), t))
    segs = []
    for i in range(n):
        s, m, e, t = cor[i]
        nx = cor[(i + 1) % n]
        if m:
            segs.append(("A", s, m, e))
        length = math.hypot(poly[(i + 1) % n][0] - poly[i][0], poly[(i + 1) % n][1] - poly[i][1])
        if t + nx[3] > length + 1e-6:
            raise ValueError("角の丸みが辺に収まらない: %s" % (poly[i],))
        if length - t - nx[3] > 1e-6:
            segs.append(("L", e, nx[0]))
    return segs
