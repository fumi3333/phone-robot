"""AE86 スマホ固定治具 v2.6 の寸法（mm）。Fusion用スクリプトと build123d の検証が同じ値を読む。

座標: X=車幅(中心0) / Y=後ろ→前 / Z=車体の底0。車体の寸法は 12/29 の写真から（measure_v2_5/、±1〜2mm）。
部品は4つの役目だけ：受け（重さ）、前の柱（前への倒れ）、つなぎの梁（左右を1つに、バンドを掛ける）、前の足（前への転び）。
後ろへの倒れは車体の「2つ穴の台」（前面 Y35、上端 Z57）が受けるので、治具の後ろの柱は作らない。
"""
import math

# --- 車体側
CASE_TOP = 20.5     # 後ろのケースの上面
BLOCK_Y = 35.0      # 2つ穴の台の前面。スマホの後ろ側の支え
BOSS_TOP = 17.8     # 前輪のすぐ後ろのネジ台の上面
BOSS = (29.1, 146.0)

# --- 治具
X_IN, X_OUT = 27.5, 35.5        # 側面フレームの内面・外面（厚さ8）
SEAT = 42.0                     # スマホの下端。銀の金具(40.5)の上
SEAT_Y0 = 36.0
POST_Y0, POST_Y1 = 50.0, 58.0   # 前の柱。台の前面から15空ける（ケース込み）
POST_TOP = 94.0                 # スマホの重心(約81)より上まで
RAIL_Z0, RAIL_Z1 = 30.0, 40.0   # 後輪の上端26と中のネジ台25より上を通す腕
FOOT_Y0, FOOT_Y1 = 138.0, 146.8 # 前の足。操舵の箱(Y148.2〜)の手前まで
RIB = (66.0, 88.0)              # 柱と腕の付け根の三角の補強（柱側の高さZ、腕側の位置Y）
TIE_Z0, TIE_Z1 = 43.0, 53.0     # 左右をつなぐ梁
LEG_IN = 19.5                   # モーターのカバー(X -17〜16)の両わきに立つ足の内面
EDGE_R = 1.5

# (Y, Z, 角の半径)。外形1本だけ。窓はない
OUTLINE = [
    (SEAT_Y0, RAIL_Z0, 0), (FOOT_Y0, RAIL_Z0, 4.0), (FOOT_Y0, BOSS_TOP, 2.5), (FOOT_Y1, BOSS_TOP, 2.5),
    (FOOT_Y1, RAIL_Z1, 4.0), (RIB[1], RAIL_Z1, 5.0), (POST_Y1, RIB[0], 5.0), (POST_Y1, POST_TOP, 3.0),
    (POST_Y0, POST_TOP, 3.0), (POST_Y0, SEAT, 3.0), (SEAT_Y0, SEAT, 2.0),
]
SIDE = [OUTLINE]

E = X_IN + 1.0  # 側面フレームへ1mm重ねる


def leg(s):
    """XZ断面。ケースの上面に立つ足。外側は後輪を避けて上がる"""
    return [(s * LEG_IN, CASE_TOP, 1.5), (s * X_IN, CASE_TOP, 1.5), (s * X_IN, RAIL_Z0, 4.0), (s * (X_IN + 6), RAIL_Z0, 0),
            (s * (X_IN + 6), RAIL_Z0 + 1, 0), (s * E, RAIL_Z0 + 1, 0), (s * E, RAIL_Z0 + 5, 0), (s * LEG_IN, RAIL_Z0 + 5, 0)]


def root(s, y, d, r):
    """足の面(Y=y)と側面フレームの内面がつくる内角を埋める、凹んだ丸み（XY断面）。d は足から離れる向き"""
    return [(s * E, y - d, 0), (s * E, y + d * r, 0), (s * X_IN, y + d * r, 0), (s * X_IN, y, r),
            (s * (X_IN - r), y, 0), (s * (X_IN - r), y - d, 0)]


# YZ断面。受けから梁の前面までを1つの丸みでつなぐ
SEAT_PAD = [[(SEAT_Y0, RAIL_Z0 + 4, 0), (POST_Y1, RAIL_Z0 + 4, 0), (POST_Y1, TIE_Z1, 0), (POST_Y0, TIE_Z1, 0),
             (POST_Y0, SEAT, 3.0), (SEAT_Y0, SEAT, 2.0)]]
# XZ断面。左右をつなぐ梁
TIE = [[(-E, RAIL_Z0 + 5, 0), (-LEG_IN, RAIL_Z0 + 5, 0), (-LEG_IN, TIE_Z0, 5.0), (LEG_IN, TIE_Z0, 5.0), (LEG_IN, RAIL_Z0 + 5, 0),
        (E, RAIL_Z0 + 5, 0), (E, TIE_Z1 + 8, 0), (X_IN, TIE_Z1 + 8, 0), (X_IN, TIE_Z1, 4.0),
        (-X_IN, TIE_Z1, 4.0), (-X_IN, TIE_Z1 + 8, 0), (-E, TIE_Z1 + 8, 0)]]

# (名前, 平面, 輪郭, 開始, 長さ)
CROSS = [
    ("02_Legs_R4_Multi", "XZ", [leg(1), leg(-1)], SEAT_Y0, POST_Y1 - SEAT_Y0),
    ("03_Seat_R", "YZ", SEAT_PAD, LEG_IN, E - LEG_IN),
    ("04_Seat_L", "YZ", SEAT_PAD, -E, E - LEG_IN),
    ("05_Tie_Beam_R5", "XZ", TIE, POST_Y0, POST_Y1 - POST_Y0),
    ("06_Leg_Roots_R4_Multi", "XY", [root(s, POST_Y1, 1, 4.0) for s in (1, -1)], RAIL_Z0, TIE_Z1 - RAIL_Z0),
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
