"""AE86 スマホ固定治具 v2.5 の寸法（mm）。Fusion用スクリプトと build123d の検証が同じ値を読む。

座標: X=車幅(中心0) / Y=後端0→前 / Z=車体の底0。
車体の寸法は 12/29 の写真から測った値（measure_v2_5/）。chassis_twin の STEP は前側と後ろの箱が実物と違う。
"""
import math

# --- 車体側（写真から。±1〜2mm）
CASE_TOP = 20.5     # 後ろのケースの上面。後ろの足4つはここに載る
BOSS_TOP = 17.8     # 前輪のすぐ後ろのネジ台(X±29, Y146)の上面。前の足はここに載る
BOSS = (29.1, 146.0)

# --- 治具
X_IN, X_OUT = 27.5, 35.5        # 側面フレームの内面・外面（厚さ8）
SHELF_Z0, SHELF_TOP = 43.0, 48.0    # 銀の金具(40.5)の上を通る棚。スマホはこの上に載る
SLOT_Y0, SLOT_Y1 = 38.0, 53.0   # スマホのすき間 15（2つ穴の台の前端35より前）
SLOT_H = 82.0                   # Note 10+ の幅77.2＋ケース
CAP_Z0 = SHELF_TOP + SLOT_H
TOP = CAP_Z0 + 5.0
TOWER_Y0, TOWER_Y1 = 22.0, 66.0
POST_Y0, POST_Y1 = 95.0, 109.0  # アーチの柱＝トラスの節
ROOF_Z0, ROOF_Z1 = 66.0, 71.0
RAIL_Z0, RAIL_Z1 = 30.0, 38.0   # 後輪の上端26と中のネジ台25より上を通す
FOOT_Y0, FOOT_Y1 = 138.0, 146.8 # 前の足。操舵の箱(Y148.2〜)の手前まで
NODE = (106.0, 73.0)            # 筋交いの中心線が通る点
SLOPE = -39.0 / 34.0
HALF = 4.0 * math.hypot(1, SLOPE)   # 幅8の筋交いの、縦方向の半幅
EDGE_R = 1.5                    # 外側の面のふちの丸み


def brace(y, side):
    """筋交いの上端(+1)／下端(-1)の高さ"""
    return NODE[1] + SLOPE * (y - NODE[0]) + side * HALF


def brace_y(z, side):
    return NODE[0] + (z - NODE[1] - side * HALF) / SLOPE


# (Y, Z, 角の半径)
OUTLINE = [
    (14.0, RAIL_Z0, 3.0), (FOOT_Y0, RAIL_Z0, 4.0), (FOOT_Y0, BOSS_TOP, 2.5), (FOOT_Y1, BOSS_TOP, 2.5),
    (FOOT_Y1, brace(FOOT_Y1, 1), 5.0),
    (TOWER_Y1, brace(TOWER_Y1, 1), 5.0), (TOWER_Y1, TOP, 4.0),
    (TOWER_Y0, TOP, 4.0), (TOWER_Y0, 95.0, 5.0), (14.0, 58.0, 5.0),
]
WIN_SLOT = [(SLOT_Y0, SHELF_TOP, 3.0), (SLOT_Y1, SHELF_TOP, 3.0),
            (SLOT_Y1, CAP_Z0, 3.0), (SLOT_Y0, CAP_Z0, 3.0)]
WIN_REAR = [(74.0, RAIL_Z1, 4.0), (POST_Y0, RAIL_Z1, 4.0),
            (POST_Y0, brace(POST_Y0, -1), 4.0), (TOWER_Y1, brace(TOWER_Y1, -1), 4.0),
            (TOWER_Y1, 56.0, 5.0), (74.0, 48.0, 5.0)]
WIN_FRONT = [(POST_Y1, RAIL_Z1, 3.0), (brace_y(RAIL_Z1, -1), RAIL_Z1, 3.0),
             (POST_Y1, brace(POST_Y1, -1), 3.0)]
SIDE = [OUTLINE, WIN_SLOT, WIN_REAR, WIN_FRONT]

E = X_IN + 1.0  # 左右をつなぐ部材は側面フレームへ1mm重ねる
# XZ 断面 (X, Z, R) → Y方向へ押し出す
FRONT_RING = [
    [(-E, SHELF_Z0, 0), (E, SHELF_Z0, 0), (E, CAP_Z0 + 1, 0), (-E, CAP_Z0 + 1, 0)],
    [(-X_IN, SHELF_TOP, 5.0), (X_IN, SHELF_TOP, 5.0), (X_IN, CAP_Z0, 5.0), (-X_IN, CAP_Z0, 5.0)],
]
REAR_GUSSET = [[(-E, 123.0, 0), (-X_IN, 123.0, 0), (-X_IN, CAP_Z0, 5.0), (X_IN, CAP_Z0, 5.0),
                (X_IN, 123.0, 0), (E, 123.0, 0), (E, CAP_Z0 + 1, 0), (-E, CAP_Z0 + 1, 0)]]
ARCH = [[(-E, 54.0, 0), (-X_IN, 54.0, 0), (-X_IN, ROOF_Z0, 8.0), (X_IN, ROOF_Z0, 8.0),
         (X_IN, 54.0, 0), (E, 54.0, 0), (E, ROOF_Z1 + 3, 0), (X_IN, ROOF_Z1 + 3, 0),
         (X_IN, ROOF_Z1, 3.0), (-X_IN, ROOF_Z1, 3.0), (-X_IN, ROOF_Z1 + 3, 0), (-E, ROOF_Z1 + 3, 0)]]
# 後ろの足。モーターのカバー(X -17〜16)の両脇でケースの上面に立つ。外側は後輪を避けて上がる
LEG_IN, LEG_Y0, LEG_Y1 = 19.5, 37.0, 66.0   # 前後の面は棚とそろえる
LEG = [[(LEG_IN, CASE_TOP, 1.5), (X_IN, CASE_TOP, 1.5), (X_IN, RAIL_Z0, 4.0), (X_IN + 6, RAIL_Z0, 0),
        (X_IN + 6, RAIL_Z0 + 1, 0), (E, RAIL_Z0 + 1, 0), (E, SHELF_Z0 + 1, 0), (-E, SHELF_Z0 + 1, 0),
        (-E, RAIL_Z0 + 1, 0), (-X_IN - 6, RAIL_Z0 + 1, 0), (-X_IN - 6, RAIL_Z0, 0), (-X_IN, RAIL_Z0, 4.0),
        (-X_IN, CASE_TOP, 1.5), (-LEG_IN, CASE_TOP, 1.5), (-LEG_IN, SHELF_Z0, 5.0), (LEG_IN, SHELF_Z0, 5.0)]]


# かかと。2つ穴の台(X -23.1〜17.4)の外側に置き、真上に抜けるようにする
HEEL_IN, HEEL_Y0, HEEL_Y1, HEEL_Z1 = 24.3, 18.0, 29.0, 41.0


def heel(s):
    return [[(s * HEEL_IN, CASE_TOP, 1.0), (s * X_IN, CASE_TOP, 1.0), (s * X_IN, RAIL_Z0, 4.0), (s * (X_IN + 6), RAIL_Z0, 0),
             (s * (X_IN + 6), RAIL_Z0 + 1, 0), (s * E, RAIL_Z0 + 1, 0), (s * E, 46.0, 0), (s * X_IN, 46.0, 0),
             (s * X_IN, HEEL_Z1, 2.8), (s * HEEL_IN, HEEL_Z1, 0)]]


def root(s, y, d, r):
    """足の面(Y=y)と側面フレームの内面がつくる内角を埋める、凹んだ丸み（XY断面）。d は足から離れる向き"""
    return [(s * E, y - d, 0), (s * E, y + d * r, 0), (s * X_IN, y + d * r, 0), (s * X_IN, y, r),
            (s * (X_IN - r), y, 0), (s * (X_IN - r), y - d, 0)]


# YZ 断面 → X方向へ押し出す。天板の角は側面フレームの丸みと同じ輪郭にする
CAP = [[(TOWER_Y0, CAP_Z0, 0), (TOWER_Y1, CAP_Z0, 0), (TOWER_Y1, TOP, 4.0), (TOWER_Y0, TOP, 4.0)]]
# XY 断面 (X, Y, R) → Z方向へ押し出す
SHELF = [[(-E, 32.0, 0), (-X_IN, 32.0, 0), (-X_IN, 37.0, 4.0), (X_IN, 37.0, 4.0), (X_IN, 32.0, 0),
          (E, 32.0, 0), (E, TOWER_Y1 + 4, 0), (X_IN, TOWER_Y1 + 4, 0), (X_IN, TOWER_Y1, 4.0),
          (-X_IN, TOWER_Y1, 4.0), (-X_IN, TOWER_Y1 + 4, 0), (-E, TOWER_Y1 + 4, 0)]]
ROOF = [[(-E, POST_Y0, 0), (E, POST_Y0, 0), (E, POST_Y1 + 3, 0), (X_IN, POST_Y1 + 3, 0),
         (X_IN, POST_Y1, 3.0), (-X_IN, POST_Y1, 3.0), (-X_IN, POST_Y1 + 3, 0), (-E, POST_Y1 + 3, 0)]]

# (名前, 平面, 輪郭, 開始, 長さ)
CROSS = [
    ("02_Phone_Shelf_R4", "XY", SHELF, SHELF_Z0, SHELF_TOP - SHELF_Z0),
    ("03_Front_Ring_R5", "XZ", FRONT_RING, SLOT_Y1, TOWER_Y1 - SLOT_Y1),
    ("04_Top_Cap_R4", "YZ", CAP, -E, 2 * E),
    ("05_Rear_Gusset_R5", "XZ", REAR_GUSSET, TOWER_Y0, SLOT_Y0 - TOWER_Y0),
    ("06_Arch_On_Truss_Node_R8", "XZ", ARCH, POST_Y0, POST_Y1 - POST_Y0),
    ("07_Arch_Roof_Flare_R3", "XY", ROOF, ROOF_Z0, ROOF_Z1 - ROOF_Z0),
    ("08_Rear_Legs_R5", "XZ", LEG, LEG_Y0, LEG_Y1 - LEG_Y0),
    ("09_Heel_R", "XZ", heel(1), HEEL_Y0, HEEL_Y1 - HEEL_Y0),
    ("10_Heel_L", "XZ", heel(-1), HEEL_Y0, HEEL_Y1 - HEEL_Y0),
    ("11_Leg_Roots_R4_Multi", "XY", [root(s, y, d, 4.0) for s in (1, -1) for y, d in ((LEG_Y0, -1), (LEG_Y1, 1))],
     RAIL_Z0, SHELF_Z0 - RAIL_Z0 + 1),
    ("12_Heel_Roots_Multi", "XY", [root(s, y, d, r) for s in (1, -1) for y, d, r in ((HEEL_Y0, -1, 2.0), (HEEL_Y1, 1, 3.0))],
     RAIL_Z0, HEEL_Z1 - RAIL_Z0),
]
HOLE_CY = (TOWER_Y0 + TOWER_Y1) / 2
HOLES = [(sx * 12.0, HOLE_CY + sy * 12.0, 1.7) for sx in (-1, 1) for sy in (-1, 1)] + [(0.0, HOLE_CY, 3.25)]
# 前の足の裏のくぼみ：ネジの頭にかぶせて左右と前へのずれを止める (中心X, 中心Y, 半径)。前へ抜ける溝にする
POCKET_R, POCKET_H = 2.9, 1.3
POCKET = [[(s * BOSS[0] - POCKET_R, BOSS[1] - POCKET_R - 0.6, 2.4), (s * BOSS[0] + POCKET_R, BOSS[1] - POCKET_R - 0.6, 2.4),
           (s * BOSS[0] + POCKET_R, FOOT_Y1 + 1, 0), (s * BOSS[0] - POCKET_R, FOOT_Y1 + 1, 0)] for s in (1, -1)]
# 後ろの足の裏のピン：ケースの穴(X-24.8/23.8, Y42)に入る
PINS = [(s * 24.3, 42.0, 1.6) for s in (1, -1)]
PIN_L = 2.0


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
