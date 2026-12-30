"""AE86 スマホ固定カバー v3.8 の寸法（mm）。Fusion用スクリプトと build123d の検証が同じ値を読む。

ペットボトルのカバーと同じ考え方：前・後ろ・左右・上を板で囲い、スマホは横から差し、下を車体の谷へ落とす。内側へ出る棒は無い。
左右の腕は電池ボックスの両わきに沿わせ、車体にセロハンテープで止める。車のネジは外さない。腕の底のくぼみへ中のネジの頭が入り、前後のずれを止める。足は、前のくぼみの床・ケースの上・ケースの後ろとわきの床に着く。車軸の上は Z28 で越える。
座標: X=車幅(中心0) / Y=後ろ→前 / Z=車体の底0。車体の寸法は写真から（measure_v2_5/、±1〜2mm。12/29の定規入りの真上の写真で全体を1.02倍に直した）。
"""
import math

CASE_TOP = 20.92                 # 後ろのケースの上面
X_IN, X_OUT = 30.0, 35.0        # 横の板。後輪の内側の面は約39.7、ケースの側面は約28.3
# スマホは、下を13（モーターのカバー）と14（2つ穴の台）の間の谷へ差し込み、画面側を14の天板のふちに当てる。前へ TILT 度傾く。
TILT = math.radians(5.5)
P0 = (35.95, 37.3)               # スマホの画面側・下の角。谷の前は銀の金具（後ろの面 48.7）で止まる。口の広さ13は本人の実測
SLOT_T, SLOT_H, SLACK = 13.0, 85.0, 1.0   # 溝の厚さと高さ。スマホの場所は12（ケース込みの実測10＋余裕2）。画面側へ1mm逃がし、残りはスポンジで詰める


def tilted(u, v):
    """スマホに沿った座標（u=画面側から前へ、v=下から上へ）を (Y, Z) へ"""
    return P0[0] + u * math.cos(TILT) + v * math.sin(TILT), P0[1] - u * math.sin(TILT) + v * math.cos(TILT)


def slot_y(u, z):
    """溝の面（u 一定の斜めの線）が高さ z で通る Y"""
    return P0[0] + u / math.cos(TILT) + (z - P0[1]) * math.tan(TILT)


SLOT_TOP = round(tilted(0, SLOT_H)[1], 1)
SLOT_Y0, SLOT_Y1 = 34.5, 58.6    # 後ろの板の前の面、前の板の後ろの面。スマホは横の板の斜めの溝で受ける
BACK_Y0, FRONT_Y1 = 29.5, 64.6   # 後ろの板の後面、前の板の前面（板の厚さ 後ろ5・前6）
TOP = SLOT_TOP + 6.0
LOW = 28.0
ARM_LOW, ARM_TOP = 27.5, 39.0       # 車軸と後輪(上端26)を越える高さ
REAR_Y0, REAR_Y1 = 6.2, 11.2    # ケースのすぐ後ろの板
REAR_FOOT = 2.45                 # 後ろの床（溝の底）は 2.1〜3.2。溝は |X| 30〜35.5・Y 6.2〜22（12/29の写真2枚）
REAR_IN = 5.0                   # 溝の内側は床に段があるので、足は外側の5mmだけを着ける
STUB_TOP = 82.0                 # 横の板の前側はここまで。上は背面カメラが見える
EDGE_R = 1.5
E = X_IN + 1.0                  # 横の板へ1mm重ねる

U0, U1 = -SLACK, SLOT_T - SLACK
GROOVE = [(*tilted(u, v), 0) for u, v in ((7.0, 0), (7.0, -1.5), (3.0, -1.5), (3.0, 0))]   # 音量・電源ボタンを押さないための溝

# (Y, Z, 角の半径)。横の板
SIDE = [[
    (REAR_Y0, 8.0, 0), (REAR_Y0 + 1.0, 6.5, 0), (REAR_Y0 + 1.0, REAR_FOOT, 0), (REAR_Y1, REAR_FOOT, 0), (REAR_Y1, LOW, 5.0), (82.0, LOW, 0), (82.0, 39.0, 2.0), (FRONT_Y1, 64.0, 5.0), (FRONT_Y1, STUB_TOP, 2.0), (slot_y(U1, STUB_TOP), STUB_TOP, 2.0),
    (*tilted(U1, 0), 3.0), *GROOVE, (*tilted(U0, 0), 1.0), (slot_y(U0, SLOT_TOP), SLOT_TOP, 4.0), (FRONT_Y1, SLOT_TOP, 0), (FRONT_Y1, TOP, 3.0), (BACK_Y0, TOP, 3.0),
    (BACK_Y0, 62.0, 4.0), (15.0, 40.0, 5.0), (REAR_Y0, 40.0, 3.0),
]]
# XZ断面。前の板：下端はケースの上に載る。下の開口はモーターのカバーと銀の金具の逃げ、上は窓
FRONT = [[(-E, LOW, 0), (-28.0, LOW, 0), (-28.0, CASE_TOP, 1.0), (-19.5, CASE_TOP, 1.0), (-19.5, 43.0, 5.0), (19.5, 43.0, 5.0), (19.5, CASE_TOP, 1.0), (28.0, CASE_TOP, 1.0), (28.0, LOW, 0), (E, LOW, 0),
          (E, STUB_TOP, 0), (27.5, STUB_TOP, 3.0), (27.5, TOP, 0), (-27.5, TOP, 0), (-27.5, STUB_TOP, 3.0), (-E, STUB_TOP, 0)],
         [(-19.5, 53.0, 5.0), (19.5, 53.0, 5.0), (19.5, SLOT_TOP, 5.0), (-19.5, SLOT_TOP, 5.0)]]
# 後ろの板：2つ穴の台をまたぐ
BACK = [[(-E, LOW, 0), (-29.5, LOW, 0), (-29.5, CASE_TOP, 1.0), (-26.6, CASE_TOP, 1.0), (-26.6, 60.5, 5.0), (26.6, 60.5, 5.0), (26.6, CASE_TOP, 1.0), (29.5, CASE_TOP, 1.0), (29.5, LOW, 0), (E, LOW, 0),
         (E, TOP, 0), (-E, TOP, 0)],
        [(-27.5, 70.5, 5.0), (27.5, 70.5, 5.0), (27.5, SLOT_TOP, 5.0), (-27.5, SLOT_TOP, 5.0)]]
# ケースのすぐ後ろの板と、まっすぐ下りる足
REAR = [[(-E, REAR_IN + 2, 0), (-X_IN, REAR_IN + 2, 0), (-X_IN, REAR_IN, 0), (-22.0, REAR_IN, 2.0), (-22.0, 30.0, 5.0), (22.0, 30.0, 5.0), (22.0, REAR_IN, 2.0), (X_IN, REAR_IN, 0), (X_IN, REAR_IN + 2, 0), (E, REAR_IN + 2, 0),
         (E, 37.0, 0), (X_IN, 37.0, 0), (X_IN, 40.0, 0), (-X_IN, 40.0, 0), (-X_IN, 37.0, 0), (-E, 37.0, 0)]]
SEATS = [[(SLOT_Y0 - 1, LOW, 0), (SLOT_Y1 + 1, LOW, 0), (SLOT_Y1 + 1, tilted(U1, 0)[1], 0), (*tilted(U1, 0), 0), *GROOVE, (*tilted(U0, 0), 0), (SLOT_Y0 - 1, tilted(U0, 0)[1], 0)]]
SEAT_IN = 24.8                  # 14の天板（|X| 23.6 まで）の外。真上から降ろす時に当たらない
ROOF = [[(SLOT_Y0 - 1, SLOT_TOP, 0), (SLOT_Y1 + 1, SLOT_TOP, 0), (SLOT_Y1 + 1, TOP, 0), (SLOT_Y0 - 1, TOP, 0)]]


A_IN, A_OUT = 27.2, 41.5        # 腕の幅14.3。電池ボックスの側面は 26.5
SCR_M = (30.5, 114.7, 25.9)     # 左右の間隔61（本人の実測）。 中のネジ台（X, Y, 受けの高さ）。台の上面は 25.5〜25.7。ネジの頭は約1.2出る
SCR_F = (30.5, 148.6, 20.3)     # 左右の間隔61。 前のネジ台。上面は 19.9（床から21.4。12/29の写真2枚）
ARM_BOT = SCR_M[2]                # まん中の足より前の、腕の底の高さ
WEB, HEAD = 2.6, 1.6             # 受けの層の厚さ、ネジの頭をよけるくぼみの深さ
STEP_Y = 147.0                   # ここから前は操舵の箱をよけて、内側の面を X30 にする


def arm(s):
    """XY断面。横の板から電池ボックスのわきに沿って、前のネジ台まで。上から見て切り欠きの無い1本の棒"""
    return [(s * x, y, r) for x, y, r in (
        (30.5, 50.5, 0), (34.5, 50.5, 0), (34.5, 52.0, 4.0), (38.5, 58.0, 4.0), (38.5, 72.0, 5.0), (A_OUT, 86.0, 5.0), (A_OUT, 153.0, 2.0), (30.0, 153.0, 0), (30.0, STEP_Y, 0), (A_IN, STEP_Y, 0), (A_IN, 70.0, 5.0), (30.5, 62.0, 5.0))]


def under(s):
    """まん中の足より前は、腕の底を受けと同じ高さまで下げて、下の段を無くす（XY断面）"""
    return [(s * x, y, r) for x, y, r in ((32.0, 67.5, 0), (37.8, 67.5, 0), (37.8, 72.0, 0), (38.5, 72.0, 0), (A_OUT, 86.0, 5.0), (A_OUT, 109.0, 0), (A_IN, 109.0, 0), (A_IN, 76.0, 0), (32.0, 76.0, 0))]


def under2(s):
    return [(s * x, y, 0) for x, y in ((A_IN, 120.4), (A_OUT, 120.4), (A_OUT, 139.0), (A_IN, 139.0))]


def pad(s, scr, y0, y1, xf):
    """ネジ台に載る受け（XY断面）。ネジの頭（直径約4.3）をよけるくぼみ（幅5.4）は電池ボックスの側へ開く。上は腕でふさがる"""
    x, y, _ = scr
    e = 33.8
    return [(s * a, c, r) for a, c, r in ((A_IN, y0, 0), (A_OUT, y0, 0), (A_OUT, y1, 0), (xf, y1, 0), (xf, y + 2.7, 0), (e, y + 2.7, 1.5), (e, y - 2.7, 1.5), (A_IN, y - 2.7, 0))]


def column(s):
    """前のネジ台へ下りる柱（XY断面）"""
    return [(s * a, c, r) for a, c, r in ((A_IN, 138.0, 0), (A_OUT, 138.0, 0), (A_OUT, 153.0, 2.0), (30.0, 153.0, 0), (30.0, STEP_Y, 0), (A_IN, STEP_Y, 0))]


# 前のくぼみの床に立つ足。外の面は腕とそろえる。前のネジ台（|X| 34.0 まで）と低い箱（Y139.7 まで）の間に入る
FLOOR_F = -1.5
FOOT_IN, FOOT_Y0, FOOT_Y1 = 34.8, 140.4, 146.6


def foot_f(s):
    return [[(s * x, z, r) for x, z, r in ((FOOT_IN, FLOOR_F, 0.8), (A_OUT, FLOOR_F, 0.8), (A_OUT, ARM_LOW + 3, 0), (FOOT_IN, ARM_LOW + 3, 0))]]


# 前の足の付け根。前後を斜めに太らせる（YZ断面）
FOOT_HIP = [[(138.0, SCR_F[2] + 1, 0), (138.0, SCR_F[2], 0), (FOOT_Y0, 15.6, 0), (FOOT_Y1, 15.6, 0), (149.6, SCR_F[2], 0), (149.6, SCR_F[2] + 1, 0)]]


# 後ろの平らな床に立つ足（YZ断面）
FLOOR = 2.45    # 後ろの平らな床は約2.4（写真2枚）
FOOT_R = [[(57.5, FLOOR, 1.0), (68.5, FLOOR, 1.0), (68.5, ARM_TOP - 5, 0), (57.5, ARM_TOP - 5, 0)]]


def root(s, x, y, dx, dy, r):
    """縦の内角を埋める凹んだ丸み。角 (x,y) から dx, dy の向きへ r"""
    return [(s * (x - dx), y - dy, 0), (s * (x + dx * r), y - dy, 0), (s * (x + dx * r), y, 0), (s * x, y, r), (s * x, y + dy * r, 0), (s * (x - dx), y + dy * r, 0)]


def rootz(y, d, r):
    """足と腕の間の凹んだ丸み（YZ）。足の面 y から d の向きへ r"""
    return [[(y - d, ARM_BOT + 1, 0), (y + d * r, ARM_BOT + 1, 0), (y + d * r, ARM_BOT, 0), (y, ARM_BOT, r), (y, ARM_BOT - r, 0), (y - d, ARM_BOT - r, 0)]]


ROOTS, ROOTF = rootz(68.5, 1, 6.0), rootz(138.0, -1, 7.0)

# 右の腕の上の、ケーブルを巻く突起2本（YZ断面）。L字で、返しは外向き。1mのケーブルの余り約85cmを、太さ4で横2列×縦3段の6周で巻く
HOOK_X0, HOOK_X1 = 35.5, 41.5       # 外の面は腕とそろえる。巻いたケーブルが腕の内側（27.2）より中へ出ない
HOOK_A, HOOK_B = 92.0, 145.0      # 巻く面（後ろの突起の後ろの面、前の突起の前の面）。1周目は約13cm
HOOK_IN, HOOK_LIP, HOOK_T = 6.5, 8.0, 3.0   # 柱の厚さ、返しの出、返しの厚さ
HOOK_Z = ARM_TOP + 14.0           # 返しの下の面。4mmを3段＋逃げ2


def hook(y, d):
    """巻く面 y、返しの向き d（後ろ −1、前 +1）"""
    q = lambda a, z, r: (y + d * a, z, r)
    return [[q(-HOOK_IN - 2, ARM_TOP - 1, 0), q(2, ARM_TOP - 1, 0), q(2, ARM_TOP, 0), q(0, ARM_TOP, 1.5), q(0, HOOK_Z, 1.5), q(HOOK_LIP, HOOK_Z, 1.0), q(HOOK_LIP, HOOK_Z + HOOK_T, 1.0),
             q(-HOOK_IN, HOOK_Z + HOOK_T, 2.0), q(-HOOK_IN, ARM_TOP, 1.5), q(-HOOK_IN - 2, ARM_TOP, 0)]]


# (名前, 平面, 輪郭, 開始, 長さ)
CROSS = [
    ("02_Front_Panel", "XZ", FRONT, SLOT_Y1, FRONT_Y1 - SLOT_Y1),
    ("03_Back_Panel", "XZ", BACK, BACK_Y0, SLOT_Y0 - BACK_Y0),
    ("04_Rear_Panel_Legs", "XZ", REAR, REAR_Y0, REAR_Y1 - REAR_Y0),
    ("05_Seat_R", "YZ", SEATS, SEAT_IN, E - SEAT_IN),
    ("06_Seat_L", "YZ", SEATS, -E, E - SEAT_IN),
    ("07_Roof_R", "YZ", ROOF, 19.5, E - 19.5),
    ("08_Roof_L", "YZ", ROOF, -E, E - 19.5),
    ("09_Arms_Multi", "XY", [arm(1), arm(-1)], ARM_LOW, ARM_TOP - ARM_LOW),
    ("10_Floor_Foot_R", "YZ", FOOT_R, 32.0, 5.8),
    ("11_Floor_Foot_L", "YZ", FOOT_R, -37.8, 5.8),
    ("15_Mid_Rests_Multi", "XY", [pad(s, SCR_M, SCR_M[1] - 6.0, SCR_M[1] + 6.0, A_IN) for s in (1, -1)], SCR_M[2], WEB),
    ("16_Front_Columns_Multi", "XY", [column(1), column(-1)], SCR_F[2] + HEAD, ARM_LOW + 1 - SCR_F[2] - HEAD),
    ("17_Front_Rests_Multi", "XY", [pad(s, SCR_F, 138.0, 153.0, 30.0) for s in (1, -1)], SCR_F[2], WEB),
    ("18b_Arm_Under_Multi", "XY", [f(s) for f in (under, under2) for s in (1, -1)], ARM_BOT, ARM_LOW + 1 - ARM_BOT),
    ("22_Cable_Hook_Rear_R", "YZ", hook(HOOK_A, -1), HOOK_X0, HOOK_X1 - HOOK_X0),
    ("23_Cable_Hook_Front_R", "YZ", hook(HOOK_B, 1), HOOK_X0, HOOK_X1 - HOOK_X0),
    ("24_Front_Foot_R", "XZ", foot_f(1), FOOT_Y0, FOOT_Y1 - FOOT_Y0),
    ("25_Front_Foot_L", "XZ", foot_f(-1), FOOT_Y0, FOOT_Y1 - FOOT_Y0),
    ("26_Front_Foot_Hip_R", "YZ", FOOT_HIP, FOOT_IN + 0.7, A_OUT - FOOT_IN - 0.7),
    ("27_Front_Foot_Hip_L", "YZ", FOOT_HIP, -A_OUT, A_OUT - FOOT_IN - 0.7),
    ("12_Rear_Roots_R4_Multi", "XY", [root(s, X_IN, REAR_Y1, -1, 1, 4.0) for s in (1, -1)], 30.0, 10.0),
    ("13_Front_Roots_R4_Multi", "XY", [root(s, X_IN, FRONT_Y1, -1, 1, 4.0) for s in (1, -1)], LOW, 38.0),
    ("14_Back_Roots_R4_Multi", "XY", [root(s, X_IN, BACK_Y0, -1, -1, 4.0) for s in (1, -1)], LOW, 25.0),
    ("18_Foot_Root_R", "YZ", ROOTS, 32.0, 5.8),
    ("19_Foot_Root_L", "YZ", ROOTS, -37.8, 5.8),
    ("20_Front_Root_R", "YZ", ROOTF, A_IN, A_OUT - A_IN),
    ("21_Front_Root_L", "YZ", ROOTF, -A_OUT, A_OUT - A_IN),
]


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
