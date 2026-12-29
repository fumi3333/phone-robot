"""AE86 スマホ固定カバー v3.1 の寸法（mm）。Fusion用スクリプトと build123d の検証が同じ値を読む。

ペットボトルのカバーと同じ考え方：前・後ろ・左右・上を板で囲い、スマホは横から差す。内側へ出る棒は無い。
足は、後ろのケースのすぐ後ろ／ケースの上／ケースのわきの平らな床／車体の前のくぼみ。車軸の上は Z28 で越える。耳は使わない（右の耳の穴に黒い線が通っている）。
座標: X=車幅(中心0) / Y=後ろ→前 / Z=車体の底0。車体の寸法は写真から（measure_v2_5/、±1〜2mm）。
"""
import math

CASE_TOP = 20.5                 # 後ろのケースの上面
X_IN, X_OUT = 30.0, 35.0        # 横の板。後輪の内側の面は約39.7、ケースの側面は約28.3
SEAT, SLOT_TOP = 42.0, 123.0    # 溝の高さ81（本体77.2）
SLOT_Y0, SLOT_Y1 = 36.0, 49.0   # 溝の前後13（本体7.9。すき間はスポンジで詰める）
BACK_Y0, FRONT_Y1 = 31.0, 54.0  # 後ろの板の後面、前の板の前面（板の厚さ5）
TOP = 129.0
LOW, ARM_TOP = 28.0, 38.0       # 車軸と後輪(上端26)を越える高さ
REAR_Y0, REAR_Y1 = 6.2, 11.2    # ケースのすぐ後ろの板
REAR_FOOT = 2.4                 # 後ろの床（溝の底）は 2.1〜3.2。溝は |X| 30〜35.5・Y 6.2〜22（12/29の写真2枚）
REAR_IN = 5.0                   # 溝の内側は床に段があるので、足は外側の5mmだけを着ける
STUB_TOP = 82.0                 # 横の板の前側はここまで。上は背面カメラが見える
EDGE_R = 1.5
E = X_IN + 1.0                  # 横の板へ1mm重ねる

GROOVE = [(44.8, SEAT, 0), (44.8, SEAT - 1.5, 0), (40.2, SEAT - 1.5, 0), (40.2, SEAT, 0)]   # 音量・電源ボタンを押さないための溝

# (Y, Z, 角の半径)。横の板
SIDE = [[
    (REAR_Y0, 8.0, 0), (REAR_Y0 + 1.0, 6.5, 0), (REAR_Y0 + 1.0, REAR_FOOT, 0), (REAR_Y1, REAR_FOOT, 0), (REAR_Y1, LOW, 5.0), (60.0, LOW, 0), (60.0, 42.0, 3.0), (FRONT_Y1, 52.0, 4.0), (FRONT_Y1, STUB_TOP, 2.0), (SLOT_Y1, STUB_TOP, 2.0),
    (SLOT_Y1, SEAT, 3.0), *GROOVE, (SLOT_Y0, SEAT, 3.0), (SLOT_Y0, SLOT_TOP, 4.0), (FRONT_Y1, SLOT_TOP, 0), (FRONT_Y1, TOP, 3.0), (BACK_Y0, TOP, 3.0),
    (BACK_Y0, 62.0, 4.0), (15.0, 40.0, 5.0), (REAR_Y0, 40.0, 3.0),
]]
# XZ断面。前の板：下端はケースの上に載る。下の開口はモーターのカバーと銀の金具の逃げ、上は窓
FRONT = [[(-E, LOW, 0), (-28.0, LOW, 0), (-28.0, CASE_TOP, 1.0), (-19.5, CASE_TOP, 1.0), (-19.5, 43.0, 5.0), (19.5, 43.0, 5.0), (19.5, CASE_TOP, 1.0), (28.0, CASE_TOP, 1.0), (28.0, LOW, 0), (E, LOW, 0),
          (E, STUB_TOP, 0), (27.5, STUB_TOP, 3.0), (27.5, TOP, 0), (-27.5, TOP, 0), (-27.5, STUB_TOP, 3.0), (-E, STUB_TOP, 0)],
         [(-19.5, 53.0, 5.0), (19.5, 53.0, 5.0), (19.5, SLOT_TOP, 5.0), (-19.5, SLOT_TOP, 5.0)]]
# 後ろの板：2つ穴の台をまたぐ
BACK = [[(-E, LOW, 0), (-29.5, LOW, 0), (-29.5, CASE_TOP, 1.0), (-26.0, CASE_TOP, 1.0), (-26.0, 60.5, 5.0), (26.0, 60.5, 5.0), (26.0, CASE_TOP, 1.0), (29.5, CASE_TOP, 1.0), (29.5, LOW, 0), (E, LOW, 0),
         (E, TOP, 0), (-E, TOP, 0)],
        [(-27.5, 70.5, 5.0), (27.5, 70.5, 5.0), (27.5, SLOT_TOP, 5.0), (-27.5, SLOT_TOP, 5.0)]]
# ケースのすぐ後ろの板と、まっすぐ下りる足
REAR = [[(-E, REAR_IN + 2, 0), (-X_IN, REAR_IN + 2, 0), (-X_IN, REAR_IN, 0), (-22.0, REAR_IN, 2.0), (-22.0, 30.0, 5.0), (22.0, 30.0, 5.0), (22.0, REAR_IN, 2.0), (X_IN, REAR_IN, 0), (X_IN, REAR_IN + 2, 0), (E, REAR_IN + 2, 0),
         (E, 37.0, 0), (X_IN, 37.0, 0), (X_IN, 40.0, 0), (-X_IN, 40.0, 0), (-X_IN, 37.0, 0), (-E, 37.0, 0)]]
SEATS = [[(SLOT_Y0 - 1, 33.0, 0), (SLOT_Y1 + 1, 33.0, 0), (SLOT_Y1 + 1, SEAT, 0), *GROOVE, (SLOT_Y0 - 1, SEAT, 0)]]
ROOF = [[(SLOT_Y0 - 1, SLOT_TOP, 0), (SLOT_Y1 + 1, SLOT_TOP, 0), (SLOT_Y1 + 1, TOP, 0), (SLOT_Y0 - 1, TOP, 0)]]


def arm(s):
    """XY断面。横の板から電池ボックスのわきの上を通って、車体の前のくぼみの上まで"""
    return [(s * 30.5, 44.0, 0), (s * 33.5, 44.0, 0), (s * 33.5, 55.0, 6.0), (s * 41.0, 70.0, 6.0), (s * 41.0, 146.2, 2.0), (s * 34.4, 146.2, 2.0), (s * 34.4, 76.0, 6.0), (s * 30.5, 68.0, 5.0)]


# 床に立つ足（YZ断面）。12/29の写真から、後ろの平らな所は |X| 31〜40・Y 55.5〜68.5、前のくぼみは |X| 34.5〜43.5・Y 140〜147
FLOOR = 2.4    # 後ろの平らな床は約2.4（写真2枚）
FLOOR_F = -1.0   # 真横の写真で、前のくぼみの床は 0 より低い。長い分は削って合わせる
FOOT_R = [[(56.5, FLOOR, 1.0), (67.0, FLOOR, 1.0), (67.0, ARM_TOP, 0), (56.5, ARM_TOP, 0)]]
FOOT_F = [[(140.6, FLOOR_F, 1.0), (146.2, FLOOR_F, 1.0), (146.2, ARM_TOP, 0), (140.6, ARM_TOP, 0)]]


def root(s, x, y, dx, dy, r):
    """縦の内角を埋める凹んだ丸み。角 (x,y) から dx, dy の向きへ r"""
    return [(s * (x - dx), y - dy, 0), (s * (x + dx * r), y - dy, 0), (s * (x + dx * r), y, 0), (s * x, y, r), (s * x, y + dy * r, 0), (s * (x - dx), y + dy * r, 0)]


def rootz(y, d, r):
    """足と腕の間の凹んだ丸み（YZ）。足の面 y から d の向きへ r"""
    return [[(y - d, LOW + 1, 0), (y + d * r, LOW + 1, 0), (y + d * r, LOW, 0), (y, LOW, r), (y, LOW - r, 0), (y - d, LOW - r, 0)]]


ROOTS, ROOTF = rootz(67.0, 1, 5.0), rootz(140.6, -1, 6.0)

# (名前, 平面, 輪郭, 開始, 長さ)
CROSS = [
    ("02_Front_Panel", "XZ", FRONT, SLOT_Y1, FRONT_Y1 - SLOT_Y1),
    ("03_Back_Panel", "XZ", BACK, BACK_Y0, SLOT_Y0 - BACK_Y0),
    ("04_Rear_Panel_Legs", "XZ", REAR, REAR_Y0, REAR_Y1 - REAR_Y0),
    ("05_Seat_R", "YZ", SEATS, 19.5, E - 19.5),
    ("06_Seat_L", "YZ", SEATS, -E, E - 19.5),
    ("07_Roof_R", "YZ", ROOF, 19.5, E - 19.5),
    ("08_Roof_L", "YZ", ROOF, -E, E - 19.5),
    ("09_Arms_Multi", "XY", [arm(1), arm(-1)], LOW, ARM_TOP - LOW),
    ("10_Floor_Foot_R", "YZ", FOOT_R, 30.8, 5.7),
    ("11_Floor_Foot_L", "YZ", FOOT_R, -36.5, 5.7),
    ("16_Front_Foot_R", "YZ", FOOT_F, 34.4, 4.6),
    ("17_Front_Foot_L", "YZ", FOOT_F, -39.0, 4.6),
    ("12_Rear_Roots_R4_Multi", "XY", [root(s, X_IN, REAR_Y1, -1, 1, 4.0) for s in (1, -1)], 30.0, 10.0),
    ("13_Front_Roots_R4_Multi", "XY", [root(s, X_IN, FRONT_Y1, -1, 1, 4.0) for s in (1, -1)], LOW, 14.0),
    ("14_Back_Roots_R4_Multi", "XY", [root(s, X_IN, BACK_Y0, -1, -1, 4.0) for s in (1, -1)], LOW, 25.0),
    ("18_Foot_Root_R", "YZ", ROOTS, 34.4, 2.1),
    ("19_Foot_Root_L", "YZ", ROOTS, -36.5, 2.1),
    ("20_Front_Root_R", "YZ", ROOTF, 34.4, 4.6),
    ("21_Front_Root_L", "YZ", ROOTF, -39.0, 4.6),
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
