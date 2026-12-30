"""検査用の車体。car_from_photos.py に、耳・床の段・側壁・車軸を足し、12/29の右側の写真で測り直した所を直したもの。"""
import car_from_photos as C
from build123d import Cylinder, Pos, Rot, scale
import car_detailed as D
K = 1.02
def parts():
    p = C.parts()
    case = C.box(-28.3, 28.3, 15.5, 62, 0, C.CASE_TOP)
    for x, y in ((-24.8,42.3),(23.8,41.6),(-24.5,58.5),(23.5,58),(-26.1,19.7),(25,20)): case -= C.cyl(x, y, 2.3, C.CASE_TOP-3, C.CASE_TOP+1)
    p["後ろのケース"] = case
    p["赤い基板（動かせる）"] = C.box(12, 25, 74, 103, 26, 55)   # 内側へ寄せた位置
    p["床と側壁"] = D.tub(); p["耳"] = D.ears(); p["後ろのバンパーとネジ台"] = D.tail(); p["スイッチ"] = C.box(13, 23.7, 68.5, 76, 2, 11)
    for s, n in ((-1, "L"), (1, "R")):
        p["後輪"+n] = Pos(s*47.7, 29, 5.5)*Rot(0, 90, 0)*Cylinder(20.25, 16)      # 内側の面 X39.7
        p["車軸"+n] = Pos(s*36, 29, 6)*Rot(0, 90, 0)*Cylinder(3.6, 9)
        p["軸受け"+n] = C.box(min(s*28.3, s*31.5), max(s*28.3, s*31.5), 22.6, 34.2, 0, 12.8)
    p["低い箱"] = D.lowbox(); p["接着剤"] = D.glue(); p["端子"] = D.term(); p["耳の穴の黒い線"] = D.earwire()
    for k in ("床", "床のふちL", "床のふちR", "前の箱", "2つ穴の台（上）", "2つ穴の台（柱）"): p.pop(k)
    for n, x, y in (("L", -29.9, 146), ("R", 29.9, 145.8)): p["前ネジ台"+n] = D.post(x, y); p["前ネジ頭"+n] = D.screw(x, y, 18.1)
    p["中ネジ台L"] = D.boss(-29.9, 112.5, 25.2, z0=0); p["中ネジ台R"] = D.boss(29.9, 112.4, 25, z0=0)   # 左右の間隔61（本人の実測）
    p["中ネジ頭L"] = D.screw(-29.9, 112.5, 25.2); p["中ネジ頭R"] = D.screw(29.9, 112.4, 25)
    p["モーターのカバー"] = D.cover(); p["2つ穴の台"] = D.block(); p["銀の金具"] = D.bracket()
    p["電池ボックス"] = D.fbox(); p["操舵の箱"] = D.servo()
    return {k: scale(v, by=K, about=(0, 0, 0)) for k, v in p.items()}   # 12/29の定規入りの真上の写真（1〜17cm）に合わせる
