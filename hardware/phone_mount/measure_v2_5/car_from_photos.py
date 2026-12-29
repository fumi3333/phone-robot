"""12/29の写真から起こした車体の簡易モデル（箱と円柱）。単位mm、誤差は±1〜2mm。
chassis_twin/AE86_chassis_twin.step は前側の段・後ろの箱・赤い基板の位置が実物と違うため、治具の検査にはこちらを使う。"""
from pathlib import Path
from build123d import Axis, Box, Compound, Cylinder, Plane, Polyline, Pos, Rot, extrude, export_step, make_face
CASE_TOP, BOSS_TOP = 20.5, 17.8
def box(x0, x1, y0, y1, z0, z1): return Pos((x0+x1)/2, (y0+y1)/2, (z0+z1)/2)*Box(x1-x0, y1-y0, z1-z0)
def cyl(x, y, r, z0, z1): return Pos(x, y, (z0+z1)/2)*Cylinder(r, z1-z0)
def tyre(x, y): return Pos(x, y, 6.5)*Rot(0, 90, 0)*Cylinder(20.5, 20)
def blk():
    return extrude(make_face(Plane.YZ*Polyline((11.7,46.5),(35,54.5),(35,56.7),(11.7,48.8),close=True)), 40.5).moved(Pos(-23.1,0,0))
def wall(x0, x1):   # 前の箱の、高さが2段の側面形
    return extrude(make_face(Plane.YZ*Polyline((93,8),(147.5,8),(147.5,31.4),(135,31.7),(128.4,28.5),(93,28.8),close=True)), x1-x0).moved(Pos(x0,0,0))
def parts():
    case = box(-28.3, 27.3, 13, 62, 0, CASE_TOP)
    for x, y in ((-24.8,42.3),(23.8,41.6),(-24.5,58.5),(23.5,58),(-26.1,19.7),(25,20)): case -= cyl(x, y, 2.3, CASE_TOP-3, CASE_TOP+1)
    return {
        "後ろのケース": case, "モーターのカバー": box(-17, 16, 39.7, 62, 0, 35.5), "銀の金具": box(-14, 13.5, 44, 64, 35, 40.5),
        "2つ穴の台（上）": blk(), "2つ穴の台（柱）": box(-17, 16.5, 14, 35, 0, 46.5), "後ろ右の短い柱": cyl(22, 32, 2.8, 0, 26.4),
        "モーターと基板": box(-13, 9, 62, 75, 0, 36), "前の箱": wall(-25.7, 25.2), "箱の柱A": cyl(-20.2, 111.8, 2.5, 25, 36.5), "箱の柱B": cyl(-17.4, 102, 2.5, 25, 39.2),
        "前ネジ台L": cyl(-29.2,146,3.6,0,BOSS_TOP), "前ネジ台R": cyl(29,145.8,3.6,0,BOSS_TOP), "前ネジ頭L": cyl(-29.2,146,2.1,BOSS_TOP,BOSS_TOP+1.2), "前ネジ頭R": cyl(29,145.8,2.1,BOSS_TOP,BOSS_TOP+1.2),
        "中ネジ台L": cyl(-28.8,112.5,3.6,0,25.2), "中ネジ台R": cyl(27.7,112.4,3.6,0,25), "小さい柱L": cyl(-27.8,130.7,1.6,0,17.5), "小さい柱R": cyl(27,130.7,1.6,0,17.5),
        "操舵の箱": box(-27.5, 29.4, 148.2, 168, 0, 27.6), "床": box(-42, 42, 62, 150, 0, 3), "床のふちL": box(-45,-40,62,150,0,16), "床のふちR": box(40,45,62,150,0,16),
        "ESP32": Pos(2.2,121.5,38.5)*Rot(0,0,9.2)*Box(28,52,7), "配線の範囲": box(-10, 24, 84, 124, 42, 62.8),
        "後輪L": tyre(-46.5,29), "後輪R": tyre(46.5,29), "前輪L": tyre(-46.5,183.5), "前輪R": tyre(46.5,183.5),
        "赤い基板（動かせる）": box(27, 37.5, 74, 103, 26, 55)}
if __name__ == "__main__":
    export_step(Compound(children=list(parts().values())), str(Path(__file__).with_name("car_from_photos.step"))); print(len(parts()))
