"""12/29の写真から起こした車体の細かいCAD。部品ごとの形・穴・ネジ・配線まで作る。単位mm、車体の底がZ=0、誤差は±1〜2mmの見込み。
写真に写っていない面（底、箱の内側、カバーの中）は、つながるように補った形。GUESS の部品は見た目の補助。"""
from pathlib import Path
from math import cos, sin, radians, pi
from build123d import *
H = Path(__file__).resolve().parent
def box(x0,x1,y0,y1,z0,z1): return Pos((x0+x1)/2,(y0+y1)/2,(z0+z1)/2)*Box(abs(x1-x0),abs(y1-y0),abs(z1-z0))
def cyl(x,y,r,z0,z1): return Pos(x,y,(z0+z1)/2)*Cylinder(r,z1-z0)
def cylx(x0,x1,y,z,r): return Pos((x0+x1)/2,y,z)*Rot(0,90,0)*Cylinder(r,x1-x0)
def cyly(x,y0,y1,z,r): return Pos(x,(y0+y1)/2,z)*Rot(90,0,0)*Cylinder(r,y1-y0)
def plan(pts,z0,z1): return Pos(0,0,z0)*extrude(make_face(Polyline(*pts,close=True)),z1-z0)
def side(pts,x0,x1): return Pos(x0,0,0)*extrude(make_face(Plane.YZ*Polyline(*pts,close=True)),x1-x0)   # (Y,Z)の側面形
def vfil(s,r):   # 縦の角だけ丸める
    try: return fillet(s.edges().filter_by(Axis.Z),r)
    except Exception: return s
def top(s,r):
    try: return chamfer(s.edges().group_by(Axis.Z)[-1],r)
    except Exception: return s
def wire(r,*p): 
    l = Spline(*p); return sweep(Plane(l@0,z_dir=l%0)*Circle(r),path=l)
def screw(x,y,z,r=2.1):   # 十字ネジの頭
    return cyl(x,y,r,z,z+1.2)-box(x-1.3,x+1.3,y-.3,y+.3,z+.5,z+2)-box(x-.3,x+.3,y-1.3,y+1.3,z+.5,z+2)
def boss(x,y,z,r=3.6,z0=1): return cyl(x,y,r,z0,z)-cyl(x,y,1.2,z-6,z+1)
def post(x,y,z=19.5,r=3.45):   # 前のネジ台：太い頭（高さ5.2）、細い柱、外へ広がるリブ。ネジの頭は1mmほど沈む（12/29の写真）
    o = 1 if x>0 else -1; b = z-5.2
    s = cyl(x,y,r,b,z)+cyl(x,y,2.5,-1.6,b)
    for dx,dy,w in ((o,0,7.0),(0,1,4.2),(0,-1,4.2)):
        p = [(2,-1.6),(w,-1.6),(3.0,b),(2,b)]
        s += (Pos(0,y-.5,0)*Pos(0,1,0)*extrude(make_face(Plane.XZ*Polyline(*[(x+dx*u,v) for u,v in p],close=True)),1)) if dx else (Pos(x-.5,0,0)*extrude(make_face(Plane.YZ*Polyline(*[(y+dy*u,v) for u,v in p],close=True)),1))
    return s-cyl(x,y,2.6,z-1.4,z+1)
def tub():
    out = [(-45.6,52),(-39.6,51.5),(-38.2,49.6),(-38.2,-5),(38,-5),(38,49.6),(39.4,51.8),(44.5,52),(45.4,77.5),(45.7,100),(43.6,112.5),(43.4,137),(43.7,148.7),(30.5,152.5),(30,168),(-30,168),(-29.5,153),(-44,149),(-43.4,130.5),(-43.8,115.5),(-46,100.5),(-46,78)]
    s = plan(out,-3.5,17); inn = offset(make_face(Polyline(*out,close=True)),-2.2,kind=Kind.INTERSECTION)
    s -= Pos(0,0,-1.5)*extrude(inn,31)
    s += plan(out,-3,2.4)&box(-60,60,-6,72,-4,2.4)   # 後ろの床は約2.4（12/29の写真2枚）。前のくぼみは約-1.5
    cut = side([(-10,4.3),(38,4.3),(40,9.5),(52,11.2),(77,12.4),(78.2,17),(103,15.5),(118.5,-.5),(149,-.5),(149.2,7.2),(156,7.2),(170,6),(170,40),(-10,40)],-60,60)   # ふちの高さの変化
    s -= cut
    s -= plan([(-38.3,80.7),(-26,80.7),(-26,75.6),(-38.3,75.6)],-9,4)+plan([(24,80.4),(36,80.4),(36,75.3),(24,75.3)],-9,4)   # 床の穴
    for x in (-32.2,30): s += (cyl(x,78,9,-1.5,5)-cyl(x,78,7.4,-1,9)-box(x-10,x+10,78,90,0,9))
    s -= box(-60,60,23.5,34.5,2.4,20)   # 車軸の通り道
    s += box(-29.4,-24,2,14,2,3.8)+box(24,29.4,2,14,2,3.8)   # 後ろの溝の内側の段
    s += cyl(-14.4,76.8,5.8,-1.5,11)-cyl(-14.4,76.8,1.7,4,12)
    for x,y in ((-42,113),(41.8,113)): s += box(x-.8,x+.8,y-.6,y+.6,-1.5,11)   # 壁の内側のリブ
    s += box(-44,-38.3,61.9,62.7,-1.5,8)+box(38.3,43,61.9,62.7,-1.5,8)   # 平らな床に出ている薄いリブ（12/29の写真）
    for x in (-38.2,38.2): s += cyl(x,143,2.6,-1.6,-1.45)
    # 前の四角いへこみ：床はネジ台のまわりとほぼ同じ高さ（本人の指摘）。低い仕切りの高さと台の厚みは写真からの目安
    f = box(-27.8,-10.5,152.8,166,-1.6,3.5)-box(-26.5,-11.8,154,164.8,-2,9)
    s += f+box(-24.5,-18,154,161,-1.6,.5)+cyl(-21.2,157.5,2.6,-1.6,1)
    return s
def ears():
    s = None
    for sg in (-1,1):
        x = sg*48; e = box(min(sg*45,sg*51),max(sg*45,sg*51),78.3,100.3,5,7)-cyl(x,88.6,1.7,0,10)
        e += box(min(sg*45,sg*52),max(sg*45,sg*52),78.8,80.3,5,20)+box(min(sg*45,sg*52),max(sg*45,sg*52),98,99.6,5,21)
        s = e if s is None else s+e
    return s
def case():
    s = top(vfil(box(-28.3,28.3,15.5,62,0,20.5),2.5),.6)
    for x,y in ((-24.8,42.3),(23.8,41.6),(-24.5,58.5),(23.5,58),(-26.1,19.7),(25,20)): s -= cyl(x,y,2.3,10,30)
    s -= box(-15.3,12,35.2,39.9,9,30)+plan([(12,39.9),(14.5,30),(12,30)],9,30)   # 歯車が見える開口
    s -= box(-9,-6,14.5,16.5,12.5,15)+box(2,5,14.5,16.5,12.5,15)+box(-6.5,1.5,14.5,16.5,8,11.5)
    return s
COVER = [(32.4,19),(62.3,19),(62.3,35.4),(42.85,35.4),(32.4,28)]   # (Y,Z)。斜面の上の角は、14の前の面から8（本人の実測）
def cover():   # 後ろ側は端から端まで続く1枚の斜面。14の前の面と「レ」の形の谷を作る。両端だけ14の柱のわきへ回り込む
    s = top(side(COVER,-17.2,16),.5)
    return s-box(-15.8,14.6,20,35,18,40)
def sum_parts(l):
    a = l[0]
    for q in l[1:]: a = a+q
    return a
def bracket():   # 銀の金具（コの字）
    o = vfil(box(-13.9,12.4,47.75,64.4,39.2,40.5),1.6)-box(-12.4,10.9,49.35,66,30,50)   # 後ろの端は、14の前の面から13（本人の実測）
    return o+box(-13.9,-12.4,47.75,57,35.6,40.5)+box(10.9,12.4,47.75,57,35.6,40.5)
def block():   # 2つ穴の台：上がゆるく反った板（前のふちは柱より約2前へ出て、下へ丸まる）＋中空の柱（前は垂直、後ろは下ほど前へ寄る）
    prof = make_face(Plane.YZ*(Spline((11.7,48.8),(20,53),(29,55.8),(35,56.6),(37,55.6))+Line((37,55.6),(36.2,54.4))+Spline((36.2,54.4),(35,55),(29,54.2),(20,51.4),(11.7,47.2))+Line((11.7,47.2),(11.7,48.8))))
    pl = Pos(-23.1,0,0)*extrude(prof,40.4,dir=(1,0,0))
    pl = pl & (Pos(-2.9,24.35,50)*extrude(RectangleRounded(40.4,25.3,3),20,both=True))
    for x in (-11.9,11.7): pl -= cyl(x,23,4.6,40,60)
    c = side([(20,20.5),(35,20.5),(35,55),(30,54.5),(20,51.5),(14,48.4),(19.2,24.5)],-15.6,14.4)
    for x in (-11.9,11.7): c -= cyl(x,23,4.2,24,60)
    for x0,x1 in ((-17.2,-15.6),(14.4,16)): c += box(x0,x1,18,21,36,51)   # 腕
    return pl+c
def motor():
    c = cyly(-1.2,62.3,72.5,24,12) & box(-12.2,9.9,60,75,14.5,33.6)
    c += cyly(-1.2,72.5,73.2,24,3.5); return c
def mpcb(): return (cyly(-1.2,72.6,74,24,12.6) & box(-13,11,70,76,13,36))
def fbox():
    # 左右対称。後ろは左右とも同じ所まで来ていて、まん中だけシャフトを通すために空いている（12/29の真上の写真と本人の指摘）
    s = side([(93,2),(148.6,2),(148.6,30.9),(133,31.7),(127.3,28.5),(93.2,29)],-26,26)-side([(94.5,1),(147,1),(147,29.4),(133,30.2),(127.3,27),(94.5,27.4)],-24.5,24.5)
    s -= box(-9.8,9.8,92,109,-1,40)
    s += box(-11.3,11.3,108.2,109.7,2,28.5)+box(-11.3,-9.8,93,109,2,28.5)+box(9.8,11.3,93,109,2,28.5)
    for x,y,z in ((-20.2,110.8,36.5),(-17.9,101,39.2),(17.9,101,39.2)): s += cyl(x,y,2.6,27,z); s -= cyl(x,y,1,z-8,z+1)
    s += box(-22.2,-17,143,146.2,30,33.2)
    return s
def lowbox(): return box(-42.15,-26,84.5,137,-1.6,14)+box(26,42.15,84.5,137,-1.6,14)   # 電池4本の層。幅86は本人の実測（12/30）   # 枠の内側に収まる。電池ボックスのわきの低い箱（12/29の写真2枚）
def glue():   # 端子を留めた黄色い接着剤：左後ろ（耳のすぐ内側）と前
    return Pos(-34.5,82,17)*Sphere(3)+box(-42,-33,82,84.5,14,17.5)+Pos(-18,151,28)*Sphere(3)+box(-22,-10,149,151,26,30)
def earwire(): return wire(1.0,(48,88.6,3),(47.6,88,10),(42,84,17),(34,78,19),(24,74,17))   # 右の耳の穴を通る黒い線
def term(): return cyly(-34.4,78.8,82,17.2,1.3)
def servo():
    s = vfil(box(-9.9,21.5,149.2,163.5,0,35),1.2)+box(21,28.2,148.4,159,0,27.6)
    s -= box(-4.5,1.6,151,153.5,33.5,36)
    s += box(-3.8,.9,153,159,35,36)
    return top(s,.6)
def front_cover():
    o = [(-21.5,194),(19.5,193.8),(28,187),(35,182.6),(36,179.5),(34.5,176.5),(21.5,165.2),(-23,165.4),(-36,176.6),(-37.6,180),(-36,183)]
    s = plan(o,10,26); s -= side([(182.4,26.2),(196,14.5),(196,40),(182.4,40)],-60,60)
    for x,y in ((-34,180),(32.4,179.5)): s -= box(x-6 if x<0 else x-3.6,x+3.6 if x<0 else x+6,y-7,y+7,20,40); s -= cyl(x,y,2.2,18.5,21)
    s -= cyl(-21.8,169.9,2.7,15,30)+cyl(19.2,169.5,2.7,15,30)
    s -= cyl(-15.3,192.5,2.3,14,40)+cyl(14.3,192.3,2.3,14,40)
    s += cyl(-5.9,190.5,2.1,14,22)+cyl(4.2,190.2,2.1,14,22)
    s += cyly(-1,163.4,167,26.5,1.6)+box(-3.4,1.4,166,167.2,25,29.5)
    return s
def bumper():
    s = plan([(-34.6,214.5),(33,214),(25.5,208.5),(25.5,195),(-27,195.4),(-26.6,208.5)],-6,8)-plan([(-32,213),(30.6,212.6),(23.7,207.7),(23.7,193),(-25.2,193),(-24.8,207.7)],-4.5,20)
    for x in (-15,12.9): s += cyl(x,206,4.4,-5,4)
    for x0,x1 in ((-23,-6.8),(4.8,20.8)): s += box(x0,x1,199.8,201,-4,8)
    return s
def splitter():
    c = Spline((-47.5,210.5),(-46,215),(-36,221.6),(-27,225.3),(-11,227.7),(2.6,227.9),(15.2,226.7),(29.6,222.6),(38.6,217),(45,210.5))
    s = extrude(make_face(c+Polyline((45,210.5),(45.8,207),(32,207.3),(27.4,200),(-27.5,200),(-38.4,208.7),(-47.5,210.5))),2.4)
    return Pos(0,1.5,-10.5)*s
def tail():
    o = [(-50.3,5),(-50.4,1.5),(-42,-6.8),(-35.5,-8.4),(-13.8,-8.6),(39.6,-7.2),(41.5,-3.3),(47.2,2.3),(46.6,5),(38,6),(-38,5.8)]
    s = plan(o,-4,5)-Pos(0,0,-2)*extrude(offset(make_face(Polyline(*o,close=True)),-1.6,kind=Kind.INTERSECTION),20)
    s -= box(-38.2,38,-5,8,-1,20); s = max(s.solids(),key=lambda q:q.volume)
    for x,y in ((-34.6,-.2),(32.9,.1)): s += cyl(x,y,3.8,-4,8.3)
    return s
def wheel(x,y,steer=0,w=18.5):
    sg = 1 if x>0 else -1; r = 20
    t = Rot(0,90,0)*Cylinder(r,w); t = fillet(t.edges(),2.2)-Rot(0,90,0)*Cylinder(14.8,w+2)
    for i in range(-2,3): t -= Pos(i*3,0,0)*Rot(0,90,0)*(Cylinder(r+1,.7)-Cylinder(r-.7,2))
    g = [Rot(i*360/30,0,0)*Pos(sgx*6.7,0,r)*Rot(0,0,sgx*25)*Box(5,.6,1.3) for i in range(30) for sgx in (-1,1)]
    t -= Compound(children=g)
    rim = Rot(0,90,0)*(Cylinder(14.8,w-2)-Cylinder(13.4,w+2)); f = sg*(w/2-1.6)
    rim += Pos(f-sg*6,0,0)*Rot(0,90,0)*Cylinder(13.6,1.2)
    sp = []
    for i in range(5):
        for d in (-1,1): sp.append(Rot(i*72+d*7,0,0)*Pos(f,0,8.6)*Rot(-d*7,0,0)*Box(1.8,1.3,10.8))
    face = sum_parts(sp)+Pos(f,0,0)*Rot(0,90,0)*(Cylinder(14.8,1.8)-Cylinder(13.3,3))+Pos(f-sg*2,0,0)*Rot(0,90,0)*Cylinder(4,5)
    for i in range(5): face += Rot(i*72+36,0,0)*Pos(f-sg*2.5,0,4.9)*Rot(0,90,0)*Cylinder(.8,6)
    nut = Pos(f+sg*1.4,0,0)*Rot(0,sg*90,0)*extrude(RegularPolygon(2.9,6),2)+Pos(f+sg*2.6,0,0)*Rot(0,90,0)*Cylinder(1.4,3)
    m = Pos(x,y,5.5)*Rot(0,0,steer)
    return m*t, m*rim, m*face, m*nut
def esp():
    M = Pos(2.2,121.5,41.6)*Rot(2.2,0,9.2)
    b = Box(28.2,51.6,1.6); b = vfil(b,2)
    for sx in (-1,1):
        for sy in (-1,1): b -= Pos(sx*11.6,sy*23.3,0)*Cylinder(1.6,5)
    m = {}
    m["ESP32 基板"] = M*b
    mod = Pos(-.3,12.9,1.2)*Box(18,25.5,.8); m["ESP32 無線モジュールの板"] = M*mod
    m["ESP32 銀のふた"] = M*top(vfil(Pos(-.3,9.4,3.1)*Box(16,17.5,3),.8),.3)
    m["ESP32 USB-C"] = M*(Pos(0,-23,2.4)*Rot(90,0,0)*extrude(RectangleRounded(9,3.2,1.5),7.4,both=False).moved(Pos(0,0,-3.7)))
    chips = [Pos(3.2,-10,1.5)*Box(5,5,1.4),Pos(-4.5,-7,1.4)*Box(3.4,6.4,1.4),Pos(-5.2,-2,1.3)*Box(4,2,1),Pos(9.2,-18,1.7)*Box(4,3.2,1.8),Pos(-9.2,-18,1.7)*Box(4,3.2,1.8)]
    chips += [Pos(x,y,1.2)*Box(1,1.7,.9) for x in (-1.6,-.2) for y in (-14,-11.5,-9)]
    m["ESP32 部品"] = Compound(children=[M*c for c in chips])
    pins = [Pos(sx*12.7,-19+i*2.6,-3.9)*Box(.64,.64,11) for sx in (-1,1) for i in range(15)]
    m["ESP32 ピン"] = Compound(children=[M*p for p in pins])
    m["ESP32 ピンの台"] = Compound(children=[M*(Pos(sx*12.7,-.8,-2.1)*Box(2.5,38.6,2.5)) for sx in (-1,1)])
    return m
def mx():
    b = box(-.8,.8,-13.5,13.5,-12,12); M = Pos(24,88.5,45)*Rot(12,-14,4)   # 線でぶら下がっていて動かせる。治具の腕の内側へ寄せた位置
    m = {"MX1508 赤い基板": M*b, "MX1508 部品": Compound(children=[M*box(.8,2.4,-3,7,-3,2),M*box(-1.6,-.8,-9,-5,-6,6)]),
         "MX1508 コンデンサ": Compound(children=[M*(Pos(3.4,-6,5)*Rot(0,90,0)*Cylinder(3.1,5.2))])}
    m["MX1508 端子"] = Compound(children=[M*(Pos(-1.2,-11+i*2.6,-10)*Sphere(.9)) for i in range(9)])
    return m
def wires():
    R = [((-29,81,5),(-18,86,14),(-6,93,24),(1,97,33)),((12,150,33),(14.5,140,33),(18,128,34),(16,114,37),(11,104,37),(16,96,36),(27,90,33)),
         ((2,97,36),(1,86,34),(0,79,33),(-4,74.5,30)),((30,78,6),(33,82,16),(35,86,26),(33,86,31)),((14,74,12),(24,77,18),(36,80,24),(38,88,31),(34,92,33))]
    B = [((-18,151,30),(-18.3,142,34),(-17,130,35),(-12,120,37),(-8,108,38)),((10,128,43),(20,128,50),(26,118,57),(24,106,59),(20,98,54),(28,94,46)),
         ((10,127,43),(17,118,52),(21,106,54),(26,96,47),(30,93,40)),((8,122,44),(-2,118,57),(-4,106,62),(2,96,57),(16,92,50),(29,90,44)),((-6,103,42),(4,97,49),(18,98,50),(32,101,48)),
         ((28,86,42),(16,87,48),(2,82,46),(3,77,39),(8,74.5,31))]
    out = {}
    out["赤い線"] = Compound(children=[wire(1.15,*p) for p in R]); out["黒い線"] = Compound(children=[wire(1.0,*p) for p in B]); return out
def cable(G, d=4.0):   # 治具 v3.7 の突起に、太さ d のケーブルを横2列×縦3段で巻いた形（見た目と当たりの確認用）
    o = []
    for j in range(2):
        for k in range(3):
            e = [d*(j+q)+.05 for q in (0, .98)]; z = G.ARM_TOP+1.6+d*k; f = lambda v: vfil(box(G.HOOK_X0-v,G.HOOK_X1+v,G.HOOK_A-v,G.HOOK_B+v,z,z+d*.98),max(v,.3))
            o.append(f(e[1])-f(e[0]))
    return Compound(children=o)
def model():
    t = tub(); cut = lambda a,b: t&box(-70,70,a,b,-20,40)
    m = [("後ろの床",cut(-20,52),"#33383f"),("まん中の床",cut(52,84.5),"#33383f"),("わきの枠",cut(84.5,137),"#33383f"),("前のくぼみの床",cut(137,151.5),"#33383f"),("前の四角いへこみ",cut(151.5,180),"#33383f"),("耳（穴つき）",ears(),"#3b4149"),("後ろのケース",case(),"#3f4650"),("モーターのカバー",cover(),"#4a525d"),
         ("銀の金具",bracket(),"#d6dade"),("2つ穴の台",block(),"#565f6b"),("後ろのモーター",motor(),"#7a828b"),("モーターの基板",mpcb(),"#9c6b3c"),("前の箱",fbox(),"#3e454e"),("操舵の箱",servo(),"#464e58"),("電池ボックスのわきの低い箱",lowbox(),"#3e454e"),("端子の接着剤",glue(),"#c9952c"),("電池の端子",term(),"#d8d2c4"),("右の耳の穴の黒い線",earwire(),"#1b1d20"),
         ("前のカバー",front_cover(),"#4f5864"),("前のバンパー",bumper(),"#3a4048"),("前の張り出し板",splitter(),"#5a7486"),("後ろのバンパー",tail(),"#3a4048")]
    m += [("前のネジ台",post(-29.9,146)+post(29.9,145.8),"#4b535e"),("中のネジ台",boss(-29.9,112.5,25.2)+boss(29.9,112.4,25),"#4b535e"),
          ("細い柱",cyl(-27.8,130.7,1.6,0,17.5)+cyl(27,130.7,1.6,0,17.5)+(cyl(22,32,2.8,18,26.4)-cyl(22,32,1.2,20,27)),"#4b535e")]
    S = [(-29.9,146,18.1),(29.9,145.8,18.1),(-29.9,112.5,25.2),(29.9,112.4,25),(-34,180,18.5),(32.4,179.5,18.5),(-15,206,4),(12.9,206,4),(-34.6,-.2,8.3),(32.9,.1,8.3),(-15.3,192.5,14),(14.3,192.3,14),(-21.2,157.5,1)]
    m.append(("ネジ",Compound(children=[screw(*s) for s in S]),"#dfe3e7"))
    m.append(("車軸と駆動軸",Compound(children=[cylx(-48,-28.3,29,6,1.6),cylx(27.3,48,29,6,1.6),cylx(-41,-32,29,6,3.6),cylx(31.5,40,29,6,3.6),box(-32,-28,22.5,34,0,12),box(27,31.5,22.5,34,0,12),cylx(-43,43,184.5,5.5,1.6),cyly(-2.1,74,148,17,1)]),"#b9bec4"))
    sw = box(13,23.7,68.5,76,2,9); m.append(("スイッチ基板",sw+box(14.5,22,70,74.5,9,11),"#a4532f"))
    for n,x,y in (("後輪左",-48.4,29),("後輪右",48,29),("前輪左",-43.5,184.5),("前輪右",44,184.5)):
        t,r,f,k = wheel(x,y,w=16 if n[0]=="後" else 18.5); m += [(n+" タイヤ",t,"#26282b"),(n+" リム",r,"#3a3d42"),(n+" スポーク",f,"#d8cfc6"),(n+" ナット",k,"#e2e2de")]
    c = {"ESP32 基板":"#15181c","ESP32 無線モジュールの板":"#1d2126","ESP32 銀のふた":"#d9d6cc","ESP32 USB-C":"#cfd3d6","ESP32 部品":"#5c6066","ESP32 ピン":"#d8c98c","ESP32 ピンの台":"#0e1012",
         "MX1508 赤い基板":"#b3202e","MX1508 部品":"#202225","MX1508 コンデンサ":"#c9d3dc","MX1508 端子":"#d5d8db","赤い線":"#d3222a","黒い線":"#17181a"}
    for d in (esp(),mx(),wires()): m += [(n,s,c[n]) for n,s in d.items()]
    return m
if __name__ == "__main__":
    import json, base64, struct
    M = model(); kids = []; data = []
    for n,s,c in M:
        s = s if isinstance(s,Compound) else Compound(children=[s]) if isinstance(s,(Solid,Part)) else Compound(s)
        ok = s.is_valid; bb = s.bounding_box(); print(n,"OK" if ok else "NG",len(s.solids()),[round(v,1) for v in (*bb.min,*bb.max)])
        s.label = n; s.color = Color(c); kids.append(s)
        import numpy as np
        v,t = s.tessellate(.06,.25); E = []
        for e in s.edges():
            k = 1 if e.geom_type==GeomType.LINE else 10; q = [tuple(e.position_at(j/k)) for j in range(k+1)]
            for a,b in zip(q,q[1:]): E += [a,b]
        data.append(dict(n=n,c=c,e=base64.b64encode(np.array(E,"<f4").tobytes()).decode(),v=base64.b64encode(np.array([tuple(q) for q in v],"<f4").tobytes()).decode(),i=base64.b64encode(np.array(t,"<u4").tobytes()).decode()))
    export_step(Compound(label="AE86_car",children=kids),str(H/"car_detailed.step"))
    (H/"car_detailed_mesh.json").write_text(json.dumps(data,ensure_ascii=False),encoding="utf-8")
