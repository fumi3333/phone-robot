"""背面カメラの視野を、治具と車体がどれだけ隠すか。レンズの位置は未実測なので、スマホの中心からの距離を変えて並べる。
スマホはケース込みの厚さ10mm、治具の左右中央に差した状態、比率4:3で計算。車体は写真から起こした形（±1〜2mm）。"""
import sys,math,numpy as np,trimesh
from pathlib import Path
from PIL import Image,ImageDraw
D=str(Path(__file__).resolve().parent)+"/"; sys.path[:0]=[D+"measure_v2_5",D+"Fusion360_Script/RCPhoneMount_v3_8"]
import mount_v3_8_geometry as G
from car_v3_8 import parts
M=trimesh.load_mesh(D+"rc_phone_mount_v3_8_solid.stl").triangles
C=[]
for n,p in parts().items():
    v,f=p.tessellate(1.0); v=np.array([tuple(x) for x in v]); C.append(v[np.array(f)])
C=np.concatenate(C); print("三角形",len(M),len(C),flush=True)
c,s=math.cos(G.TILT),math.sin(G.TILT)
def clip(t,near=.5):
    out=[]
    for i in range(3):
        a,b=t[i],t[(i+1)%3]
        if a[1]>=near: out.append(a)
        if (a[1]>=near)!=(b[1]>=near): out.append(a+(b-a)*(near-a[1])/(b[1]-a[1]))
    return out
def mask(T,eye,hx,hy,W=400):
    q=T-eye; X=q[...,0]; Y=q[...,1]*c-q[...,2]*s; Z=q[...,1]*s+q[...,2]*c; P=np.stack([X,Y,Z],-1)
    P=P[(P[...,1]>=.5).any(1)]; H=int(W*hy/hx); im=Image.new("1",(W,H)); d=ImageDraw.Draw(im)
    for t in P:
        v=clip(t)
        if len(v)>2: d.polygon([((a[0]/a[1]/hx+1)*W/2,(1-a[2]/a[1]/hy)*H/2) for a in v],fill=1)
    return np.array(im)
for name,diag in (("広角77度",77),("超広角123度",123)):
    t=math.tan(math.radians(diag/2)); hx,hy=t*.8,t*.6
    for v in (62,68):
        out=[]
        for x in (28,32,36,40,44,50,56,62,70):
            y,z=G.tilted(10.5,v); e=np.array([x,y,z]); a=mask(M,e,hx,hy); b=mask(C,e,hx,hy)
            out.append(f"{x}mm {a.mean()*100:.0f}/{(b&~a).mean()*100:.0f}")
        print(name,"下の辺から",v,"| 中心からの距離 治具/車体が隠す%:"," , ".join(out),flush=True)
for v in (62,68):
    y,z=G.tilted(10.5,v); H=z+13; a=math.radians(5.5)+math.atan(math.tan(math.radians(38.5))*.6)
    print("レンズの高さ(床から)%.0f 床が見え始める所：レンズから%.0f"%(H,H/math.tan(a)))
