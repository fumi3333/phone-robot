import sys, numpy as np, trimesh
from PIL import Image, ImageDraw
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation as Ro
im=Image.open(sys.argv[1])  # 真横の写真（部屋が写るので置かない）.convert('RGB'); s=im.size; print(s); f0=4.3/5.645*2000
K=dict(ナット=((-59,29,5.5),(1553,587)),ネジ台前=((-32.8,146,17.8),(355,390)),ネジ台中=((-32.4,112.5,26),(672,340)),ピン=((-27.8,130.7,17.5),(495,402)),柱=((-20.2,111.8,36.5),(706,240)),
 耳前=((-52,99.6,6),(733,535)),耳後=((-52,78.8,6),(975,540)),箱前=((-25.8,133,31.7),(490,270)),箱段=((-25.8,127.3,28.5),(535,305)),台上後=((-23.1,11.7,48.8),(1675,160)),台上前=((-23.1,35,56.7),(1470,85)))
X=np.array([v[0] for v in K.values()],float);uv=np.array([v[1] for v in K.values()],float)
def pr(c,X): q=Ro.from_rotvec(c[:3]).apply(X)+c[3:6];return np.c_[c[6]*q[:,0]/q[:,2]+s[0]/2,c[6]*q[:,1]/q[:,2]+s[1]/2]
R=Ro.from_matrix(np.array([[0,-1,0],[0,0,-1],[1,0,0]],float))
b=min((least_squares(lambda c:np.r_[((pr(c,X)-uv)/8).ravel(),(c[6]/f0-1)/.15],np.r_[R.as_rotvec(),-R.apply(X.mean(0))+[0,0,d],f0],loss='soft_l1',x_scale=np.r_[[.02]*3,[5]*3,200],max_nfev=400) for d in (120,200,300)),key=lambda r:r.cost);c=b.x
print('cost',round(b.cost,1),'f比',round(c[6]/f0,2),'cam',np.round(-Ro.from_rotvec(c[:3]).inv().apply(c[3:6])),{k:int(e) for k,e in zip(K,np.linalg.norm(pr(c,X)-uv,axis=1))})
def at(u,ax,v):
    Ri=Ro.from_rotvec(c[:3]).inv();d=Ri.apply([(u[0]-s[0]/2)/c[6],(u[1]-s[1]/2)/c[6],1]);o=-Ri.apply(c[3:6]);return np.round(o+d*(v-o[ax])/d[ax],1).tolist()
for n,u,x in (('低い箱の上の前',(395,437),-42.6),('低い箱の上の後',(720,437),-42.6),('側壁の上 後ろの床の横',(1150,492),-44),('側壁の上 前のくぼみの横',(255,572),-44),('前壁の上',(240,490),-44),('側壁の後ろの端',(1255,560),-45),('側壁の前の端',(230,560),-44),('底の線',(1000,640),-45),
  ('耳の前の壁の上',(765,412),-48),('耳の後ろの壁の上',(975,425),-48),('後輪の上',(1555,350),-55),('基板のピンの下',(1010,318),-10)): print(n,at(u,0,x)[1:])
H='C:/phone-robot/hardware/phone_mount/';m=trimesh.load_mesh(H+'rc_phone_mount_v3_0_solid.stl')
ov=im.point(lambda v:int(255*(v/255)**.6));lay=Image.new('RGBA',s,(0,0,0,0));d=ImageDraw.Draw(lay);p=pr(c,m.vertices)
for t in m.faces: d.polygon([tuple(p[i]) for i in t],fill=(255,130,20,255))
A=np.array(lay);A[...,3]=(A[...,3]>0)*120;ov=Image.alpha_composite(ov.convert('RGBA'),Image.fromarray(A))
d=ImageDraw.Draw(ov);e=m.face_adjacency_edges[m.face_adjacency_angles>.5]
for i,j in e: d.line([tuple(p[i]),tuple(p[j])],fill=(150,60,0,255),width=2)
ov.convert('RGB').save('ov.png')
print('斜めの始まり',at((728,437),0,-44.5)[1:],'終わり',at((600,575),0,-43)[1:],'ネジ台の根元が見える下限',at((355,567),0,-32.8)[1:])
