"""12/28の写真4枚（後ろまわり）のカメラ位置を解き、棚・後輪・V字の寸法を出す。"""
import sys, numpy as np, json

from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation as Ro
F0=4.3/5.645*4032
K={'a1':(403.2,0,.64,(4032,1908)),'a2':(0,1411.2,.66143,(1908,4032)),'a3':(0,604.8,.66116,(1908,4032)),'a4':(1008,0,.5291,(4032,1908))}
W=dict(hFL=(-24.5,58.5,20.5),hML=(-24.8,42.3,20.5),hRL=(-26.1,19.7,20.5),hFR=(23.5,58,20.5),hMR=(23.8,41.6,20.5),hRR=(25,20,20.5),
 sL=(-34.6,-.2,9.5),sR=(32.9,.1,9.5),bL=(-11.9,23,54.2),bR=(11.7,23,54.2),pBL=(-23.1,11.7,48.8),pBR=(17.3,11.7,48.8),pFL=(-23.1,35,56.7),pFR=(17.3,35,56.7),
 cBL=(-28.3,13,20.5),cBR=(27.3,13,20.5),nutL=(-58,29,5.5),cvFR=(16,62.3,35.6),cvFL=(-17.2,62.3,35.6))
P={'a1':dict(hRL=(482,455),hRR=(1143,468),hMR=(1128,258),hFR=(1120,115),bL=(637,148),bR=(1018,165),pBL=(437,325),pBR=(1103,348),cBL=(440,492),cBR=(1183,510)),
 'a2':dict(hFL=(688,80),hML=(702,417),hRL=(725,887),sL=(523,1272),pBL=(912,1268),pFL=(945,612),cBL=(655,960),nutL=(8,738)),
 'a3':dict(hML=(778,510),hFL=(980,503),hMR=(792,1117),hFR=(985,1105),bL=(580,692),bR=(592,1050),pFL=(738,502),pFR=(752,1132),pBL=(403,508),pBR=(415,1130),cvFL=(1080,600),cvFR=(1078,1045)),
 'a4':dict(sR=(988,562),sL=(1131,893),pFL=(680,212),pBL=(995,305),pFR=(685,122),hFL=(318,672),hML=(540,672),cBL=(884,690))}
V={'a1':([1,0,0],[0,-.6,-.8],[0,.8,-.6]),'a2':([1,0,0],[0,-1,0],[0,0,-1]),'a3':([0,1,0],[1,0,0],[0,0,-1]),'a4':([0,-1,0],[.3,0,-.95],[.95,0,.3])}
V['a4']=([0,-1,0],[-.4,0,-.9],[.9,0,-.4])
def full(a,u): x,y,k,s=K[a]; return np.array(u,float)/k+[x,y]
def proj(c,X,f,s):
    q=Ro.from_rotvec(c[:3]).apply(np.atleast_2d(X))+c[3:6]; return np.c_[f*q[:,0]/q[:,2]+s[0]/2,f*q[:,1]/q[:,2]+s[1]/2]
C={};f=F0
for a in P:
    ks=list(P[a]);X=np.array([W[k] for k in ks],float);uv=np.array([full(a,P[a][k]) for k in ks]);best=None
    M=np.array(V[a],float);M/=np.linalg.norm(M,axis=1)[:,None]
    if np.linalg.det(M)<0: print(a,'det<0')
    for d in (120,200,300):
        R=Ro.from_matrix(M);c=np.r_[R.as_rotvec(),-R.apply(X.mean(0))+[0,0,d]]
        r=least_squares(lambda c:((proj(c,X,f,K[a][3])-uv)/20).ravel(),c,loss='soft_l1',x_scale=np.r_[[.02]*3,[5]*3],max_nfev=300)
        if best is None or r.cost<best.cost: best=r
    C[a]=best.x
# 全体調整：点は±1.2mm動いてよい
nm=sorted({k for v in P.values() for k in v});ix={n:i for i,n in enumerate(nm)};X0=np.array([W[n] for n in nm],float);A=list(P)
def res(x):
    Xs=x[24:].reshape(-1,3);o=[((Xs-X0)/1.2).ravel()]
    for i,a in enumerate(A):
        ks=list(P[a]);o.append(((proj(x[6*i:6*i+6],Xs[[ix[k] for k in ks]],f,K[a][3])-np.array([full(a,P[a][k]) for k in ks]))/8).ravel())
    return np.concatenate(o)
r=least_squares(res,np.r_[np.concatenate([C[a] for a in A]),X0.ravel()],loss='soft_l1',x_scale='jac',max_nfev=400)
Xs=r.x[24:].reshape(-1,3);C={a:r.x[6*i:6*i+6] for i,a in enumerate(A)}
for a in A:
    ks=list(P[a]);e=np.linalg.norm(proj(C[a],Xs[[ix[k] for k in ks]],f,K[a][3])-np.array([full(a,P[a][k]) for k in ks]),axis=1);print(a,'cam',np.round(-Ro.from_rotvec(C[a][:3]).inv().apply(C[a][3:]),0),dict(zip(ks,np.round(e,0))))
print({n:list(np.round(Xs[i]-X0[i],1)) for n,i in ix.items()})
def ray(a,u):
    s=K[a][3];p=full(a,u);Ri=Ro.from_rotvec(C[a][:3]).inv();d=Ri.apply([(p[0]-s[0]/2)/f,(p[1]-s[1]/2)/f,1]);return -Ri.apply(C[a][3:]),d/np.linalg.norm(d)
def at(a,u,ax,val):
    o,d=ray(a,u);i='XYZ'.index(ax);return np.round(o+d*(val-o[i])/d[i],1)
def tri(*l):
    A_=np.zeros((3,3));b=np.zeros(3);R=[ray(*q) for q in l]
    for o,d in R: M=np.eye(3)-np.outer(d,d);A_+=M;b+=M@o
    p=np.linalg.solve(A_,b);return np.round(p,1),round(float(max(np.linalg.norm(np.cross(p-o,d)) for o,d in R)),1)
b2=lambda x,y:((330+x)*.66143,(1450+y-1411.2)*.66143)
print('棚の丸',tri(('a2',b2(428,560)),('a3',(765,438)),('a1',(415,258))), '前の床の丸',tri(('a2',b2(255,205)),('a3',(915,365))))
print('壁の端',tri(('a2',b2(318,590)),('a3',(775,367))),tri(('a2',b2(318,590)),('a1',(365,293))))
print('段の内角',tri(('a2',b2(75,325)),('a3',(873,262))))
print('軸受け前外',tri(('a2',b2(505,855)),('a3',(660,437))),'後外',tri(('a2',b2(515,1215)),('a3',(527,440)),('a1',(412,490))))
for zz in (3,5,7):
    print(zz,'棚の内縁 左 a2',at('a2',b2(495,500),'Z',zz),at('a2',b2(520,1450),'Z',zz),'a3左',at('a3',(690,455),'Z',zz),'a3右',at('a3',(690,1172),'Z',zz), '壁外 a2',at('a2',b2(300,700),'Z',zz),at('a2',b2(320,1350),'Z',zz))
print('ケース側面 上 左a2',at('a2',b2(630,700),'Z',20.5),'左a3',at('a3',(690,465),'Z',20.5),'右a3',at('a3',(690,1150),'Z',20.5))
print('タイヤ内 左a2',at('a2',b2(215,800),'Z',25.3),at('a2',b2(228,1100),'Z',25.3),'左a3',at('a3',(570,298),'Z',25.3),'右a3',at('a3',(620,1318),'Z',25.3),'左a1',at('a1',(262,440),'Y',29),'右a1',at('a1',(1350,455),'Y',29))
print('タイヤ外 左a3',at('a3',(570,95),'Z',24.5),'右a3',at('a3',(620,1510),'Z',24.5),'前後端 左a3',at('a3',(332,180),'Z',5.5),at('a3',(812,180),'Z',5.5))
print('--V字 a4 X=-17.2 (Y,Z)')
for n,u,x in [('カバー前上',(290,450),-17.2),('カバー上後',(585,448),-17.2),('斜め下',(690,550),-17.2),('カバー遠い上後',(600,350),16),('斜め下遠',(690,437),16),('台前面上',(692,215),-17.2),('台前面下',(712,605),-17.2),('台後ろ上',(945,300),-17.2),('台後ろ下',(860,665),-17.2),('台前下',(715,650),-17.2)]: print(n,at('a4',u,'X',x))
print('--V a3: カバー上後縁',at('a3',(803,820),'Z',35.6),at('a3',(803,620),'Z',35.6),'板前縁',at('a3',(746,800),'Z',56.5),'金具',at('a3',(862,830),'Z',40.5))
print('基板',at('a3',(1062,1000),'Z',10),at('a3',(1100,1105),'Z',8),'ケース前縁 左',at('a3',(1016,520),'Z',20.5),'右',at('a3',(1018,1110),'Z',20.5))
print('穴径',np.linalg.norm(at('a3',(645,692),'Z',54)-at('a3',(515,692),'Z',54)), '柱の左端 a1',at('a1',(596,360),'Y',14),at('a1',(1030,360),'Y',14))
