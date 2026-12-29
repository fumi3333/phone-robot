import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation as Ro
f0=4.3/5.645*2000
W=dict(hFL=(-24.5,58.5,20.5),hML=(-24.8,42.3,20.5),hRL=(-26.1,19.7,20.5),sL=(-34.6,-.2,9.5),pBL=(-23.1,11.7,48.8),pFL=(-23.1,35,56.7),bL=(-11.9,23,54.2),post=(-14.4,76.8,11),ear=(-48,88.6,7),
 bF=(-29.2,146,19),bM=(-28.8,112.5,26.4),sp=(-27.8,130.7,17.5),c1=(-25.8,93.2,29),c2=(-25.8,127.3,28.5),c3=(-25.8,133,31.7),nut=(-57,184.5,5.5),pA=(-20.2,111.8,36.5))
P={'v5':((948,2000),dict(hFL=(440,690),hML=(430,903),hRL=(412,1175),sL=(299,1385),pBL=(425,1370),pFL=(435,1055),post=(580,480),ear=(182,317),bL=(618,1212)),([1,0,0],[0,-1,0],[0,0,-1])),
 'v3':((2000,947),dict(ear=(1563,685),post=(1705,250),bF=(660,318),bM=(1175,258),sp=(905,300),c1=(1510,170),c2=(920,180),c3=(815,140),nut=(65,765)),([0,-1,0],[-.75,0,-.65],[.65,0,-.75])),
 'v4':((947,2000),dict(bF=(405,765),bM=(352,1318),sp=(410,985),pA=(490,1475),c3=(432,1090),c2=(425,1160)),([1,0,0],[0,-1,0],[0,0,-1]))}
C={}
def pr(c,X,s): q=Ro.from_rotvec(c[:3]).apply(X)+c[3:6];return np.c_[c[6]*q[:,0]/q[:,2]+s[0]/2,c[6]*q[:,1]/q[:,2]+s[1]/2]
for a,(s,p,M) in P.items():
    ks=list(p);X=np.array([W[k] for k in ks],float);uv=np.array([p[k] for k in ks],float);M=np.array(M,float);M/=np.linalg.norm(M,axis=1)[:,None];b=None
    R=Ro.from_matrix(M)
    for d in (100,160,240):
        r=least_squares(lambda c:np.r_[((pr(c,X,s)-uv)/8).ravel(),(c[6]/f0-1)/.15],np.r_[R.as_rotvec(),-R.apply(X.mean(0))+[0,0,d],f0],loss='soft_l1',x_scale=np.r_[[.02]*3,[5]*3,200],max_nfev=400)
        if b is None or r.cost<b.cost:b=r
    C[a]=b.x;print(a,'f比',round(b.x[6]/f0,2),{k:int(e) for k,e in zip(ks,np.linalg.norm(pr(b.x,X,s)-uv,axis=1))})
def ray(a,u):
    s=P[a][0];c=C[a];Ri=Ro.from_rotvec(c[:3]).inv();d=Ri.apply([(u[0]-s[0]/2)/c[6],(u[1]-s[1]/2)/c[6],1]);return -Ri.apply(c[3:6]),d/np.linalg.norm(d)
def at(a,u,ax,v): o,d=ray(a,u);i='XYZ'.index(ax);return np.round(o+d*(v-o[i])/d[i],1)
def tri(*l):
    A=np.zeros((3,3));b=np.zeros(3);R=[ray(*q) for q in l]
    for o,d in R:M=np.eye(3)-np.outer(d,d);A+=M;b+=M@o
    p=np.linalg.solve(A,b);return np.round(p,1),'2本のずれ',round(max(np.linalg.norm(np.cross(p-o,d)) for o,d in R),1)
p5=lambda x,y:(120+x/2,80+y/2);p3=lambda x,y:(1050+x/1.5,y/1.5)


W=dict(ear=(48,88.6,7),hFR=(23.5,58,20.5),hMR=(23.8,41.6,20.5),hRR=(25,20,20.5),sR=(32.9,.1,9.5),nut=(58,29,5.5),bF=(29.2,146,19),bM=(28.8,112.5,26.4),sp=(27.8,130.7,17.5),bMl=(-28.8,112.5,26.4),
 term=(33,80,17.2))
Q={'v9':((948,2000),dict(ear=(695,235),hFR=(245,775),hMR=(262,1035),hRR=(285,1345),sR=(485,1540),nut=(800,1212)),([1,0,0],[0,-1,0],[0,0,-1])),
 'v10':((948,2000),dict(hFR=(375,798),hMR=(385,1018),sR=(472,1530),hRR=(377,1165)),([1,0,0],[0,-1,0],[0,0,-1])),
 'v11':((947,2000),dict(ear=(742,1172),bF=(387,523),bM=(405,1003),sp=(404,725),nut=(822,1690)),([1,0,0],[0,-1,0],[0,0,-1]))}
for a,(s,p,M) in Q.items():
    ks=list(p);X=np.array([W[k] for k in ks],float);uv=np.array([p[k] for k in ks],float);b=None
    for sg in (1,-1):
      for tx in (-.6,0,.6):
        for ty in (-.4,0,.4):
          M0=np.array(M,float)
          if a=='v11': M0=np.array(([1,0,0],[0,-1,0],[0,0,-1]),float)
          R=Ro.from_euler('xy',[ty,tx])*Ro.from_matrix(M0)
          r=least_squares(lambda c:np.r_[((pr(c,X,s)-uv)/8).ravel(),(c[6]/f0-1)/.15],np.r_[R.as_rotvec(),-R.apply(X.mean(0))+[0,0,170],f0],loss='soft_l1',x_scale=np.r_[[.02]*3,[5]*3,200],max_nfev=200)
          if (Ro.from_rotvec(r.x[:3]).apply(X)+r.x[3:6])[:,2].min()>30 and (b is None or r.cost<b.cost): b=r
    P[a]=(s,p,M);C[a]=b.x;print(a,'cost',round(b.cost,1),'f',round(b.x[6]/f0,2),{k:int(e) for k,e in zip(ks,np.linalg.norm(pr(b.x,X,s)-uv,axis=1))},'cam',np.round(-Ro.from_rotvec(b.x[:3]).inv().apply(b.x[3:6])))

W2=dict(hRL=(-26.1,19.7,20.5),hML=(-24.8,42.3,20.5),hFL=(-24.5,58.5,20.5),sL=(-34.6,-.2,9.5),cBL=(-28.3,15.5,20.5),wa=(-44.5,52,6),ax=(-31.5,29,9.6))
p=dict(hRL=(640,752),hML=(590,308),hFL=(548,18),sL=(466,1258),cBL=(556,812),wa=(160,262),ax=(455,725))
sz=(948,2000);ks=list(p);X=np.array([W2[k] for k in ks],float);uv=np.array([p[k] for k in ks],float)
R=Ro.from_matrix(np.array([[1,0,0],[0,-1,0],[0,0,-1]],float));b=None
for tx in (-.5,0,.5):
  for ty in (-.5,0,.5):
    Rr=Ro.from_euler('xy',[ty,tx])*R
    r=least_squares(lambda c:np.r_[((pr(c,X,sz)-uv)/8).ravel(),(c[6]/f0-1)/.1],np.r_[Rr.as_rotvec(),-Rr.apply(X.mean(0))+[0,0,120],f0],loss='soft_l1',x_scale=np.r_[[.02]*3,[5]*3,200],max_nfev=300)
    if b is None or r.cost<b.cost:b=r
P['t']=(sz,p,None);C['t']=b.x
print('t cost',round(b.cost,1),'f',round(b.x[6]/f0,2),{k:int(e) for k,e in zip(ks,np.linalg.norm(pr(b.x,X,sz)-uv,axis=1))},'cam',np.round(-Ro.from_rotvec(b.x[:3]).inv().apply(b.x[3:6])))

t2=lambda x,y:(230+x/2,600+y/2)
pts=dict(丸=(1057,940),ネジ台の右=(680,1360),外の壁の内=(350,900),低い溝の左=(385,1090),溝の右=(595,1090),柱=(720,700),爪=(825,1245),後ろの壁の線=(900,1440),軸受けの後ろ=(560,355),軸受けの外前=(470,20),床の外の縁=(260,560),ワッシャ=(450,250))
for z in (-1,1,3): print('Z',z,{k:at('t',t2(*u),'Z',z)[:2].tolist() for k,u in pts.items()})

u=lambda x,y:(200+x/1.5,1050+y/1.5)
for n,a,b in (('溝の後ろ左',(140,353),(385,1092)),('溝の後ろ右',(232,353),(600,1092)),('軸受けの後ろ外の角',(212,125),(483,355)),('細い溝の後ろ左',(277,440),(722,1215)),('細い溝の後ろ右',(332,440),(830,1212)),('外の低い壁の端',(105,330),(325,1040)),('ネジ台の上',(150,500),(472,1317))):
    print(n,tri(('v5',u(*a)),('t',t2(*b))))

a=lambda x,y:(130+x/3,y/3); u=lambda x,y:(170+(x-1210)/2.5,420+y/2.5)
for n,p_,q in (('リブの上の角',(1372,540),(258,295)),('リブの先',(1440,612),(370,725)),('四角穴 後ろ左',(1575,205),(555,68)),('四角穴 後ろ右',(1845,212),(1015,38)),('半円の溝の内(前)',(1690,335),(760,232)),('半円の溝の外(後ろ)',(1690,397),(760,400)),('側壁の外の角 上',(1258,850),(85,780)),('壁の内角 上',(1500,845),(465,795))):
    print(n,tri(('v5',u(*p_)),('t',a(*q))))
