"""12/29 22時台の真上寄りの写真1枚を足して、右側の段・車軸・床を測る（measure_1228.py の続き）。"""
from measure_1228 import *
import contextlib
P5=dict(bL=(520,430),bR=(505,785),pBL=(358,290),pFL=(690,290),pBR=(340,862),pFR=(665,880),hMR=(628,992),hFR=(801,1003),hFL=(825,455),sL=(166,313),sR=(128,1083),col=(524,953))
K['n1']=(0,0,947/1908,(1908,4032)); W['col']=(22,32,26.4)
Xk={n:Xs[ix[n]] for n in ix}; Xk['col']=np.array(W['col'],float)
ks=list(P5);X=np.array([Xk[k] for k in ks]);uv=np.array([full('n1',P5[k]) for k in ks]);M=np.array(V['a3'],float);R=Ro.from_matrix(M);best=None
for ff in (F0,None):
    for d in (120,200):
        x0=np.r_[R.as_rotvec(),-R.apply(X.mean(0))+[0,0,d],F0]
        r=least_squares(lambda c:((proj(c[:6],X,F0 if ff else c[6],K['n1'][3])-uv)/10).ravel(),x0,loss='soft_l1',x_scale=np.r_[[.02]*3,[5]*3,300])
        if best is None or r.cost<best[0]*.7: best=(r.cost,r.x,ff)
C['n1']=best[1][:6]; fn=F0 if best[2] else best[1][6]
print('n1 f',fn/F0,'誤差px',dict(zip(ks,np.round(np.linalg.norm(proj(C['n1'],X,fn,K['n1'][3])-uv,axis=1),0))),'cam',np.round(-Ro.from_rotvec(C['n1'][:3]).inv().apply(C['n1'][3:]),0))
_ray=ray
def ray(a,u):
    g=fn if a=='n1' else f;s=K[a][3];p=full(a,u);Ri=Ro.from_rotvec(C[a][:3]).inv();d=Ri.apply([(p[0]-s[0]/2)/g,(p[1]-s[1]/2)/g,1]);return -Ri.apply(C[a][3:]),d/np.linalg.norm(d)
import measure_1228; measure_1228.ray=ray
n2=lambda x,y:(120+x/2,860+y/2); n3=lambda x,y:((450+x)*.66116,(2150+y-604.8)*.66116)
b2=lambda x,y:((330+x)*.66143,(1450+y-1411.2)*.66143)
t=lambda n,*l:print(n,*tri(*l))
t('右前の床の丸',('n1',n2(1215,525)),('a3',n3(975,255)))
t('右 軸受け前外',('n1',n2(790,420)),('a3',n3(585,240)))
t('右 壁の段 内角',('n1',n2(1158,740)),('a3',n3(903,455)))
t('右 段の上角',('n1',n2(1135,552)),('a3',n3(885,320)))
t('左前の床の丸',('a2',b2(255,205)),('a3',(915,365)))
t('右 ケースの前角',('n1',n2(1430,350)),('a3',n3(1090,150)))
print('定規 目盛ごとのZ (X -35)',[ (m,at('a4',(410,y),'X',-35)[2]) for m,y in ((2,735),(3,610),(4,470),(5,330),(6,165))])
for z in (-6,-3,0,3,6): print('Z',z,'n1 右: ケース下端の線',at('n1',n2(1000,350),'Z',20.5)[0],'棚/床の段',at('n1',n2(300,365),'Z',z)[:2],'壁の内',at('n1',n2(800,505),'Z',z)[:2],at('n1',n2(300,500),'Z',z)[:2],'後ろのふち内',at('n1',(165,700),'Z',z)[:2],'後ろネジ台前',at('n1',(178,1083),'Z',z)[:2])
print('軸 前後の幅',at('n1',n2(555,520),'Z',9),at('n1',n2(700,520),'Z',9),'軸受け 後前',at('n1',n2(540,400),'Z',12),at('n1',n2(790,400),'Z',12))
print('ケース後ろの面 上',at('n1',(355,960),'Z',20.5))
