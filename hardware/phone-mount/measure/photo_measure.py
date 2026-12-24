"""8枚の写真から車体の寸法を割り出す（写真測量）。
写真上の同じ点を手で拾い、カメラの焦点距離（EXIF 4.3mm）を使って点の立体位置とカメラ位置を同時に解く。
縮尺は基板のIC（足の間隔 1.27mm）で決める。座標: X=右 Y=前 Z=上、原点=箱のボス2本の中点。
"""
import sys, json, numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation as Ro
W,H=969,2048
BOSS=36.4                # ICの足の間隔から（3枚・10か所の中央値付近、±1）
F0=4.3/5.645*2048     # 1/2.55型 4:3 の長辺 5.645mm
V={
'T':dict(bossL=(270,913),bossR=(609,913),pcbTL=(209,793),pcbTR=(690,792),pcbBR=(687,1164),pcbBL=(193,1126),notL=(447,793),notR=(510,793),
 uBL=(300,1480),uBR=(553,1482),uTL=(299,1372),uTR=(549,1370),fTL=(229,1318),fTR=(660,1330),fML=(218,1470),fMR=(661,1482),
 pTL=(152,1650),pTR=(597,1662),pBR=(597,1878),phL=(280,1757),phR=(541,1770),sR=(716,838),frR=(710,562),frL=(212,564),tabL=(73,1055),tabR=(872,1056),
 plL=(190,280),plR=(760,270),poL=(428,183),poR=(516,183),hoL=(291,342),hoR=(653,337),buL=(372,127),buR=(595,122),reL=(150,1808),reR=(733,1833),ant=(634,1597),sw=(675,1204)),
'S1':dict(bossL=(283,914),bossR=(627,907),pcbTL=(218,794),pcbTR=(706,782),pcbBR=(714,1161),pcbBL=(210,1133),notL=(457,788),notR=(522,787),
 uBL=(327,1487),uBR=(590,1487),uTL=(328,1375),uTR=(583,1372),fTL=(250,1333),fTR=(691,1330),fML=(247,1484),fMR=(697,1484),
 pTL=(193,1665),pTR=(643,1665),pBR=(640,1888),phL=(313,1772),phR=(580,1774),sR=(734,828),frR=(721,550),frL=(213,562),tabL=(82,1066),tabR=(877,1058),
 plL=(180,279),plR=(759,256),poL=(418,178),poR=(508,174),hoL=(285,338),hoR=(653,325),buL=(358,118),buR=(586,108),reL=(185,1830),reR=(777,1835),ant=(673,1599),sw=(699,1198)),
'P':dict(bossL=(343,1078),bossR=(762,1087),pcbTL=(270,928),pcbTR=(873,926),pcbBR=(869,1420),pcbBL=(232,1345),notL=(553,927),notR=(636,927),
 uBL=(345,1810),uBR=(685,1845),uTL=(360,1665),uTR=(682,1690),fTL=(276,1587),fTR=(829,1622),fML=(262,1777),fMR=(828,1832),sR=(899,995),frR=(897,655),tabL=(123,1240),
 plL=(284,345),plR=(951,314),poL=(560,238),poR=(655,243),hoL=(397,402),hoR=(824,398),buL=(499,185),buR=(757,167),ant=(791,1992)),
'O':dict(lsL=(301,911),lsR=(610,911),lTL=(221,779),lTR=(707,779),lBR=(706,1172),lBL=(187,1166),
 uBL=(318,1440),uBR=(561,1443),uTL=(323,1342),uTR=(558,1342),fTL=(266,1320),fTR=(672,1331),fML=(254,1460),fMR=(671,1475),
 pTL=(167,1566),pTR=(587,1582),pBR=(583,1808),phL=(283,1682),phR=(535,1692),sR=(716,879),frR=(713,652),frL=(262,655),tabL=(137,1098),tabR=(858,1099),
 plL=(264,431),plR=(753,410),poL=(462,355),poR=(541,355),hoL=(347,478),hoR=(663,464),buL=(426,315),buR=(614,306),reL=(181,1808),reR=(748,1845),hubR=(948,1605),ant=(641,1570),sw=(688,1228)),
'D':dict(bossL=(433,675),bossR=(741,872),pcbTR=(913,832),pcbBR=(628,1130),pcbBL=(213,771),uBR=(195,1325),uTR=(303,1222),
 fTR=(451,1370),fMR=(306,1517),hubR=(510,1998),ant=(163,1565),sR=(904,960),tabR=(892,1354),sw=(580,1341),plL=(795,395)),
'Q':dict(bossR=(376,465),pcbTR=(499,327),pcbBR=(452,745),uBR=(210,1215),uTR=(230,1055),fTR=(503,1096),fMR=(482,1322),ant=(370,1452),sR=(597,457),tabR=(876,789),frR=(640,245),sw=(611,1009),fLR=(450,1668)),
'R':dict(bossL=(679,678),pcbTL=(580,551),pcbBL=(609,905),uBL=(842,1395),uTL=(800,1240),fTL=(557,1264),fML=(576,1478),fLL=(600,1798),sL=(489,665),frL=(452,436),tabL=(238,967),plL=(392,197),hoL=(498,275)),
'W':dict(uBR=(315,875),uBL=(130,650),uTR=(435,795),uTL=(240,608),lBR=(822,755),lBL=(340,378),fMR=(376,1147),hubR=(483,1725),ant=(210,1112),sw=(707,1122),fLR=(85,1303),fTR=(568,1048)),
}
names=sorted({k for v in V.values() for k in v}); idx={n:i for i,n in enumerate(names)}; vs=list(V)
z0=dict(boss=0,pcb=-2,no=-2,l=8,u=-8,f=-22,p=0,s=-25,t=-30)
def guess(n):
    for v in ('T','O','Q','R'):
        if n in V[v]:
            u,w=V[v][n]; break
    z=next((z for k,z in z0.items() if n.startswith(k)),-20)
    if n=='hubR': return [57,-75,-40]
    if n=='sL': return [-38,8,-25]
    if n=='fLL': return [-32,-95,-22]
    if n=='fLR': return [28,-95,-22]
    return [(u-440)/9.2*(169-z)/169,-(w-913)/9.2*(169-z)/169,z]
X0=np.array([guess(n) for n in names],float)
def proj(c,X,f):
    q=Ro.from_rotvec(c[:3]).apply(X)+c[3:6]      # カメラ座標: x右 y下 z奥
    return np.c_[f*q[:,0]/q[:,2]+W/2, f*q[:,1]/q[:,2]+H/2]
def fitpose(v):
    ks=list(V[v]); X=X0[[idx[k] for k in ks]]; uv=np.array([V[v][k] for k in ks],float); best=None
    for yaw in range(0,360,45):
        for tx in (-35,0,35):
            for ty in (-35,0,35):
                R=Ro.from_euler('zxy',[yaw,180+tx,ty],degrees=True)
                c=np.r_[R.as_rotvec(),-R.apply(X.mean(0))+[0,0,190]]
                r=least_squares(lambda c:(proj(c,X,F0)-uv).ravel(),c,loss='soft_l1',f_scale=20,max_nfev=40)
                q=Ro.from_rotvec(r.x[:3]).apply(X)+r.x[3:6]
                if (q[:,2]>20).all() and (best is None or r.cost<best.cost): best=r
    print(v,'pose start cost %.0f'%best.cost); return best.x
C0=np.array([fitpose(v) for v in vs])
vi=[];pi=[];uv=[]
for a,v in enumerate(vs):
    for k,p in V[v].items(): vi.append(a);pi.append(idx[k]);uv.append(p)
vi=np.array(vi);pi=np.array(pi);uv=np.array(uv,float); nC=6*len(vs)
def unpack(x): return x[:nC].reshape(-1,6),x[nC:nC+3*len(names)].reshape(-1,3),x[-1]
def reproj(x):
    C,X,f=unpack(x); out=np.empty_like(uv)
    for a in range(len(vs)):
        m=vi==a; out[m]=proj(C[a],X[pi[m]],f)
    return out-uv
def res(x):
    _,X,f=unpack(x)
    g=[(X[idx['bossR']]-X[idx['bossL']])[0]-BOSS, X[idx['bossL']][0]+X[idx['bossR']][0],
       *( (X[idx['bossR']]+X[idx['bossL']])[1:] ), (X[idx['bossR']]-X[idx['bossL']])[1],(X[idx['bossR']]-X[idx['bossL']])[2], X[idx['pcbTL']][2]+X[idx['pcbTR']][2]-X[idx['pcbBL']][2]-X[idx['pcbBR']][2]]
    return np.r_[(reproj(x)/3).ravel(),np.array(g)*20,(f-F0)/F0/0.03,(X-X0).ravel()/60]
from scipy.sparse import lil_matrix
x=np.r_[C0.ravel(),X0.ravel(),F0]
r=least_squares(res,x,loss='soft_l1',f_scale=1.5,x_scale='jac',max_nfev=300)
C,X,f=unpack(r.x); e=np.linalg.norm(reproj(r.x),axis=1)
cov=np.linalg.pinv(r.jac.T@r.jac); s=np.sqrt(np.diag(cov))[nC:nC+3*len(names)].reshape(-1,3)
print('f %.0f (EXIF %.0f)  再投影誤差 中央値%.1fpx 平均%.1f'%(f,F0,np.median(e),e.mean()))
for a,v in enumerate(vs): print(v,'%.1f'%np.median(e[vi==a]),end='  ')
print('\n外れ:',[(vs[vi[i]],names[pi[i]],round(e[i])) for i in np.argsort(-e)[:18]])
for n in names: print('%-6s %7.1f %7.1f %7.1f   ±%.1f %.1f %.1f  枚数%d'%(n,*X[idx[n]],*s[idx[n]],sum(n in v for v in V.values())))
json.dump({n:[round(float(q),2) for q in X[idx[n]]] for n in names},open(sys.argv[1] if len(sys.argv)>1 else 'points.json','w'),indent=0)

# 台の穴の段の深さと、後輪の太さ
def one(v,p): return proj(C[vs.index(v)],np.atleast_2d(np.array(p,float)),f)
st={('O','phL'):(302,1675),('O','phR'):(530,1685),('T','phR'):(532,1747),('T','phL'):(290,1745),('S1','phR'):(577,1760),('S1','phL'):(318,1757)}
ds=np.arange(0,25,.5); cost=[np.median([np.linalg.norm(one(v,X[idx[k]]-[0,0,d])[0]-t) for (v,k),t in st.items()]) for d in ds]
print('穴の段の深さ %.1fmm (ずれ%.1fpx)'%(ds[int(np.argmin(cost))],min(cost)))
for v,k,w in [('O','phL',95),('O','phR',95),('T','phR',93),('S1','phR',95)]:
    q=X[idx[k]]; m=np.linalg.norm(one(v,q+[1,0,0])-one(v,q-[1,0,0]))/2; print('穴の口の太さ',v,k,'%.1fmm'%(w/m))
h=X[idx['hubR']]; t=np.linspace(0,2*np.pi,200)
for v,a,b in [('T',1413,1775),('S1',1405,1772),('O',1428,1785)]:
    def g(q): 
        w=one(v,np.c_[np.full(200,48),q[0]+q[1]*np.cos(t),h[2]+q[1]*np.sin(t)])[:,1]; return [w.min()-a,w.max()-b]
    q=least_squares(g,[h[1],22]).x; print('後輪',v,'軸y %.1f 直径 %.1f 上端z %.1f 接地z %.1f'%(q[0],2*q[1],h[2]+q[1],h[2]-q[1]))
np.savez(sys.argv[1].replace('.json','.npz') if len(sys.argv)>1 else 'cams.npz',C=C,f=f)
