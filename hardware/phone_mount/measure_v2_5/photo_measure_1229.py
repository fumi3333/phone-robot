"""12/29の写真6枚のうち5枚（真上2・左・右・後ろ）から、車体の部品の位置と高さを割り出す。
10/30の計測（hardware/phone-mount/measure/points.json）でネジ・後ろのケースなどの位置を固定し、新しい点を足して解く。
座標は治具と同じ: X=右 Y=後端0→前 Z=車体の底0（地面 -13、後輪軸 Y29.5）。画素は元の写真(4032x1908 / 1908x4032)。"""
import json, numpy as np
from pathlib import Path
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation as Ro
H = Path(__file__).resolve().parent
old = json.load(open(H.parents[1]/"phone-mount/measure/points.json"))
o = lambda n: np.array(old[n]) + [0, 75.1+29.5, 51.7-13]
F0 = 4.3/5.645*4032
t2 = lambda u, v: (150+u*4/3, 650+v*4/3)
V = {
"T1": dict(scFL=(532,1050),scFR=(1365,1048),scRL=(540,1527),scRR=(1378,1525),postA=(665,1515),postB=(712,1665),pinL=(557,1275),
  earHoleL=(296,1898),earFL=(255,1735),earRL=(255,2045),earFR=(1625,1715),earRR=(1625,2015),
  boxFL=(568,960),bend1L=(572,1165),bend2L=(577,1275),jointL=(585,1570),boxRL=(588,1820),boxFR=(1345,985),
  espTL=(735,1000),espBL=(885,1760),espTR=(1160,925),espBR=(1300,1685),redF=(1428,1605),redR=(1535,2080),
  fTL=(630,2325),fTR=(1320,2310),fML=(630,2560),fMR=(1330,2545),reL=(515,3128),reR=(1443,3083),
  blkFL=(640,2835),blkFR=(1330,2805),blkRR=(1325,3135),blkRL=(655,3165),covFL=(730,2295),covFR=(1245,2285),covRR=(1255,2615),covRL=(740,2635),
  trayFL=(315,1035),trayFR=(1533,1035)),
"T2": {k: t2(*v) for k, v in dict(scFL=(135,392),scFR=(803,350),scRL=(187,777),scRR=(843,713),postA=(298,758),postB=(350,878),pinL=(175,572),
  earHoleL=(8,1088),boxFL=(180,325),jointL=(235,808),fTL=(315,1408),fTR=(855,1335),fML=(335,1602),fMR=(880,1518),reR=(993,1918),
  blkFL=(395,1822),blkFR=(943,1748),covFL=(418,1380),covFR=(808,1330),covRL=(445,1640),redF=(912,790),redR=(1020,1145)).items()},
"L": dict(hubFL=(798,1292),hubRL=(3360,1342),scFL=(1537,995),scRL=(2045,918),postA=(2043,750),postB=(2170,720),pinL=(1765,1015),
  boxFL=(1535,795),bend1L=(1710,795),bend2L=(1810,862),jointL=(2090,865),boxRL=(2305,878),espTL=(1525,625),espBL=(2242,698),
  earFL=(2290,1275),earRL=(2600,1275),blkFL=(2910,556),blkRL=(3370,694),covFL=(2690,810),trayFL=(1455,1205)),
"R": dict(hubRR=(984,1210),hubFR=(3256,1228),scFR=(2620,945),scRR=(2190,870),boxFR=(2610,770),espTR=(2568,635),espBR=(2040,655),
  redF=(2065,610),redR=(1670,700),earFR=(2055,1170),earRR=(1750,1165),blkFR=(1176,444),blkRR=(824,554),covFR=(1510,724),covRR=(1200,724)),
"B": dict(reL=(1560,1170),reR=(2550,1164),blkFL=(1710,450),blkFR=(2296,430),blkRL=(1714,570),blkRR=(2310,570)),
}
SZ = {"T1": (1908,4032), "T2": (1908,4032), "L": (4032,1908), "R": (4032,1908), "B": (4032,1908)}
# 10/30の値を先に与える点（標準偏差mm）
PRI = {"scRR": (o("sR"), 1.2), "scRL": (o("sR")*[-1,1,1], 1.5), "scFL": (o("frL"), 1.5), "scFR": (o("frR"), 1.5),
       "fTL": (o("fTL"), 1), "fTR": (o("fTR"), 1), "fML": (o("fML"), 1), "fMR": (o("fMR"), 1), "earHoleL": (o("tabL"), 1.2),
       "reL": (o("reL"), 2.5), "reR": (o("reR"), 2.5), "hubRL": (np.array([-57,29.5,7.]), 1.5), "hubRR": (np.array([57,29.5,7.]), 1.5),
       "hubFL": (np.array([-57,177.5,7.]), 3), "hubFR": (np.array([57,177.5,7.]), 3)}
names = sorted({k for v in V.values() for k in v}); ix = {n: i for i, n in enumerate(names)}; vs = list(V)
# 見る向き（カメラの右・下・奥の車体座標での向き）と、おおよその距離
VIEW = {"T1": ([1,0,0],[0,-1,0],[0,0,-1]), "T2": ([1,0,0],[0,-1,0],[0,0,-1]), "L": ([0,-1,0],[0,0,-1],[1,0,0]),
        "R": ([0,1,0],[0,0,-1],[-1,0,0]), "B": ([1,0,0],[0,0,-1],[0,1,0])}
def proj(c, X, f, sz):
    q = Ro.from_rotvec(c[:3]).apply(X)+c[3:6]
    return np.c_[f*q[:,0]/q[:,2]+sz[0]/2, f*q[:,1]/q[:,2]+sz[1]/2]
X0 = np.array([PRI[n][0] if n in PRI else [np.nan]*3 for n in names], float)
C0 = []
for v in vs:
    ks = [k for k in V[v] if k in PRI]; X = np.array([PRI[k][0] for k in ks]); uv = np.array([V[v][k] for k in ks]); best = None
    for d in (200, 300, 420):
        for a in (-15, 0, 15):
            R = Ro.from_euler("z", a, degrees=True)*Ro.from_matrix(np.array(VIEW[v], float)); c = np.r_[R.as_rotvec(), -R.apply(X.mean(0))+[0,0,d]]
            w = np.array([1/PRI[k][1] for k in ks])[:,None]
            r = least_squares(lambda c: ((proj(c,X,F0,SZ[v])-uv)*w/15).ravel(), c, loss="soft_l1", x_scale=np.r_[[.02]*3,[5]*3], max_nfev=200)
            if best is None or r.cost < best.cost: best = r
    C0.append(best.x); print(v, "初期", round(best.cost,1), "カメラ位置", np.round(-Ro.from_rotvec(best.x[:3]).inv().apply(best.x[3:]),0))
for n in names:   # 初期値: 光線の最小二乗交点
    if n in PRI: continue
    A = np.zeros((3,3)); b = np.zeros(3)
    for a, v in enumerate(vs):
        if n in V[v]:
            Ri = Ro.from_rotvec(C0[a][:3]).inv(); cc = -Ri.apply(C0[a][3:]); u = V[v][n]
            d = Ri.apply([(u[0]-SZ[v][0]/2)/F0,(u[1]-SZ[v][1]/2)/F0,1]); d /= np.linalg.norm(d); M = np.eye(3)-np.outer(d,d); A += M; b += M@cc
    X0[ix[n]] = np.linalg.lstsq(A, b, rcond=None)[0]
obs = [(a, ix[k], p) for a, v in enumerate(vs) for k, p in V[v].items()]; nC = 6*len(vs)
def rp(x):
    out = []
    for a, v in enumerate(vs):
        m = [(i, p) for aa, i, p in obs if aa == a]; X = x[nC:-1].reshape(-1,3)
        out.append(proj(x[6*a:6*a+6], X[[i for i,_ in m]], x[-1]*F0, SZ[v])-np.array([p for _,p in m]))
    return np.vstack(out)
def res(x):
    X = x[nC:-1].reshape(-1,3)
    return np.r_[(rp(x)/6).ravel(), *[(X[ix[n]]-p)/s for n,(p,s) in PRI.items()], (x[-1]-1)/.02]
r = least_squares(res, np.r_[np.ravel(C0), X0.ravel(), 1.], loss="soft_l1", f_scale=2, x_scale="jac", max_nfev=300)
X = r.x[nC:-1].reshape(-1,3); e = np.linalg.norm(rp(r.x), axis=1); s = np.sqrt(np.diag(np.linalg.pinv(r.jac.T@r.jac)))[nC:-1].reshape(-1,3)
print("f比 %.3f 再投影 中央値%.1fpx(4032px幅)" % (r.x[-1], np.median(e)))
print("外れ", [(vs[obs[i][0]], names[obs[i][1]], round(e[i])) for i in np.argsort(-e)[:14]])
for n in names: print("%-9s %7.1f %7.1f %7.1f  ±%.1f %.1f %.1f 枚数%d" % (n, *X[ix[n]], *s[ix[n]], sum(n in v for v in V.values())))
json.dump({n: np.round(X[ix[n]],2).tolist() for n in names}, open(H/"points_1229.json","w"), indent=0)
np.savez(H/"cams_1229.npz", C=r.x[:nC].reshape(-1,6), f=r.x[-1]*F0, views=vs)
