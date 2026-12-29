import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation as Ro
s=(947,2000);f0=4.3/5.645*2000
G={ # 名前:(今の3Dの座標, 画素)
 '前ネジL':((-29.2,146,19),(337,783)),'前ネジR':((29,145.8,19),(710,792)),'中ネジL':((-28.8,112.5,26.4),(330,1003)),'中ネジR':((27.7,112.4,26.2),(707,1008)),
 '後ネジL':((-34.6,-.2,9.5),(289,1686)),'後ネジR':((32.9,.1,9.5),(702,1689)),'丸いボス':((-14.4,76.8,11),(421,1219)),'耳の穴L':((-48,88.6,7),(216,1143)),
 'ケースFL':((-24.5,58.5,20.5),(352,1350)),'ケースML':((-24.8,42.3,20.5),(347,1460)),'ケースRL':((-26.1,19.7,20.5),(343,1595)),'ケースFR':((23.5,58,20.5),(660,1355)),'ケースMR':((23.8,41.6,20.5),(660,1462)),'ケースRR':((25,20,20.5),(656,1597)),
 '前カバーL':((-34,180,20),(300,535)),'前カバーR':((32.4,179.5,20),(755,547))}
X=np.array([v[0] for v in G.values()],float);uv=np.array([v[1] for v in G.values()],float)
cm=np.array([1,1.5,2,15,15.5,16,17]);yy=np.array([338.2,367.4,396.2,1144.4,1172.6,1200.6,1257.4]);xx=np.interp(yy,[338,1257],[195,187])
def pr(c,X): q=Ro.from_rotvec(c[:3]).apply(X)+c[3:6];return np.c_[c[6]*q[:,0]/q[:,2]+s[0]/2,c[6]*q[:,1]/q[:,2]+s[1]/2]
R=Ro.from_matrix(np.diag([1.,-1,-1]))
def solve(zr,fk,sig=.02,idx=slice(None)):
    # 未知：カメラ7 + 縮尺k + 定規の位置(x,y,角)。車体は k 倍、定規は実寸
    def res(c):
        k,x0,y0,a=c[7:]
        L=np.c_[x0+np.sin(a)*(cm*10),y0-np.cos(a)*(cm*10),np.full(len(cm),zr*k if zr<-5 else zr)]
        return np.r_[((pr(c,X[idx]*k)-uv[idx])/4).ravel(),((pr(c,L)-np.c_[xx,yy])/1).ravel(),(c[6]/(f0*fk)-1)/sig]
    r=least_squares(res,np.r_[R.as_rotvec(),-R.apply([0,100,0])+[0,0,270],f0*fk,1,-60,235,0],loss='soft_l1',x_scale=np.r_[[.02]*3,[5]*3,200,.02,5,5,.02],max_nfev=800)
    return r.x,r.cost
for zr in (-14.7,-12.7,-10.7):
    for fk in (.95,1,1.05):
        c,co=solve(zr,fk,.005);print('定規の高さ',zr,'f',fk,'縮尺',round(c[7],3),'残差',round(co,1))
n=len(X);ks=[solve(-12.7,1,.02,[j for j in range(n) if j!=i])[0][7] for i in range(n)];print('1点ずつ抜いた縮尺',np.round([min(ks),max(ks)],3))
