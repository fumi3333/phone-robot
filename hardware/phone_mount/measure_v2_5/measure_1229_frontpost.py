# 前のネジ台とくぼみの床：左側の斜め上の写真(16)と、右側の定規つき真横の写真を同時に解く。左右対称とみなす
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation as Ro
F0=4.3/5.645*2000;k=1.02
c16=lambda x,y:(540+x/2,30+y/2); ch=lambda x,y:(80+x/2.4,440+y/2.4)
# 未知の点（|X|,Y,Z）: 初期値, 事前のばらつき
P={'post':((29.6,148.7,18.2),(.7,.7,3)),'mid':((28.9,114.7,25.6),(.7,.7,1.5)),'stub':((28.2,133.3,17.9),(.7,.7,1.5)),'lbx':((41,139.4,16.3),(1.0,.8,1.5)),'boxtop':((26,151,31.5),(.6,1.2,1.2)),'corner':((42,152,1),(1.5,2,5)),'wheel':((54,188.2,5.6),(1.5,1,4))}
S={'r':(3.65,.4),'cap':(5.2,2),'floor':(-1,6),'under':(-2,6),'gz':(-14.9,2.5),'rib':(2.5,2)}
pk=list(P);sk=list(S);np_=len(pk)*3
def pr(c,X,s): q=Ro.from_rotvec(c[:3]).apply(X)+c[3:6];return np.c_[c[6]*q[:,0]/q[:,2]+s[0]/2,c[6]*q[:,1]/q[:,2]+s[1]/2]
def unpack(v): return {n:v[3*i:3*i+3] for i,n in enumerate(pk)},{n:v[np_+i] for i,n in enumerate(sk)}
cm=np.array([.5,1,1.5,2,2.5,3,4,4.5]);ry=np.array([440+v/2.4 for v in (1353,1195,1040,885,722,570,248,100)]);rx=np.interp(ry,[480,1000],[157,165])
def res(z,full=False,fsig=.02):
    a,b=z[:7],z[7:14];xr,yr=z[14:16];p,q=unpack(z[16:]);L=lambda n,dx=0,dy=0,Z=None:(-(p[n][0]+dx),p[n][1]+dy,p[n][2] if Z is None else Z);Rr=lambda *g,**h:(lambda t:(-t[0],t[1],t[2]))(L(*g,**h))
    r=q['r'];zt=p['post'][2];co=p['corner']
    A=[(L('post',r,0),c16(320,345)),(L('post',r,0,zt-q['cap']),c16(335,525)),(L('post',0,r,zt-2),c16(177,330)),(L('post',0,-r,zt-2),c16(480,330)),(L('post',r+q['rib'],0,q['floor']),c16(340,1150)),
       (L('stub',0,0),c16(935,275)),(L('lbx'),c16(785,740)),(L('lbx',.4,.2,q['floor']),c16(750,1200)),(L('mid',0,0),(1405,68)),(L('corner'),c16(150,1095+0) if 0 else c16(170,1305)),(L('corner',.8,0,q['under']),c16(150,1412))]
    B=[(Rr('post',0,-r),ch(453,440)),(Rr('post',0,r),ch(636,440)),(Rr('post',r,0,zt-q['cap']),ch(545,582)),(Rr('corner'),ch(742,1000)),(Rr('corner',0,0,q['under']),ch(742,1098)),(Rr('boxtop',0,-5),ch(500,82)),(Rr('wheel'),(868,803)),(Rr('wheel',0,0,q['gz']),(868,1062)),(Rr('wheel',0,0,p['wheel'][2]+20.65),(868,528))]
    ra=(pr(a,np.array([t[0] for t in A]),(2000,948))-np.array([t[1] for t in A]));rb=(pr(b,np.array([t[0] for t in B]),(947,2000))-np.array([t[1] for t in B]))
    rl=pr(b,np.c_[np.full(8,xr),np.full(8,yr),q['gz']+cm*10],(947,2000))-np.c_[rx,ry]
    if full: return ra,rb,rl
    pri=[(p[n][i]-P[n][0][i]*1)/P[n][1][i] for n in pk for i in range(3)]+[(q[n]-S[n][0])/S[n][1] for n in sk]
    return np.r_[(ra/4).ravel(),(rb/4).ravel(),(rl/2).ravel(),pri,(q['floor']-q['under']-1.8)/.5,(p['corner'][2]-q['floor']-.9)/.6,(a[6]/F0-1)/fsig,(b[6]/F0-1)/fsig]
R1=Ro.from_euler('x',.7)*Ro.from_matrix(np.array([[0,-1,0],[0,0,-1],[1,0,0.]]));R2=Ro.from_matrix(np.array([[0,1,0],[0,0,-1],[-1,0,0.]]))
v0=np.r_[[x for n in pk for x in P[n][0]],[S[n][0] for n in sk]]
z0=np.r_[R1.as_rotvec(),-R1.apply([-35,135,10])+[0,0,95],F0,R2.as_rotvec(),-R2.apply([159,140,2]),F0,42,136,v0]
xs=np.r_[[.02]*3,[5]*3,200,[.02]*3,[5]*3,200,3,3,np.ones(len(v0))]
if __name__=='__main__':
    for fs in (.005,.03):
        r=least_squares(lambda z:res(z,fsig=fs),z0,loss='soft_l1',x_scale=xs,max_nfev=1500);p,q=unpack(r.x[16:]);J=np.linalg.pinv(r.jac.T@r.jac)
        i=16+pk.index('post')*3+2;j=16+np_+sk.index('floor');sd=np.sqrt(J[i,i]+J[j,j]-2*J[i,j])
        print('fの許容',fs,'残差',round(r.cost,1),'f',(r.x[[6,13]]/F0).round(3),{n:np.round(w,1).tolist() for n,w in p.items()},{n:round(float(w),1) for n,w in q.items()});print('  台の上面から床まで',round(p['post'][2]-q['floor'],1),'±',round(sd,1),'台の上面から車体の底',round(p['post'][2]-q['under'],1),'床からふち',round(p['corner'][2]-q['floor'],1))
        ra,rb,_=res(r.x,True);print('  px',np.linalg.norm(ra,axis=1).round(0).tolist(),np.linalg.norm(rb,axis=1).round(0).tolist())
