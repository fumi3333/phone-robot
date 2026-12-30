"""実形状を2mmの立方体に分けた線形FEMで、部品を外した時のたわみを比べる。
足の裏を固定、スマホ0.25kgに前・横へ3Gかかった力を溝の柱へ均等に入れる。PLA相当 E=2000MPa（中身の詰め方で変わるので比較用）。"""
import sys; from pathlib import Path
import numpy as np, trimesh, scipy.sparse as sp
from scipy.sparse.linalg import cg
H = Path(__file__).resolve().parent; h = 2.0; E, nu = 2000., .35
def ke():
    C = E/((1+nu)*(1-2*nu))*(np.diag([1-nu]*3+[(1-2*nu)/2]*3)); C[:3,:3] += E*nu/((1+nu)*(1-2*nu))*(1-np.eye(3))
    X = np.array([(0,0,0),(1,0,0),(1,1,0),(0,1,0),(0,0,1),(1,0,1),(1,1,1),(0,1,1)])*2-1; K = np.zeros((24,24)); g = 1/3**.5
    for a in (-g,g):
        for b in (-g,g):
            for c in (-g,g):
                d = np.array([[x*(1+b*y)*(1+c*z),y*(1+a*x)*(1+c*z),z*(1+a*x)*(1+b*y)] for x,y,z in X])/8*(2/h); B = np.zeros((6,24))
                for i,(p,q,r) in enumerate(d): B[:,3*i:3*i+3] = [[p,0,0],[0,q,0],[0,0,r],[q,p,0],[0,r,q],[r,0,p]]
                K += B.T@C@B*(h/2)**3
    return K, X
def vox(m):
    lo = np.floor(m.bounds[0]/h)*h; n = np.ceil((m.bounds[1]-lo)/h).astype(int); T = m.triangles; V = np.zeros(n,bool)
    zc = lo[2]+h*(np.arange(n[2])+.5)
    for i in range(n[0]):
        for j in range(n[1]):
            p = lo[:2]+h*(np.array([i,j])+.5)+[.0137,.0071]; k = (T[:,:,0].min(1)<p[0])&(T[:,:,0].max(1)>p[0])&(T[:,:,1].min(1)<p[1])&(T[:,:,1].max(1)>p[1]); t = T[k]
            if not len(t): continue
            a,b,c = t[:,0],t[:,1],t[:,2]; d = (b[:,0]-a[:,0])*(c[:,1]-a[:,1])-(c[:,0]-a[:,0])*(b[:,1]-a[:,1]); d[d==0] = 1e-12
            u = ((p[0]-a[:,0])*(c[:,1]-a[:,1])-(c[:,0]-a[:,0])*(p[1]-a[:,1]))/d; w = ((b[:,0]-a[:,0])*(p[1]-a[:,1])-(p[0]-a[:,0])*(b[:,1]-a[:,1]))/d
            z = (a[:,2]+u*(b[:,2]-a[:,2])+w*(c[:,2]-a[:,2]))[(u>=0)&(w>=0)&(u+w<=1)]
            V[i,j] = (z[None]>zc[:,None]).sum(1)%2==1
    return V, lo
def solve(m, top, name, ys=((29,39),(52,62)), z0=50, feet=None):
    K0, X = ke(); V, lo = vox(m); el = np.argwhere(V); c = (X+1)//2; N = np.array(V.shape)+1
    ids = ((el[:,None]+c[None])@np.array([N[1]*N[2],N[2],1])); un, inv = np.unique(ids,return_inverse=True); inv = inv.reshape(ids.shape)
    P = np.c_[un//(N[1]*N[2]),un//N[2]%N[1],un%N[2]]*h+lo; D = (inv[:,:,None]*3+np.arange(3)).reshape(len(el),24)
    K = sp.csr_matrix((np.tile(K0.ravel(),len(el)),(np.repeat(D,24,1).ravel(),np.tile(D,(1,24)).ravel())),shape=(3*len(un),)*2)
    foot = ((P[:,1]>136)&(P[:,2]<18.6))|((P[:,1]<68)&(P[:,2]<21.1))
    if feet: foot = feet(P)
    post = (np.abs(P[:,0])>(19 if top>100 else 27))&(P[:,2]>z0)&(P[:,2]<top)&np.logical_or.reduce([(P[:,1]>a)&(P[:,1]<b) for a,b in ys])
    free = np.ones(3*len(un),bool); free[np.repeat(foot,3)] = 0; A = K[free][:,free]; J = sp.diags(1/A.diagonal()); out = []
    for ax,nm in ((1,"前へ3G"),(0,"横へ3G")):
        F = np.zeros((len(un),3)); F[post,ax] = .25*9.81*3/post.sum(); u = np.zeros(3*len(un)); x,info = cg(A,F.ravel()[free],M=J,rtol=1e-6,maxiter=20000); assert info==0; u[free] = x; u = u.reshape(-1,3)
        q = u.ravel()[D]; B = K0; k = .25*9.81*3/abs(u[post,ax].mean()); out.append(f"{nm} 柱の先 {np.abs(u[P[:,2]>top-3,ax]).max():.3f}mm 固有振動の目安 {np.sqrt(k*1000/.25)/6.283:.0f}Hz")
    print(name,"体積 %.1fcm3"%(m.volume/1000),"要素",len(el),"接地節点",int(foot.sum()),"|"," / ".join(out),flush=True)
if __name__ == "__main__":
    if "v3_8" in sys.argv[1]:   # 前の足を床へ戻した形。固定は床の足とケースの上
        solve(trimesh.load_mesh(sys.argv[1]),121.,"v3.8",((49,66),),44,lambda P: ((P[:,1]>136)&(P[:,2]<.6))|((P[:,1]<72)&(P[:,1]>5)&(P[:,2]<3.6))|((P[:,1]>28)&(P[:,1]<66)&(P[:,2]<21.6)))
    elif "v3_6" in sys.argv[1] or "v3_7" in sys.argv[1]:   # ネジで止めないので、固定するのは床の足とケースの上だけ（テープで浮かない前提）
        solve(trimesh.load_mesh(sys.argv[1]),121.,"v3.7" if "v3_7" in sys.argv[1] else "v3.6",((49,66),),44,lambda P: ((P[:,1]>146)&(P[:,2]<20.6)&(np.abs(P[:,0])<34))|((P[:,1]<72)&(P[:,2]<3.6))|((P[:,1]>28)&(P[:,1]<66)&(P[:,2]<21.6)))
    elif ("v3_4" in sys.argv[1] or "v3_5" in sys.argv[1]):   # 足は v3.3 と同じ。力は前の板の柱（溝の斜めの面）へ
        solve(trimesh.load_mesh(sys.argv[1]),121.,"v3.5" if "v3_5" in sys.argv[1] else "v3.4",((49,66),),44,lambda P: ((P[:,1]>146)&(P[:,2]>18)&(P[:,2]<22.1)&(np.abs(P[:,0])<34))|((P[:,1]>136)&(P[:,2]<.6))|((P[:,1]>108)&(P[:,1]<121)&(P[:,2]>24)&(P[:,2]<28.1)&(np.abs(P[:,0])<34))|((P[:,1]<72)&(P[:,2]<3.6))|((P[:,1]>28)&(P[:,1]<66)&(P[:,2]<21.6)))
    elif "v3_3" in sys.argv[1]:   # 足：ネジ4か所・床の6か所・ケースの上
        solve(trimesh.load_mesh(sys.argv[1]),126.,"v3.3",((50,58),),44,lambda P: ((P[:,1]>146)&(P[:,2]>18)&(P[:,2]<22.1)&(np.abs(P[:,0])<34))|((P[:,1]>136)&(P[:,2]<.6))|((P[:,1]>108)&(P[:,1]<121)&(P[:,2]>24)&(P[:,2]<28.1)&(np.abs(P[:,0])<34))|((P[:,1]<72)&(P[:,2]<3.6))|((P[:,1]>30)&(P[:,1]<59)&(P[:,2]<21.6)))
    elif "v3_2" in sys.argv[1]:   # 足：ネジ4か所・後ろの床・ケースの上
        solve(trimesh.load_mesh(sys.argv[1]),126.,"v3.2",((50,58),),44,lambda P: ((P[:,1]>144)&(P[:,2]<20.1))|((P[:,1]>108)&(P[:,1]<121)&(P[:,2]>24)&(P[:,2]<28.1)&(np.abs(P[:,0])<34))|((P[:,1]<72)&(P[:,2]<3.6))|((P[:,1]>30)&(P[:,1]<59)&(P[:,2]<21.6)))
    elif "v3_1" in sys.argv[1]:   # 足：後ろの床の溝・平らな床・前のくぼみとケースの上
        solve(trimesh.load_mesh(sys.argv[1]),122.,"v3.1",((48,55),),44,lambda P: ((P[:,1]>136)&(P[:,2]<.6))|((P[:,1]<72)&(P[:,2]<3.6))|((P[:,1]>30)&(P[:,1]<56)&(P[:,2]<21.1)))
    elif "v3_0" in sys.argv[1]:   # 足：床の4か所とケースの上
        solve(trimesh.load_mesh(sys.argv[1]),122.,"v3.0",((48,55),),44,lambda P: ((P[:,1]>55)&(P[:,2]<0.6))|((P[:,1]>30)&(P[:,1]<56)&(P[:,2]<21.1)))
    elif "v2_8" in sys.argv[1] or "v2_9" in sys.argv[1]:   # 足：耳の板の上とケースの上（後ろの足は床から浮くので数えない）
        solve(trimesh.load_mesh(sys.argv[1]),122.,"v2.9" if "v2_9" in sys.argv[1] else "v2.8",((48,55),),44,lambda P: ((P[:,1]>80)&(P[:,2]<8.1))|((P[:,1]>30)&(P[:,1]<56)&(P[:,2]<21.1)))
    elif "v2_7" in sys.argv[1]: solve(trimesh.load_mesh(sys.argv[1]),122.,"v2.7",((48,58),),44)
    else: solve(trimesh.load_mesh(sys.argv[1]),94.,"v2.6",((49,59),),44)
