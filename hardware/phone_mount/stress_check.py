"""折れやすさの目安。fem_compare.py と同じ2mm立方体のFEMで、部位ごとの最大の応力（von Mises, MPa）を出す。
使い方: python stress_check.py rc_phone_mount_v3_6_solid.stl
固定は床の足（v3.7までは前のネジ台も）・ケースの上（テープで浮かない前提）。力はスマホ0.25kgに10Gぶん。2mm目なので角の細かい集中は拾えない。"""
import sys
import numpy as np, trimesh, scipy.sparse as sp
from scipy.sparse.linalg import cg
import fem_compare as F
h = F.h
def run(path, only=None, G=10):
    m = trimesh.load_mesh(path); K0, X = F.ke(); V, lo = F.vox(m); el = np.argwhere(V); c = (X+1)//2; N = np.array(V.shape)+1
    ids = (el[:,None]+c[None])@np.array([N[1]*N[2],N[2],1]); un, inv = np.unique(ids,return_inverse=True); inv = inv.reshape(ids.shape)
    P = np.c_[un//(N[1]*N[2]),un//N[2]%N[1],un%N[2]]*h+lo; D = (inv[:,:,None]*3+np.arange(3)).reshape(len(el),24); C0 = (el+.5)*h+lo
    K = sp.csr_matrix((np.tile(K0.ravel(),len(el)),(np.repeat(D,24,1).ravel(),np.tile(D,(1,24)).ravel())),shape=(3*len(un),)*2)
    foot = ((P[:,1]>136)&(P[:,2]<.6))|((P[:,1]<72)&(P[:,2]<3.6))|((P[:,1]>28)&(P[:,1]<66)&(P[:,2]<21.6)) if "v3_8" in path else ((P[:,1]>146)&(P[:,2]<20.6)&(np.abs(P[:,0])<34))|((P[:,1]<72)&(P[:,2]<3.6))|((P[:,1]>28)&(P[:,1]<66)&(P[:,2]<21.6))
    free = np.ones(3*len(un),bool); free[np.repeat(foot,3)] = 0; A = K[free][:,free]; J = sp.diags(1/A.diagonal())
    E, nu = F.E, F.nu; Cm = E/((1+nu)*(1-2*nu))*(np.diag([1-nu]*3+[(1-2*nu)/2]*3)); Cm[:3,:3] += E*nu/((1+nu)*(1-2*nu))*(1-np.eye(3))
    B = np.zeros((6,24))
    for i,(x,y,z) in enumerate(X):
        p,q,r = np.array([x,y,z])/8*(2/h); B[:,3*i:3*i+3] = [[p,0,0],[0,q,0],[0,0,r],[q,p,0],[0,r,q],[r,0,p]]
    Y, Z, AX = C0[:,1], C0[:,2], np.abs(C0[:,0])
    part = {"前の足":(Y>136)&(Z<19), "突起":(Y>74)&(Z>=39), "腕":(Y>74)&(Z>=19)&(Z<39), "まん中の足":(Y>56)&(Y<72)&(Z<27)&(AX>31), "後ろの足":(Y<14)&(Z<28), "腕の付け根":(Y>50)&(Y<=74)&(Z>=27)&(Z<42), "柱と枠":(Z>=42)}
    front = (np.abs(P[:,0])>27)&(P[:,2]>44)&(P[:,2]<121)&(P[:,1]>49)&(P[:,1]<66); back = (np.abs(P[:,0])>27)&(P[:,2]>44)&(P[:,2]<121)&(P[:,1]>28)&(P[:,1]<44)
    print(path, "要素", len(el), flush=True)
    for nm, ax, sg, post in (("前へ",1,1,front),("後ろへ",1,-1,back),("横へ",0,1,front),("腕の先を下へ20N",2,-1,(P[:,1]>146)&(P[:,2]>36)),("突起を前へ20N",1,1,(P[:,1]>84)&(P[:,1]<99)&(P[:,2]>50)&(P[:,2]<57)),("突起を横へ20N",0,1,(P[:,1]>84)&(P[:,1]<99)&(P[:,2]>50)&(P[:,2]<57))):
        if only and nm != only or not post.any(): continue
        f = np.zeros((len(un),3)); f[post,ax] = sg*(20 if "N" in nm else .25*9.81*G)/post.sum(); u = np.zeros(3*len(un)); x,info = cg(A,f.ravel()[free],M=J,rtol=1e-6,maxiter=20000); assert info==0; u[free] = x
        s = u[D]@B.T@Cm.T; vm = np.sqrt(((s[:,0]-s[:,1])**2+(s[:,1]-s[:,2])**2+(s[:,2]-s[:,0])**2)/2+3*(s[:,3:]**2).sum(1)); i = vm.argmax()
        print(nm if "N" in nm else f"{nm}{G}G", {k:round(float(vm[w].max()),2) for k,w in part.items() if w.any()}, "最大", round(float(vm[i]),2), "MPa 場所", C0[i].round(0).tolist(), flush=True)
if __name__ == "__main__": run(*sys.argv[1:3])   # 2つ目に「前へ」などを書くと、その向きだけ計算する
