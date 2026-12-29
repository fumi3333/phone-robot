"""car_detailed を写真と同じカメラで描き、写真と並べる（左：写真、中：モデル、右：半分ずつ重ねた絵）。"""
import sys, json, base64; from pathlib import Path
import numpy as np; from PIL import Image, ImageOps
from scipy.spatial.transform import Rotation as Ro
from rays import z as Z, vs, f, S, SZ
H = Path(__file__).resolve().parent; P = Path(sys.argv[1]); O = Path(sys.argv[2]); rng = np.random.default_rng(0)
N = {"T1":("20261229_101740",(150,0,1850,3300)),"L":("20261229_155953",(100,350,3900,1700)),"R":("20261229_160007",(300,150,3900,1500)),"B":("20261229_160015",(1200,250,2900,1450))}
pts = []; cols = []; nor = []
for d in json.loads((H/"car_detailed_mesh.json").read_text(encoding="utf-8")):
    v = np.frombuffer(base64.b64decode(d["v"]),"<f4").reshape(-1,3); t = np.frombuffer(base64.b64decode(d["i"]),"<u4").reshape(-1,3)
    a,b,c = v[t[:,0]],v[t[:,1]],v[t[:,2]]; n = np.cross(b-a,c-a); ar = np.linalg.norm(n,axis=1)/2; k = np.maximum(1,(ar*22).astype(int)); i = np.repeat(np.arange(len(t)),k)
    u,w = rng.random((2,len(i))); m = u+w>1; u[m],w[m] = 1-u[m],1-w[m]
    pts.append(a[i]+(b-a)[i]*u[:,None]+(c-a)[i]*w[:,None]); nor.append((n/np.maximum(2*ar,1e-9)[:,None])[i]); cols.append(np.tile([int(d["c"][j:j+2],16) for j in (1,3,5)],(len(i),1)))
X = np.concatenate(pts); C = np.concatenate(cols).astype(float); M = np.concatenate(nor)
for v,(name,box) in N.items():
    c = Z["C"][vs.index(v)]; q = Ro.from_rotvec(c[:3]).apply(X/S)+c[3:6]; k = .25
    x = ((f*q[:,0]/q[:,2]+SZ[v][0]/2-box[0])*k).astype(int); y = ((f*q[:,1]/q[:,2]+SZ[v][1]/2-box[1])*k).astype(int); W,Hh = int((box[2]-box[0])*k),int((box[3]-box[1])*k)
    ok = (x>=0)&(x<W)&(y>=0)&(y<Hh); o = np.argsort(-q[ok,2]); nn = Ro.from_rotvec(c[:3]).apply(M[ok]); sh = .75+.75*np.clip(np.abs(nn@np.array([-.35,-.6,-.7])),0,1)
    im = np.full((Hh,W,3),245.); im[y[ok][o],x[ok][o]] = np.clip(C[ok]*sh[:,None]*1.25+12,0,255)[o]
    ph = ImageOps.exif_transpose(Image.open(P/(name+".jpg"))).convert("RGB").crop(box).resize((W,Hh)).point(lambda p:min(255,int((p/255)**.6*255*1.1)))
    r = Image.fromarray(im.astype("uint8")); mix = Image.blend(ph,r,.5)
    out = Image.new("RGB",(W*3,Hh)) if W<Hh*1.6 else Image.new("RGB",(W,Hh*3))
    for i,g in enumerate((ph,r,mix)): out.paste(g,(W*i,0) if W<Hh*1.6 else (0,Hh*i))
    out.save(O/f"match_{v}.png")
