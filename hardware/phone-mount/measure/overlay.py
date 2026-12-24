"""設計した台とスマホの線を、測るのに使った写真へ重ねる。photo_measure.py の後に実行する。"""
import sys, numpy as np
from pathlib import Path
from PIL import Image, ImageDraw
from scipy.spatial.transform import Rotation as Ro
here = Path(__file__).parent; sys.path.insert(0, str(here.parent)); import build as b
z = np.load(here/"points.npz"); C, f = z["C"], float(z["f"]); root = here.parents[2]/"docs/photos"
views = [(0, "user-files/chassis-top-full.jpg"), (3, "2026-10-30/07_chassis_overview.jpg"), (4, "user-files/after-desoldering.jpg")]
def pts(e, n=24): return np.array([e.positionAt(t).toTuple() for t in np.linspace(0, 1, 2 if e.geomType() == "LINE" else n)])
def draw(d, shape, c, col, w):
    for e in shape.edges().vals():
        q = Ro.from_rotvec(c[:3]).apply(pts(e))+c[3:6]; u = [(f*x/zz+484.5, f*y/zz+1024) for x, y, zz in q]; d.line(u, fill=col, width=w)
m, car = b.mount(), b.car(); W = Image.new("RGB", (969*3+40, 2048), "white")
for i, (k, n) in enumerate(views):
    im = Image.open(root/n).convert("RGB"); d = ImageDraw.Draw(im)
    for s in ("tyre0", "tyre1", "pad"): draw(d, car[s], C[k], (0, 200, 255), 2)
    draw(d, m, C[k], (255, 140, 0), 4)
    W.paste(im, (i*989, 0))
W.resize((W.width//2, 1024)).save(here/"overlay.jpg", quality=88)
