"""v2.5 の線（橙）と車体モデルの線（水色）を、測るのに使った写真へ重ねる。"""
import sys; from pathlib import Path
H = Path(__file__).resolve().parent; sys.path.insert(0, str(H))
import numpy as np; from PIL import Image, ImageDraw, ImageOps
from build123d import import_step, GeomType
from rays import px; from car_from_photos import parts
P = Path(sys.argv[1]); N = {"T1":"20261229_101740","L":"20261229_155953","R":"20261229_160007","B":"20261229_160015"}
def lines(s): return [np.array([tuple(e.position_at(t)) for t in np.linspace(0, 1, 2 if e.geom_type == GeomType.LINE else 12)]) for e in s.edges()]
m = lines(import_step(str(H.parent/"rc_phone_mount_v2_5_solid.step"))); car = [l for n, c in parts().items() if n not in ("配線の範囲",) for l in lines(c)]
out = H/"overlay"; out.mkdir(exist_ok=True)
for v, n in N.items():
    im = ImageOps.exif_transpose(Image.open(P/(n+".jpg"))).convert("RGB").point(lambda q: min(255, int((q/255)**.65*255))); d = ImageDraw.Draw(im)
    for ls, col, w in ((car, (0,220,255), 3), (m, (255,130,0), 5)):
        for l in ls: d.line([tuple(q) for q in px(v, l)], fill=col, width=w)
    box = (150,500,1750,3400) if v == "T1" else ((300,0,3900,1700) if v != "B" else (1000,0,3100,1500))   # 背景の画面などを除く
    im = im.crop(box); im.thumbnail((1500,1500)); im.save(out/f"overlay_{v}.jpg", quality=85)
