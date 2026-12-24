"""86用スマホ固定台を Fusion 上に履歴つきで作る。
寸法は「変更 > パラメータを変更」で直せる。座標は build.py と同じ（X=車の右、Y=前、Z=上）。
結果は out/ に書き出し、build.py の体積と比べて result.json に残す。
"""
import json, os, traceback
import adsk.core, adsk.fusion

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "out")

PARAMS = [  # 名前, mm, 説明
    ("boss_pitch", 36.4, "箱のボス2本の中心間（写真から。±1mm）"), ("boss_slot", 3.0, "長穴の動き幅"),
    ("boss_d", 3.2, "要実測: ネジが通る穴"), ("head_d", 7.0, "ネジの頭の座ぐり"), ("head_floor", 2.5, "ネジの頭の下に残る厚み"),
    ("phone_l", 162.3, "スマホの長さ"), ("phone_h", 77.2, "スマホの幅"), ("phone_t", 7.9, "スマホの厚み"),
    ("phone_gap", 2.6, "前後のすき間（ゴムシートの分）"),
    ("base_w", 60.0, "板の幅"), ("base_front", 14.0, "ボスから板の前端"), ("base_t", 4.0, "板の厚み"),
    ("back", 69.5, "ボスから台の後ろ端"), ("tray_left", 76.0, "受けの左端"), ("tray_right", 72.0, "受けの右端"),
    ("pad_h", 3.0, "ボタンを逃がす段差"), ("btn_left", 55.0, "要実測: ボタンの逃げの左端"), ("btn_right", 20.0, "要実測: ボタンの逃げの右端"),
    ("wall_t", 4.0, "前壁の厚み"), ("wall_h", 32.0, "前壁の高さ（カメラより下）"), ("lip_t", 3.0, "画面側の縁の厚み"), ("lip_h", 5.0, "画面側の縁の高さ"),
    ("rib_t", 3.5, "リブの厚み"), ("rib_len", 30.0, "リブの長さ"), ("rib_h", 24.0, "リブの高さ"),
    ("band_w", 8.0, "輪ゴムの溝の幅"), ("mid_x", 25.2, "後ろの穴の左右位置"), ("mid_y", 61.5, "後ろの穴の前後位置"), ("screw_d", 3.4, "M3が通る穴"),
]
EXPECT = {"mount": 52954.7, "phone_dummy": 98984}  # build.py の体積 mm3


class Builder:
    def __init__(self, design):
        self.d = design
        self.root = design.rootComponent
        self.um = design.unitsManager

    def val(self, e):
        return self.um.evaluateExpression(e, "mm")

    def sketch(self, plane, name):
        s = self.root.sketches.add(plane)
        s.name = name
        s.isComputeDeferred = False
        return s

    def pin(self, s, pt, axis, expr):
        """点を原点から axis 方向に expr の位置へ寸法で止める。"""
        v = self.val(expr)
        o = s.modelToSketchSpace(adsk.core.Point3D.create(0, 0, 0))
        a = s.modelToSketchSpace(adsk.core.Point3D.create(*[1 if i == axis else 0 for i in range(3)]))
        horiz = abs(a.x - o.x) > abs(a.y - o.y)
        if abs(v) < 1e-6:
            g = s.geometricConstraints
            (g.addVerticalPoints if horiz else g.addHorizontalPoints)(s.originPoint, pt)
            return
        ori = adsk.fusion.DimensionOrientations
        q = pt.geometry
        dim = s.sketchDimensions.addDistanceDimension(
            s.originPoint, pt,
            ori.HorizontalDimensionOrientation if horiz else ori.VerticalDimensionOrientation,
            adsk.core.Point3D.create(q.x + .4, q.y + .4, 0))
        dim.parameter.expression = expr if v > 0 else "-(%s)" % expr

    def rect(self, s, x0, x1, y0, y1):
        p = [s.modelToSketchSpace(adsk.core.Point3D.create(self.val(x), self.val(y), 0)) for x, y in ((x0, y0), (x1, y1))]
        ls = s.sketchCurves.sketchLines.addTwoPointRectangle(p[0], p[1])
        g = s.geometricConstraints
        for i in range(4):
            l = ls.item(i); a, b = l.startSketchPoint.geometry, l.endSketchPoint.geometry
            try:
                (g.addHorizontal if abs(a.y - b.y) < 1e-6 else g.addVertical)(l)
            except RuntimeError:
                pass  # 既に拘束済み
        lo, hi = ls.item(0).startSketchPoint, ls.item(1).endSketchPoint
        for pt in (lo, hi):
            m = s.sketchToModelSpace(pt.geometry)
            self.pin(s, pt, 0, x0 if abs(m.x - self.val(x0)) < 1e-5 else x1)
            self.pin(s, pt, 1, y0 if abs(m.y - self.val(y0)) < 1e-5 else y1)

    def circle(self, s, x, y, d):
        c = s.sketchCurves.sketchCircles.addByCenterRadius(
            s.modelToSketchSpace(adsk.core.Point3D.create(self.val(x), self.val(y), 0)), self.val(d) / 2)
        q = c.centerSketchPoint.geometry
        dim = s.sketchDimensions.addDiameterDimension(c, adsk.core.Point3D.create(q.x + .5, q.y + .5, 0))
        dim.parameter.expression = d
        self.pin(s, c.centerSketchPoint, 0, x)
        self.pin(s, c.centerSketchPoint, 1, y)

    def extrude(self, s, start, dist, op, body=None, name=None):
        ops = adsk.fusion.FeatureOperations
        prof = adsk.core.ObjectCollection.create()
        for i in range(s.profiles.count):
            prof.add(s.profiles.item(i))
        ex = self.root.features.extrudeFeatures
        inp = ex.createInput(prof, {"new": ops.NewBodyFeatureOperation, "join": ops.JoinFeatureOperation,
                                    "cut": ops.CutFeatureOperation}[op])
        vi = adsk.core.ValueInput.createByString
        inp.startExtent = adsk.fusion.OffsetStartDefinition.create(vi(start))
        inp.setOneSideExtent(adsk.fusion.DistanceExtentDefinition.create(vi(dist)),
                             adsk.fusion.ExtentDirections.PositiveExtentDirection)
        if body:
            inp.participantBodies = [body]
        f = ex.add(inp)
        if name:
            f.name = name
        s.isVisible = False
        return f

    def box(self, name, x0, x1, y0, y1, z0, h, op="join", body=None):
        s = self.sketch(self.root.xYConstructionPlane, name)
        self.rect(s, x0, x1, y0, y1)
        return self.extrude(s, z0, h, op, body, name)


def build(design):
    b = Builder(design)
    vi = adsk.core.ValueInput.createByString
    for n, v, c in PARAMS:
        design.userParameters.add(n, vi("%s mm" % v), "mm", c)
    xy, root = b.root.xYConstructionPlane, b.root
    y0 = "-back"; y1 = "-back + lip_t"; y2 = y1 + " + phone_t + phone_gap"; y3 = y2 + " + wall_t"; zp = "base_t + pad_h"
    m = b.box("base", "-base_w/2", "base_w/2", y0, "base_front", "0 mm", "base_t", "new").bodies.item(0)
    m.name = "mount"
    b.box("tray", "-tray_left", "tray_right", y0, y3, "0 mm", "base_t", "join", m)
    b.box("pad_left", "-tray_left", "-btn_left", y0, y3, "base_t", "pad_h", "join", m)
    b.box("pad_right", "btn_right", "tray_right", y0, y3, "base_t", "pad_h", "join", m)
    b.box("wall", "-tray_left", "tray_right", y2, y3, "0 mm", zp + " + wall_h", "join", m)
    b.box("lip", "-tray_left", "tray_right", y0, y1, "0 mm", zp + " + lip_h", "join", m)

    s = b.sketch(root.yZConstructionPlane, "ribs")
    pts = [(y3 + " - 1 mm", "base_t - 1 mm"), (y3 + " + rib_len", "base_t - 1 mm"), (y3 + " + rib_len", "base_t"), (y3 + " - 1 mm", zp + " + rib_h")]
    sp = [s.modelToSketchSpace(adsk.core.Point3D.create(0, b.val(p), b.val(q))) for p, q in pts]
    L = s.sketchCurves.sketchLines
    ls = [L.addByTwoPoints(sp[0], sp[1])]
    for q in sp[2:]:
        ls.append(L.addByTwoPoints(ls[-1].endSketchPoint, q))
    L.addByTwoPoints(ls[-1].endSketchPoint, ls[0].startSketchPoint)
    for pt, (p, q) in zip([ls[0].startSketchPoint] + [l.endSketchPoint for l in ls], pts):
        b.pin(s, pt, 1, p); b.pin(s, pt, 2, q)
    b.extrude(s, "-base_w/2", "rib_t", "join", m, "rib_left")
    b.extrude(s, "base_w/2 - rib_t", "rib_t", "join", m, "rib_right")

    for nm, d, z0 in (("boss_holes", "boss_d", "-1 mm"), ("boss_heads", "head_d", "head_floor")):
        s = b.sketch(xy, nm)
        for sg in ("-", ""):
            x = "%sboss_pitch/2" % sg
            b.rect(s, x + " - boss_slot/2", x + " + boss_slot/2", "-%s/2" % d, "%s/2" % d)
            for e in ("-", "+"):
                b.circle(s, "%s %s boss_slot/2" % (x, e), "0 mm", d)
        b.extrude(s, z0, "base_t + 2 mm", "cut", m, nm)
    for nm, d, z0 in (("mid_holes", "screw_d", "-1 mm"), ("mid_heads", "7 mm", "2 mm")):
        s = b.sketch(xy, nm)
        for sg in ("-", ""):
            b.circle(s, "%smid_x" % sg, "-mid_y", d)
        b.extrude(s, z0, zp + " + 2 mm", "cut", m, nm)
    s = b.sketch(xy, "windows")
    b.rect(s, "-9 mm", "9 mm", "-9 mm", "9 mm")
    for x in (-20, 20):
        for v in (-49.5, -18):
            b.rect(s, "%g mm" % (x - 2.5), "%g mm" % (x + 2.5), "%g mm" % v, "%g mm" % (v + 2))
    b.rect(s, "-12 mm - band_w/2", "-12 mm + band_w/2", y3, y3 + " + 3.5 mm")
    b.extrude(s, "-1 mm", "base_t + 2 mm", "cut", m, "windows")
    s = b.sketch(xy, "band_grooves")
    for x in ("-12 mm", "50 mm"):
        b.rect(s, x + " - band_w/2", x + " + band_w/2", y0 + " - 1 mm", y3)
    b.extrude(s, "-1 mm", "2.5 mm", "cut", m, "band_grooves")

    ph = b.box("phone_dummy", "-phone_l/2", "phone_l/2", y1 + " + phone_gap/2", y1 + " + phone_gap/2 + phone_t",
               zp, "phone_h", "new").bodies.item(0)
    ph.name = "phone_dummy"
    ph.opacity = 0.35


def report(design):
    r = {"bodies": {}, "not_healthy": []}
    for body in design.rootComponent.bRepBodies:
        bb = body.boundingBox
        r["bodies"][body.name] = {
            "volume_mm3": round(body.volume * 1000, 1), "expected_mm3": EXPECT.get(body.name),
            "size_mm": [round(10 * (getattr(bb.maxPoint, k) - getattr(bb.minPoint, k)), 2) for k in "xyz"],
            "min_mm": [round(10 * getattr(bb.minPoint, k), 2) for k in "xyz"]}
    for o in design.timeline:
        if o.healthState != adsk.fusion.FeatureHealthStates.HealthyFeatureHealthState:
            r["not_healthy"].append([o.name, o.errorOrWarningMessage])
    return r


def run(context):
    app = adsk.core.Application.get()
    res = {"fusion": app.version}
    os.makedirs(OUT, exist_ok=True)
    try:
        app.documents.add(adsk.core.DocumentTypes.FusionDesignDocumentType)
        design = adsk.fusion.Design.cast(app.activeProduct)
        design.designType = adsk.fusion.DesignTypes.ParametricDesignType
        design.fusionUnitsManager.distanceDisplayUnits = adsk.fusion.DistanceUnits.MillimeterDistanceUnits
        build(design)
        res["base"] = report(design)
        # 寸法を変えて崩れないかを試し、元へ戻す
        for n, v in (("boss_pitch", 38), ("wall_h", 28), ("back", 67)):
            p = design.userParameters.itemByName(n); old = p.expression
            p.expression = "%s mm" % v; adsk.doEvents()
            res["change_%s_%s" % (n, v)] = report(design)
            p.expression = old; adsk.doEvents()
        res["restored"] = report(design)
        em, root = design.exportManager, design.rootComponent
        res["export"] = {}
        def ex(k, f):
            try: res["export"][k] = bool(f())
            except Exception as e: res["export"][k] = str(e)
        ex("f3d", lambda: em.execute(em.createFusionArchiveExportOptions(os.path.join(OUT, "phone_mount_86.f3d"))))
        ex("step", lambda: em.execute(em.createSTEPExportOptions(os.path.join(OUT, "phone_mount_86_fusion.step"))))
        for n in ("mount",):
            ex(n + "_stl", lambda: em.execute(em.createSTLExportOptions(root.bRepBodies.itemByName(n), os.path.join(OUT, n + "_fusion.stl"))))
        vp = app.activeViewport
        cam = vp.camera
        cam.eye = adsk.core.Point3D.create(30, 25, 25); cam.target = adsk.core.Point3D.create(0, -7, 4)
        cam.upVector = adsk.core.Vector3D.create(0, 0, 1); cam.isFitView = True; cam.isSmoothTransition = False
        vp.camera = cam; adsk.doEvents()
        ex("png", lambda: vp.saveAsImageFile(os.path.join(OUT, "fusion_view.png"), 1400, 900))
    except Exception:
        res["error"] = traceback.format_exc()
    with open(os.path.join(OUT, "result.json"), "w", encoding="utf-8") as f:
        json.dump(res, f, ensure_ascii=False, indent=1)
    app.log("PhoneMount86: " + ("ERROR" if "error" in res else "done"))
