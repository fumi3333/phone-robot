"""86用スマホ固定台を Fusion 上に履歴つきで作る。
寸法は「変更 > パラメータを変更」で直せる。座標は build.py と同じ（X=車の右、Y=前、Z=上）。
結果は out/ に書き出し、build.py の体積と比べて result.json に残す。
"""
import json, os, traceback
import adsk.core, adsk.fusion

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "out")

PARAMS = [  # 名前, mm, 説明
    ("box_screw_pitch", 42.0, "要実測: 黒い箱の上のネジ2本の中心間"),
    ("box_screw_slot", 12.0, "ネジ間隔のずれを吸収する長穴の動き幅"),
    ("box_screw_d", 3.4, "要実測: 箱のネジが通る穴"),
    ("phone_l", 162.3, "スマホの長さ"), ("phone_h", 77.2, "スマホの幅"), ("phone_t", 7.9, "スマホの厚み"),
    ("phone_gap", 2.6, "前後のすき間（ゴムシートの分）"),
    ("rail_w", 68.0, "レールの幅"), ("rail_front", 10.0, "箱のネジから前へ"), ("rail_back", 146.0, "箱のネジから後ろへ"),
    ("rail_t", 5.0, "レールの厚み"), ("cradle_back", 120.0, "箱のネジから受け台の後ろ端まで"),
    ("foot_w", 60.0, "足の幅"), ("foot_l", 52.0, "足の長さ"), ("foot_t", 5.0, "足の厚み"),
    ("tray_left", 76.0, "受けの左端"), ("tray_right", 72.0, "受けの右端"), ("tray_t", 4.0, "受けの床の厚み"),
    ("pad_h", 3.0, "ボタンを逃がす段差"),
    ("btn_left", 55.0, "要実測: ボタンの逃げの左端"), ("btn_right", 20.0, "要実測: ボタンの逃げの右端"),
    ("wall_t", 4.0, "前壁の厚み"), ("wall_h", 32.0, "前壁の高さ（カメラより下）"),
    ("lip_t", 3.0, "画面側の縁の厚み"), ("lip_h", 5.0, "画面側の縁の高さ"),
    ("band_w", 8.0, "輪ゴムの溝の幅"), ("screw_d", 3.4, "M3が通る穴"),
]
EXPECT = {"rail": 50122, "cradle": 55089, "phone_dummy": 98984}  # build.py の体積 mm3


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

    rail = b.box("rail", "-rail_w/2", "rail_w/2", "-rail_back", "rail_front", "0 mm", "rail_t", "new").bodies.item(0)
    rail.name = "rail"
    edges = adsk.core.ObjectCollection.create()
    for e in rail.edges:
        a, z = e.startVertex.geometry, e.endVertex.geometry
        if abs(a.x - z.x) < 1e-6 and abs(a.y - z.y) < 1e-6:
            edges.add(e)
    fi = root.features.filletFeatures.createInput()
    fi.addConstantRadiusEdgeSet(edges, vi("5 mm"), False)
    root.features.filletFeatures.add(fi)

    s = b.sketch(xy, "rail_holes")
    for sg in ("-", ""):
        x = "%sbox_screw_pitch/2" % sg
        b.rect(s, x + " - box_screw_slot/2", x + " + box_screw_slot/2", "-box_screw_d/2", "box_screw_d/2")
        for e in ("-", "+"):
            b.circle(s, "%s %s box_screw_slot/2" % (x, e), "0 mm", "box_screw_d")
        x = "%s18 mm" % sg
        b.rect(s, x + " - screw_d/2", x + " + screw_d/2", "-120 mm", "-60 mm")
        for y in ("-120 mm", "-60 mm"):
            b.circle(s, x, y, "screw_d")
    for x in (-27, -9, 9, 27):
        b.circle(s, "%d mm" % x, "-134 mm", "screw_d")
    b.extrude(s, "-1 mm", "rail_t + 2 mm", "cut", rail, "rail_holes")

    # 受け台。y() は受け台の後ろ端から、z は箱の上面から
    y = lambda e: "-cradle_back + " + e
    y0, y1 = "-cradle_back", y("lip_t")
    y2 = y("lip_t + phone_t + phone_gap"); y3 = y2 + " + wall_t"
    zf, zt = "rail_t + foot_t", "rail_t + foot_t + tray_t"
    zp = zt + " + pad_h"
    c = b.box("foot", "-foot_w/2", "foot_w/2", y0, y("foot_l"), "rail_t", "foot_t", "new").bodies.item(0)
    c.name = "cradle"
    b.box("tray", "-tray_left", "tray_right", y0, y3, zf, "tray_t", "join", c)
    b.box("pad_left", "-tray_left", "-btn_left", y0, y3, zt, "pad_h", "join", c)
    b.box("pad_right", "btn_right", "tray_right", y0, y3, zt, "pad_h", "join", c)
    b.box("wall", "-tray_left", "tray_right", y2, y3, zf, "tray_t + pad_h + wall_h", "join", c)
    b.box("lip", "-tray_left", "tray_right", y0, y1, zf, "tray_t + pad_h + lip_h", "join", c)

    s = b.sketch(root.yZConstructionPlane, "ribs")
    pts = [(y3 + " - 1 mm", zf + " - 1 mm"), (y("foot_l - 2 mm"), zf + " - 1 mm"), (y3 + " - 1 mm", zp + " + 24 mm")]
    sp = [s.modelToSketchSpace(adsk.core.Point3D.create(0, b.val(p), b.val(q))) for p, q in pts]
    L = s.sketchCurves.sketchLines
    l1 = L.addByTwoPoints(sp[0], sp[1]); l2 = L.addByTwoPoints(l1.endSketchPoint, sp[2])
    L.addByTwoPoints(l2.endSketchPoint, l1.startSketchPoint)
    for pt, (p, q) in zip((l1.startSketchPoint, l1.endSketchPoint, l2.endSketchPoint), pts):
        b.pin(s, pt, 1, p); b.pin(s, pt, 2, q)
    b.extrude(s, "-28 mm", "3.5 mm", "join", c, "rib_left")
    b.extrude(s, "24.5 mm", "3.5 mm", "join", c, "rib_right")

    s = b.sketch(xy, "band_grooves")
    for x in ("-12 mm", "50 mm"):
        b.rect(s, x + " - band_w/2", x + " + band_w/2", y0 + " - 1 mm", y3 + " + 1 mm")
    b.extrude(s, zf + " - 1 mm", "2.5 mm", "cut", c, "band_grooves")
    s = b.sketch(xy, "foot_holes")
    for x in ("-18 mm", "18 mm"):
        for v in ("27 mm", "43 mm"):
            b.circle(s, x, y(v), "screw_d")
    b.extrude(s, "rail_t - 1 mm", "foot_t + 2 mm", "cut", c, "foot_holes")

    ph = b.box("phone_dummy", "-phone_l/2", "phone_l/2", y("lip_t + phone_gap/2"), y("lip_t + phone_gap/2 + phone_t"),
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
        for n, v in (("box_screw_pitch", 46), ("wall_h", 28), ("cradle_back", 112)):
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
        for n in ("rail", "cradle"):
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
