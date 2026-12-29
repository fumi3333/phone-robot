# Autodesk Fusion 用スクリプト：AE86 (Jozen 1/16) スマホ固定治具 v2.5
# 側面は1枚のスケッチ（外形＋窓3つ、角の丸み込み）。左右をつなぐ部材もスケッチの段階で内角を丸める。
# 寸法は mount_v2_5_geometry.py（mm）。Fusion API は cm なので 0.1 倍して渡す。
import importlib
import os
import sys
import traceback

import adsk.core
import adsk.fusion

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = r"C:\phone-robot\hardware\phone_mount"
SHOTS = os.path.join(OUT, "screenshots_v2_5")
LOG = os.path.join(OUT, "fusion_autobuild_v2_5.log")
NAMES = ["rc_phone_mount_v2_5.f3d", "AE86_スマホ固定治具_v2.5_松田晴史_2527084.f3d"]
MM = 0.1


def log(text):
    with open(LOG, "a", encoding="utf-8") as f:
        f.write(text + "\n")


def run(context):
    try:
        if HERE not in sys.path:
            sys.path.insert(0, HERE)
        import mount_v2_5_geometry as G
        G = importlib.reload(G)

        app = adsk.core.Application.get()
        app.documents.add(adsk.core.DocumentTypes.FusionDesignDocumentType)
        design = adsk.fusion.Design.cast(app.activeProduct)
        design.designType = adsk.fusion.DesignTypes.ParametricDesignType
        comp = design.rootComponent
        ext = comp.features.extrudeFeatures
        val = adsk.core.ValueInput.createByReal
        P = adsk.core.Point3D.create
        OP = adsk.fusion.FeatureOperations
        PLANES = {
            "YZ": (comp.yZConstructionPlane, lambda a, b: P(0, a * MM, b * MM), lambda n: n.x),
            "XZ": (comp.xZConstructionPlane, lambda a, b: P(a * MM, 0, b * MM), lambda n: n.y),
            "XY": (comp.xYConstructionPlane, lambda a, b: P(a * MM, b * MM, 0), lambda n: n.z),
        }

        def sketch(name, pl, loops):
            plane, to3d, comp_of = PLANES[pl]
            sk = comp.sketches.add(plane)
            sk.name = name
            sk.isComputeDeferred = True
            lines, arcs = sk.sketchCurves.sketchLines, sk.sketchCurves.sketchArcs
            loc = lambda q: sk.modelToSketchSpace(to3d(*q))
            for lp in loops:
                segs = G.rounded(lp)
                first = last = None
                for i, s in enumerate(segs):
                    a = last if last else loc(s[1])
                    b = first if (first and i == len(segs) - 1) else loc(s[-1])
                    if s[0] == "L":
                        c = lines.addByTwoPoints(a, b)
                        sp, ep = c.startSketchPoint, c.endSketchPoint
                    else:
                        c = arcs.addByThreePoints(a, loc(s[2]), b)
                        sp, ep = c.startSketchPoint, c.endSketchPoint
                        tgt = loc(s[-1])
                        if sp.geometry.distanceTo(tgt) < ep.geometry.distanceTo(tgt):
                            sp, ep = ep, sp
                    first = first or sp
                    last = ep
            sk.isComputeDeferred = False
            if name.endswith("_Multi"):     # 離れた輪郭をまとめて押し出す
                if sk.profiles.count != len(loops):
                    raise RuntimeError("%s: 輪郭の数が違う (%d/%d)" % (name, sk.profiles.count, len(loops)))
                best = adsk.core.ObjectCollection.create()
                for i in range(sk.profiles.count):
                    best.add(sk.profiles.item(i))
                return best, (1 if comp_of(plane.geometry.normal) > 0 else -1)
            best = max((sk.profiles.item(i) for i in range(sk.profiles.count)),
                       key=lambda p: (p.profileLoops.count, p.areaProperties().area))
            if best.profileLoops.count != len(loops):
                raise RuntimeError("%s: 輪郭が閉じていない (%d/%d)" % (name, best.profileLoops.count, len(loops)))
            return best, (1 if comp_of(plane.geometry.normal) > 0 else -1)

        def push(name, prof, sign, start, length, op):
            e = ext.createInput(prof, op)
            e.startExtent = adsk.fusion.OffsetStartDefinition.create(val(start * MM * sign))
            e.setDistanceExtent(False, val(length * MM * sign))
            f = ext.add(e)
            f.name = name
            return f

        t = G.X_OUT - G.X_IN
        prof, sg = sketch("01_Side_Frame_OnePiece", "YZ", G.SIDE)
        push("Side_R", prof, sg, G.X_IN, t, OP.NewBodyFeatureOperation)
        push("Side_L", prof, sg, -G.X_OUT, t, OP.NewBodyFeatureOperation)
        for name, pl, loops, start, length in G.CROSS:
            prof, sg = sketch(name, pl, loops)
            push(name[3:], prof, sg, start, length, OP.JoinFeatureOperation)

        prof, sg = sketch("13_Foot_Pockets_Multi", "XY", G.POCKET)
        push("Foot_Pockets", prof, sg, G.BOSS_TOP - 1, G.POCKET_H + 1, OP.CutFeatureOperation)

        def circles(name, items):
            sk = comp.sketches.add(comp.xYConstructionPlane)
            sk.name = name
            for x, y, r in items:
                sk.sketchCurves.sketchCircles.addByCenterRadius(P(x * MM, y * MM, 0), r * MM)
            col = adsk.core.ObjectCollection.create()
            for i in range(sk.profiles.count):
                col.add(sk.profiles.item(i))
            return col

        push("Foot_Pins", circles("14_Foot_Pins", G.PINS), 1, G.CASE_TOP - G.PIN_L, G.PIN_L + 1, OP.JoinFeatureOperation)
        push("Top_Holes", circles("15_Top_Holes_M3x4_Quarter", G.HOLES), 1, G.CAP_Z0 - 1, G.TOP - G.CAP_Z0 + 2,
             OP.CutFeatureOperation)

        if comp.bRepBodies.count != 1:
            raise RuntimeError("ボディが %d 個に分かれている" % comp.bRepBodies.count)
        body = comp.bRepBodies.item(0)
        body.name = "PhoneMount_v2_5_OnePiece"

        edges = adsk.core.ObjectCollection.create()
        for e in body.edges:
            b = e.boundingBox
            if min(abs(b.minPoint.x), abs(b.maxPoint.x)) > G.X_OUT * MM - 1e-3 and b.minPoint.x * b.maxPoint.x > 0:
                edges.add(e)
        fi = comp.features.filletFeatures.createInput()
        fi.addConstantRadiusEdgeSet(edges, val(G.EDGE_R * MM), True)
        comp.features.filletFeatures.add(fi).name = "Outer_Edges_R1p5"

        body = comp.bRepBodies.item(0)
        bb = body.boundingBox
        health = [design.timeline.item(i).name for i in range(design.timeline.count)
                  if design.timeline.item(i).healthState != adsk.fusion.FeatureHealthStates.HealthyFeatureHealthState]
        log("BODY count=%d solid=%s volume_cm3=%.3f size_mm=%.2f,%.2f,%.2f timeline=%d unhealthy=%s" % (
            comp.bRepBodies.count, body.isSolid, body.volume,
            (bb.maxPoint.x - bb.minPoint.x) * 10, (bb.maxPoint.y - bb.minPoint.y) * 10,
            (bb.maxPoint.z - bb.minPoint.z) * 10, design.timeline.count, health))

        for n in NAMES:
            p = os.path.join(OUT, n)
            ok = design.exportManager.execute(design.exportManager.createFusionArchiveExportOptions(p))
            log("F3D %s %s %d bytes" % (ok, n, os.path.getsize(p)))

        # モデルだけの画像（画面全体のスクショは別に撮る）
        os.makedirs(SHOTS, exist_ok=True)
        for sk in comp.sketches:
            sk.isLightBulbOn = False
        vp = app.activeViewport
        c0 = P(0, 8.0, 7.5)
        for n, (dx, dy, dz) in {"model_01_iso_front": (30, 34, 24), "model_02_iso_rear": (30, -34, 24),
                                "model_03_side": (50, 0, 0), "model_04_front": (0, 50, 0),
                                "model_05_top": (0, 0, 50), "model_06_below": (28, 30, -26)}.items():
            cam = vp.camera
            cam.isSmoothTransition = False
            cam.target = c0
            cam.eye = P(c0.x + dx, c0.y + dy, c0.z + dz)
            cam.upVector = adsk.core.Vector3D.create(0, 1, 0) if n.endswith("top") else adsk.core.Vector3D.create(0, 0, 1)
            cam.isFitView = True
            vp.camera = cam
            vp.refresh()
            adsk.doEvents()
            log("IMG %s %s" % (n, vp.saveAsImageFile(os.path.join(SHOTS, n + ".png"), 1600, 1100)))
        cam = vp.camera
        cam.isSmoothTransition = False
        cam.target, cam.eye = c0, P(30, 42, 31.5)
        cam.upVector = adsk.core.Vector3D.create(0, 0, 1)
        cam.isFitView = True
        vp.camera = cam
        vp.refresh()
        log("BUILD_V2_5_SUCCESS")
    except Exception:
        log("BUILD_V2_5_ERROR\n" + traceback.format_exc())
