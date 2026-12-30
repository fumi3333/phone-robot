# 車体と治具を組んだ STEP（export_car_and_mount.py が作る）を Fusion に読み込み、.f3d に書き出す
import os, traceback
import adsk.core, adsk.fusion
OUT = r"C:\phone-robot\hardware\phone_mount"
LOG = os.path.join(OUT, "fusion_car_and_mount.log")


def log(t):
    with open(LOG, "a", encoding="utf-8") as f:
        f.write(t + "\n")


def run(context):
    try:
        app = adsk.core.Application.get()
        im = app.importManager
        im.importToNewDocument(im.createSTEPImportOptions(os.path.join(OUT, "AE86_car_and_mount_v3_7.step")))
        design = adsk.fusion.Design.cast(app.activeProduct)
        root = design.rootComponent
        n = root.bRepBodies.count + sum(o.component.bRepBodies.count for o in root.allOccurrences)
        b = root.boundingBox
        log("OCC %d BODY %d size_mm %.1f,%.1f,%.1f" % (root.allOccurrences.count, n, *[(getattr(b.maxPoint, a) - getattr(b.minPoint, a)) * 10 for a in "xyz"]))
        p = os.path.join(OUT, "AE86_車体と治具_v3.7_松田晴史_2527084.f3d")
        ok = design.exportManager.execute(design.exportManager.createFusionArchiveExportOptions(p))
        log("F3D %s %d bytes" % (ok, os.path.getsize(p)))
        vp = app.activeViewport
        cam = vp.camera
        cam.isSmoothTransition = False
        cam.target, cam.eye = adsk.core.Point3D.create(0, 10, 5), adsk.core.Point3D.create(35, 50, 35)
        cam.upVector = adsk.core.Vector3D.create(0, 0, 1)
        cam.isFitView = True
        vp.camera = cam
        vp.refresh()
        log("IMG %s" % vp.saveAsImageFile(os.path.join(OUT, "screenshots_v3_7", "car_and_mount.png"), 1600, 1100))
        log("SUCCESS")
    except Exception:
        log("ERROR\n" + traceback.format_exc())
