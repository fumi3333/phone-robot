# Autodesk Fusion (学生無料版 / 個人用無料版 共通) パラメトリック生成スクリプト v2.4
# AE86 (Jozen 1/16) 用 スマホ固定治具 v2.4
# 構造: 後ろスマホ固定タワー + リブ付き前足(Y=60..158) + 左右トラス筋交い + ESP32保護アーチ(内高66mm)
# 単位: Fusion API 内部単位は cm (1.0 = 10mm)

import os
import math
import adsk.core
import adsk.fusion
import traceback


def collect_all_profiles(sketch):
    col = adsk.core.ObjectCollection.create()
    for i in range(sketch.profiles.count):
        col.add(sketch.profiles.item(i))
    return col


def run(context):
    ui = None
    try:
        app = adsk.core.Application.get()
        ui = app.userInterface
        doc = app.documents.add(adsk.core.DocumentTypes.FusionDesignDocumentType)
        design = adsk.fusion.Design.cast(doc.products.itemByProductType("DesignProductType"))
        if not design:
            design = adsk.fusion.Design.cast(app.activeProduct)
        if not design:
            ui.messageBox("デザインワークスペースを開いてから実行してください。")
            return

        design.designType = adsk.fusion.DesignTypes.ParametricDesignType
        comp = design.rootComponent
        try:
            comp.name = "AE86_Phone_Mount_v2_4"
        except:
            pass

        sketches = comp.sketches
        extrudes = comp.features.extrudeFeatures
        fillets = comp.features.filletFeatures
        chamfers = comp.features.chamferFeatures
        planes = comp.constructionPlanes

        # ===== パラメータ（cm単位: 1.0cm = 10mm） =====
        W = 6.80          # タワー外幅 (68.0mm: タイヤ内間隔74.9mmに片側3.5mm余裕)
        D = 6.30          # 後ろタワー奥行 (63.0mm: Y=0 後端バンパー側, Y=63 前端)
        H = 11.60         # 全高 (116.0mm: 棚35 + スマホ77 + 天面4)
        WALL = 0.30       # 壁厚 (3.0mm)
        CAP = 0.40        # 天面厚 (4.0mm)
        R_OUT = 0.45      # 外周縦エッジ角丸 (4.5mm)

        SLOT_Y0 = 2.35    # スマホ横スリット後端 (23.5mm)
        SLOT_Y1 = 3.85    # スマホ横スリット前端 (幅15.0mm)
        SLOT_Z0 = 3.50    # スマホ受け棚上面 (35.0mm)
        SLOT_Z1 = 11.20   # スリット上端 (有効高77.0mm)
        SHELF_T = 0.50    # 棚厚 (Z=30..35mm)

        AX_Y0 = 1.00      # タイヤ逃げ後端 (10.0mm)
        AX_Y1 = 4.80      # タイヤ逃げ前端 (48.0mm)
        AX_H = 3.00       # タイヤ逃げ高さ (30.0mm: タイヤ上端27+余裕3)

        NOTCH_W = 5.00    # 後面2つ穴突起逃げ幅 (50.0mm: 実測幅~45.1+余裕)
        NOTCH_H = 6.80    # 後面2つ穴突起逃げ高 (68.0mm: 実測高65.0+余裕3)

        FOOT_H = 0.25     # 後部底の平らな足厚 (2.5mm)

        # v2.4 前足（リブ付きランナー）・トラス筋交い・ESP32保護アーチ
        RUN_Y0 = 6.00     # タワーへ3mmめり込ませて結合 (60.0mm)
        RUN_Y1 = 15.80    # 前輪後ろの平たい段(Y=144.4..160.1)へ着地 (158.0mm)
        RUN_W = 0.80      # 片側前足幅 (8.0mm -> X=±26..34)
        RUN_Z0 = 2.80     # 前段高さ (28.0mm: 写真校正)
        RUN_Z1 = 3.40     # ランナー底板上面 (厚6.0mm)
        RIB_W = 0.25      # 外側補強リブ幅 (2.5mm)
        RIB_Z1 = 4.00     # 外側補強リブ上端 (高さ+6.0mm -> 断面二次モーメント強化)

        TRUSS_T = 0.60    # トラス筋交い幅 (6.0mm, 外側面へ揃える)
        ARCH_Y0 = 9.00    # ESP32保護アーチ後端 (90.0mm)
        ARCH_Y1 = 11.50   # アーチ前端 (幅25.0mm)
        ARCH_INNER_Z = 6.60  # アーチ内側頂点 (配線最高点60.4mm + 余裕5.6mm)
        ARCH_THICK = 0.40    # アーチ厚 (4.0mm -> 外側頂点70.0mm)

        val = adsk.core.ValueInput.createByReal
        p3d = adsk.core.Point3D.create
        NEW_BODY = adsk.fusion.FeatureOperations.NewBodyFeatureOperation
        JOIN = adsk.fusion.FeatureOperations.JoinFeatureOperation
        CUT = adsk.fusion.FeatureOperations.CutFeatureOperation

        # 1. 後ろスマホ固定タワー本体
        sk1 = sketches.add(comp.xYConstructionPlane)
        sk1.name = "01_Rear_Tower_Block"
        sk1.sketchCurves.sketchLines.addTwoPointRectangle(
            p3d(-W / 2.0, 0.0, 0.0), p3d(W / 2.0, D, 0.0)
        )
        ext1 = extrudes.addSimple(sk1.profiles.item(0), val(H), NEW_BODY)
        body = ext1.bodies.item(0)
        body.name = "PhoneMount_v2_4_TrussArch"

        # 外周縦4辺 R4.5mm フィレット
        vert_edges = adsk.core.ObjectCollection.create()
        for i in range(body.edges.count):
            e = body.edges.item(i)
            p0, p1 = e.startVertex.geometry, e.endVertex.geometry
            if abs(p0.x - p1.x) < 1e-4 and abs(p0.y - p1.y) < 1e-4 and abs(abs(p0.z - p1.z) - H) < 1e-3:
                vert_edges.add(e)
        if vert_edges.count > 0:
            f_in = fillets.createInput()
            f_in.addConstantRadiusEdgeSet(vert_edges, val(R_OUT), True)
            fillets.add(f_in)

        # 2. 内部くり抜き
        sk2 = sketches.add(comp.xYConstructionPlane)
        sk2.name = "02_Inner_Cavity"
        sk2.sketchCurves.sketchLines.addTwoPointRectangle(
            p3d(-W / 2.0 + WALL, WALL, 0.0), p3d(W / 2.0 - WALL, D - WALL, 0.0)
        )
        extrudes.addSimple(collect_all_profiles(sk2), val(H - CAP), CUT)

        # 3. 後部底の平らな足（Z=0..2.5mm, Y=46..60mm 前側ブリッジ床）
        sk3 = sketches.add(comp.xYConstructionPlane)
        sk3.name = "03_Rear_Flat_Foot_Z0_2p5"
        sk3.sketchCurves.sketchLines.addTwoPointRectangle(
            p3d(-W / 2.0 + WALL * 0.5, 4.60, 0.0), p3d(W / 2.0 - WALL * 0.5, D - WALL * 0.5, 0.0)
        )
        extrudes.addSimple(collect_all_profiles(sk3), val(FOOT_H), JOIN)

        # 4a. スマホ横向きスリット (Y=23.5..38.5, Z=35..112mm 左右貫通)
        span_x = W + 2.0
        sk4a = sketches.add(comp.yZConstructionPlane)
        sk4a.name = "04a_Phone_Slot_Z35_112"
        sk4a.sketchCurves.sketchLines.addTwoPointRectangle(
            sk4a.modelToSketchSpace(p3d(0.0, SLOT_Y0, SLOT_Z0)),
            sk4a.modelToSketchSpace(p3d(0.0, SLOT_Y1, SLOT_Z1)),
        )
        cut4a = extrudes.createInput(collect_all_profiles(sk4a), CUT)
        cut4a.setSymmetricExtent(val(span_x), True)
        extrudes.add(cut4a)

        # 4b. 後輪タイヤ・車軸逃げ (Y=10..48, Z=0..30mm 左右貫通)
        sk4b = sketches.add(comp.yZConstructionPlane)
        sk4b.name = "04b_Rear_Tire_Notch_Z0_30"
        sk4b.sketchCurves.sketchLines.addTwoPointRectangle(
            sk4b.modelToSketchSpace(p3d(0.0, AX_Y0, -0.2)),
            sk4b.modelToSketchSpace(p3d(0.0, AX_Y1, AX_H)),
        )
        cut4b = extrudes.createInput(collect_all_profiles(sk4b), CUT)
        cut4b.setSymmetricExtent(val(span_x), True)
        extrudes.add(cut4b)

        # 4c. スマホ受け棚 (Z=30..35mm, 厚5mmブリッジ)
        pl_sh_in = planes.createInput()
        pl_sh_in.setByOffset(comp.xYConstructionPlane, val(SLOT_Z0 - SHELF_T))
        pl_sh = planes.add(pl_sh_in)
        pl_sh.name = "Plane_Shelf_Z30"
        sk4c = sketches.add(pl_sh)
        sk4c.name = "04c_Phone_Shelf_Z30_35"
        z_sh = SLOT_Z0 - SHELF_T
        sk4c.sketchCurves.sketchLines.addTwoPointRectangle(
            sk4c.modelToSketchSpace(p3d(-W / 2.0 + WALL * 0.5, SLOT_Y0, z_sh)),
            sk4c.modelToSketchSpace(p3d(W / 2.0 - WALL * 0.5, SLOT_Y1, z_sh)),
        )
        extrudes.addSimple(collect_all_profiles(sk4c), val(SHELF_T), JOIN)

        # 5. 後面2つ穴突起逃げ (Y=0..3.5, 幅50mm × 高68mm)
        sk5 = sketches.add(comp.xYConstructionPlane)
        sk5.name = "05_Rear_Protrusion_Notch_50x68"
        sk5.sketchCurves.sketchLines.addTwoPointRectangle(
            p3d(-NOTCH_W / 2.0, -0.4, 0.0), p3d(NOTCH_W / 2.0, WALL + 0.5, 0.0)
        )
        extrudes.addSimple(collect_all_profiles(sk5), val(NOTCH_H), CUT)

        # 6. 天面拡張マウント穴 (4x M3 + 中央1/4")
        pl_top_in = planes.createInput()
        pl_top_in.setByOffset(comp.xYConstructionPlane, val(H - CAP - 0.2))
        pl_top = planes.add(pl_top_in)
        pl_top.name = "Plane_Top_Holes"
        sk6 = sketches.add(pl_top)
        sk6.name = "06_Top_Expansion_Holes"
        cy = D / 2.0
        z_tp = H - CAP - 0.2
        for dx, dy in [(-1.2, -1.2), (1.2, -1.2), (-1.2, 1.2), (1.2, 1.2)]:
            sk6.sketchCurves.sketchCircles.addByCenterRadius(
                sk6.modelToSketchSpace(p3d(dx, cy + dy, z_tp)), 0.17
            )
        sk6.sketchCurves.sketchCircles.addByCenterRadius(
            sk6.modelToSketchSpace(p3d(0.0, cy, z_tp)), 0.325
        )
        extrudes.addSimple(collect_all_profiles(sk6), val(CAP + 0.6), CUT)

        # 7. v2.4 左右リブ付き前足（ランナー: Z=28..34mm, Y=60..158mm）
        pl_run_in = planes.createInput()
        pl_run_in.setByOffset(comp.xYConstructionPlane, val(RUN_Z0))
        pl_run = planes.add(pl_run_in)
        pl_run.name = "Plane_Forward_Runners_Z28"
        sk7 = sketches.add(pl_run)
        sk7.name = "07_Forward_Runners_Y60_158"
        for sx in (-1.0, 1.0):
            x_out = sx * (W / 2.0)
            x_in = sx * (W / 2.0 - RUN_W)
            sk7.sketchCurves.sketchLines.addTwoPointRectangle(
                sk7.modelToSketchSpace(p3d(min(x_in, x_out), RUN_Y0, RUN_Z0)),
                sk7.modelToSketchSpace(p3d(max(x_in, x_out), RUN_Y1, RUN_Z0)),
            )
        extrudes.addSimple(collect_all_profiles(sk7), val(RUN_Z1 - RUN_Z0), JOIN)

        # 7b. 外側補強リブ（Z=34..40mm, 幅2.5mm -> 断面二次モーメント強化）
        pl_rib_in = planes.createInput()
        pl_rib_in.setByOffset(comp.xYConstructionPlane, val(RUN_Z1))
        pl_rib = planes.add(pl_rib_in)
        pl_rib.name = "Plane_Runner_Ribs_Z34"
        sk7b = sketches.add(pl_rib)
        sk7b.name = "07b_Runner_Stiffening_Ribs"
        for sx in (-1.0, 1.0):
            x_out = sx * (W / 2.0)
            x_in = sx * (W / 2.0 - RIB_W)
            sk7b.sketchCurves.sketchLines.addTwoPointRectangle(
                sk7b.modelToSketchSpace(p3d(min(x_in, x_out), RUN_Y0, RUN_Z1)),
                sk7b.modelToSketchSpace(p3d(max(x_in, x_out), RUN_Y1, RUN_Z1)),
            )
        extrudes.addSimple(collect_all_profiles(sk7b), val(RIB_Z1 - RUN_Z1), JOIN)

        # 8. v2.4 左右トラス筋交い（三角形ブレース）
        for sx, side_name in [(-1.0, "L"), (1.0, "R")]:
            pl_tr_in = planes.createInput()
            x_plane = sx * (W / 2.0)
            pl_tr_in.setByOffset(comp.yZConstructionPlane, val(x_plane))
            pl_tr = planes.add(pl_tr_in)
            pl_tr.name = f"Plane_Truss_{side_name}"
            sk8 = sketches.add(pl_tr)
            sk8.name = f"08_Truss_Brace_{side_name}"
            ln = sk8.sketchCurves.sketchLines
            pts_3d = [
                p3d(x_plane, 5.90, 9.20),
                p3d(x_plane, 6.30, 10.00),
                p3d(x_plane, 15.20, 3.40),
                p3d(x_plane, 14.10, 3.40),
            ]
            pts_2d = [sk8.modelToSketchSpace(p) for p in pts_3d]
            for i in range(4):
                ln.addByTwoPoints(pts_2d[i], pts_2d[(i + 1) % 4])
            # 内側方向へ6mm押し出し
            dist = -TRUSS_T if sx > 0 else TRUSS_T
            extrudes.addSimple(collect_all_profiles(sk8), val(dist), JOIN)

        # 9. v2.4 ESP32＆配線保護アーチ（Y=90..115mm, 内側頂点Z=66mm > 配線60.4mm）
        pl_ar_in = planes.createInput()
        pl_ar_in.setByOffset(comp.xZConstructionPlane, val(-ARCH_Y0))
        # Use direct offset along +Y: XZ plane normal is -Y in Fusion!
        pl_ar = planes.add(pl_ar_in)
        pl_ar.name = "Plane_ESP32_Arch_Y90"
        sk9 = sketches.add(pl_ar)
        sk9.name = "09_ESP32_Protective_Arch"
        # アーチを X=±34.0mm（ランナー外幅にツライチ）に揃える:
        # 中心 Z=36.0mm, 内半径 30.0mm (内側頂点 Z=66.0mm > 配線60.4mm), 外半径 34.0mm (外幅 68mm)
        z_center = 3.60
        r_in = 3.00                      # 30.0mm -> 内側頂点 Z=66.0mm
        r_out = W / 2.0                  # 34.0mm -> 外幅68mmツライチ / 外側頂点 Z=70.0mm
        ln9 = sk9.sketchCurves.sketchLines
        arcs9 = sk9.sketchCurves.sketchArcs
        pi_l = sk9.modelToSketchSpace(p3d(-r_in, ARCH_Y0, z_center))
        pi_r = sk9.modelToSketchSpace(p3d(r_in, ARCH_Y0, z_center))
        pi_t = sk9.modelToSketchSpace(p3d(0.0, ARCH_Y0, z_center + r_in))
        po_l = sk9.modelToSketchSpace(p3d(-r_out, ARCH_Y0, z_center))
        po_r = sk9.modelToSketchSpace(p3d(r_out, ARCH_Y0, z_center))
        po_t = sk9.modelToSketchSpace(p3d(0.0, ARCH_Y0, z_center + r_out))
        pb_il = sk9.modelToSketchSpace(p3d(-r_in, ARCH_Y0, RUN_Z1 - 0.1))
        pb_ol = sk9.modelToSketchSpace(p3d(-r_out, ARCH_Y0, RUN_Z1 - 0.1))
        pb_ir = sk9.modelToSketchSpace(p3d(r_in, ARCH_Y0, RUN_Z1 - 0.1))
        pb_or = sk9.modelToSketchSpace(p3d(r_out, ARCH_Y0, RUN_Z1 - 0.1))
        arcs9.addByThreePoints(pi_l, pi_t, pi_r)
        arcs9.addByThreePoints(po_l, po_t, po_r)
        ln9.addByTwoPoints(pi_l, pb_il)
        ln9.addByTwoPoints(pb_il, pb_ol)
        ln9.addByTwoPoints(pb_ol, po_l)
        ln9.addByTwoPoints(pi_r, pb_ir)
        ln9.addByTwoPoints(pb_ir, pb_or)
        ln9.addByTwoPoints(pb_or, po_r)
        # Check which direction +Y is in plane normal (XZ normal is -Y, so negative distance goes +Y)
        arch_ext = extrudes.createInput(collect_all_profiles(sk9), JOIN)
        arch_ext.setDistanceExtent(False, val(-(ARCH_Y1 - ARCH_Y0)))
        extrudes.add(arch_ext)

        # 10. 提出用 .f3d 自動保存
        saved_files = []
        out_dir = r"C:\phone-robot\hardware\phone_mount"
        log_path = os.path.join(out_dir, "fusion_autobuild_v2_4.log")
        if os.path.isdir(out_dir):
            exp_mgr = design.exportManager
            for fname in ["rc_phone_mount_v2_4.f3d", "AE86_スマホ固定治具_v2.4_松田晴史_2527084.f3d"]:
                try:
                    fpath = os.path.join(out_dir, fname)
                    f3d_opts = exp_mgr.createFusionArchiveExportOptions(fpath)
                    exp_mgr.execute(f3d_opts)
                    saved_files.append(fpath)
                except Exception as ex:
                    with open(log_path, "a", encoding="utf-8") as lf:
                        lf.write("F3D_EXPORT_WARN ({}): {}\n".format(fname, ex))
            with open(log_path, "a", encoding="utf-8") as lf:
                lf.write("BUILD_V2_4_SUCCESS saved={}\n".format(saved_files))

        app.activeViewport.fit()
        ui.messageBox(
            "AE86 スマホ固定治具 v2.4（トラス筋交い＋アーチ天井＋リブ付き前足）を生成しました！\n"
            + "\n".join(saved_files)
        )
    except:
        err = traceback.format_exc()
        try:
            with open(r"C:\phone-robot\hardware\phone_mount\fusion_autobuild_v2_4.log", "a", encoding="utf-8") as lf:
                lf.write("BUILD_V2_4_ERROR:\n" + err + "\n")
        except:
            pass
        if ui:
            ui.messageBox("エラーが発生しました:\n{}".format(err))
