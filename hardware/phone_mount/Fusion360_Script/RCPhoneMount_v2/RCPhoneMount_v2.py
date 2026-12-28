# Autodesk Fusion (学生無料版 / 個人用無料版 共通) パラメトリック生成スクリプト v2.1
# AE86 (1/16) 用 スマホ固定治具（タイムライン履歴付き・単一ソリッド・角丸フィレット・天面M3&1/4貫通穴・.f3d自動保存）
# 単位: Fusion API 内部単位は cm (1.0 = 10mm)

import os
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
        design = adsk.fusion.Design.cast(app.activeProduct)
        if not design:
            ui.messageBox("デザインワークスペースを開いてから実行してください。")
            return

        # タイムライン履歴を有効化（パラメトリックデザインモード）
        design.designType = adsk.fusion.DesignTypes.ParametricDesignType

        # 新規 Fusion の「パーツ デザイン」ドキュメントにも対応するため rootComponent に直接作成
        comp = design.rootComponent
        try:
            comp.name = "AE86_Phone_Mount_v2"
        except:
            pass

        sketches = comp.sketches
        extrudes = comp.features.extrudeFeatures
        fillets = comp.features.filletFeatures
        chamfers = comp.features.chamferFeatures
        planes = comp.constructionPlanes

        # ===== パラメータ（cm単位: 1.0cm = 10mm） =====
        W = 6.80          # フード外幅 (68.0mm)
        D = 6.30          # フード前後奥行 (63.0mm: Y=0 後端, Y=6.30 前端)
        H = 11.20         # 全高 (112.0mm)
        WALL = 0.30       # 壁厚 (3.0mm)
        CAP = 0.40        # 天面厚 (4.0mm)
        R_OUT = 0.45      # 外周縦エッジのフィレット半径 (4.5mm)

        FOOT_EXT = 1.10   # 左右安定フット張り出し (片側11.0mm -> 全幅90.0mm)
        FOOT_H = 0.35     # 安定フット厚 (3.5mm)

        SLOT_Y0 = 2.35    # スマホ横スリット後端 (23.5mm)
        SLOT_Y1 = 3.85    # スマホ横スリット前端 (幅15.0mm)
        SLOT_Z1 = 10.60   # スマホ横スリット上端高さ (106.0mm)

        AX_Y1 = 4.50      # 車軸逃げ前端 (45.0mm)
        AX_H = 1.80       # 車軸逃げ高さ (18.0mm)

        MOT_W = 3.00      # 前面モーター抜き幅 (30.0mm -> 左右太足各19.0mm)
        MOT_H = 3.08      # 前面モーター抜き高さ (30.8mm)

        REAR_W = 5.36     # 後面下端バンパー逃げ幅 (53.6mm)
        REAR_H = 0.40     # 後面下端バンパー逃げ高さ (4.0mm)

        val = adsk.core.ValueInput.createByReal
        p3d = adsk.core.Point3D.create
        NEW_BODY = adsk.fusion.FeatureOperations.NewBodyFeatureOperation
        JOIN = adsk.fusion.FeatureOperations.JoinFeatureOperation
        CUT = adsk.fusion.FeatureOperations.CutFeatureOperation

        # 1. 外殻モノブロック本体 (XY平面 -> +Zへ押し出し)
        sk1 = sketches.add(comp.xYConstructionPlane)
        sk1.name = "01_Outer_Block"
        sk1.sketchCurves.sketchLines.addTwoPointRectangle(
            p3d(-W / 2.0, 0.0, 0.0),
            p3d(W / 2.0, D, 0.0),
        )
        ext1 = extrudes.addSimple(sk1.profiles.item(0), val(H), NEW_BODY)
        body = ext1.bodies.item(0)
        body.name = "PhoneMount_Unibody"

        # 外周の縦4辺に R4.5mm フィレットを付与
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

        # 2. 左右安定フット (XY平面 -> +Zへ結合押し出し)
        sk2 = sketches.add(comp.xYConstructionPlane)
        sk2.name = "02_Stability_Feet"
        sk2.sketchCurves.sketchLines.addTwoPointRectangle(
            p3d(-(W / 2.0 + FOOT_EXT), 0.0, 0.0),
            p3d(W / 2.0 + FOOT_EXT, SLOT_Y0, 0.0),
        )
        extrudes.addSimple(collect_all_profiles(sk2), val(FOOT_H), JOIN)

        # 3. 内部くり抜き (XY平面 -> Z = H - CAP までカット)
        sk3 = sketches.add(comp.xYConstructionPlane)
        sk3.name = "03_Inner_Cavity"
        sk3.sketchCurves.sketchLines.addTwoPointRectangle(
            p3d(-W / 2.0 + WALL, WALL, 0.0),
            p3d(W / 2.0 - WALL, D - WALL, 0.0),
        )
        extrudes.addSimple(collect_all_profiles(sk3), val(H - CAP), CUT)

        # 4a. スマホ横通しスリット (YZ平面から左右対称に完全貫通カット)
        full_span = (W + 2.0 * FOOT_EXT + 2.0) * 2.0
        sk4a = sketches.add(comp.yZConstructionPlane)
        sk4a.name = "04a_Phone_Slot"
        pa0 = sk4a.modelToSketchSpace(p3d(0.0, SLOT_Y0, -0.2))
        pa1 = sk4a.modelToSketchSpace(p3d(0.0, SLOT_Y1, SLOT_Z1))
        sk4a.sketchCurves.sketchLines.addTwoPointRectangle(pa0, pa1)
        cut4a = extrudes.createInput(collect_all_profiles(sk4a), CUT)
        cut4a.setSymmetricExtent(val(full_span), True)
        extrudes.add(cut4a)

        # 4b. 車軸を通す逃げ穴 (独立スケッチで確実にプロファイル生成)
        sk4b = sketches.add(comp.yZConstructionPlane)
        sk4b.name = "04b_Axle_Notch"
        pb0 = sk4b.modelToSketchSpace(p3d(0.0, SLOT_Y0, -0.2))
        pb1 = sk4b.modelToSketchSpace(p3d(0.0, AX_Y1, AX_H))
        sk4b.sketchCurves.sketchLines.addTwoPointRectangle(pb0, pb1)
        cut4b = extrudes.createInput(collect_all_profiles(sk4b), CUT)
        cut4b.setSymmetricExtent(val(full_span), True)
        extrudes.add(cut4b)

        # 5. 前面モーター抜き (XY底面から +Z へ MOT_H 押し出しカット: 太足のコの字)
        sk5 = sketches.add(comp.xYConstructionPlane)
        sk5.name = "05_Front_Motor_Cutout"
        sk5.sketchCurves.sketchLines.addTwoPointRectangle(
            p3d(-MOT_W / 2.0, D - WALL - 0.4, 0.0),
            p3d(MOT_W / 2.0, D + 0.4, 0.0),
        )
        extrudes.addSimple(collect_all_profiles(sk5), val(MOT_H), CUT)

        # 6. 後面下端バンパー逃げ (XY底面から +Z へ REAR_H 押し出しカット)
        sk6 = sketches.add(comp.xYConstructionPlane)
        sk6.name = "06_Rear_Bumper_Relief"
        sk6.sketchCurves.sketchLines.addTwoPointRectangle(
            p3d(-REAR_W / 2.0, -0.4, 0.0),
            p3d(REAR_W / 2.0, WALL + 0.4, 0.0),
        )
        extrudes.addSimple(collect_all_profiles(sk6), val(REAR_H), CUT)

        # 7. 天面拡張マウント穴 (Z = H - CAP - 0.2 のオフセットXY平面から +Z へ確実に貫通カット)
        pl_in = planes.createInput()
        pl_in.setByOffset(comp.xYConstructionPlane, val(H - CAP - 0.2))
        hole_plane = planes.add(pl_in)
        hole_plane.name = "Top_Holes_Plane"

        sk7 = sketches.add(hole_plane)
        sk7.name = "07_Top_Expansion_Holes"
        circles = sk7.sketchCurves.sketchCircles
        cy = D / 2.0
        z_pl = H - CAP - 0.2
        for dx, dy in [(-1.2, -1.2), (1.2, -1.2), (-1.2, 1.2), (1.2, 1.2)]:
            pt = sk7.modelToSketchSpace(p3d(dx, cy + dy, z_pl))
            circles.addByCenterRadius(pt, 0.17)   # φ3.4mm (M3通し穴)
        pt_mid = sk7.modelToSketchSpace(p3d(0.0, cy, z_pl))
        circles.addByCenterRadius(pt_mid, 0.325)  # φ6.5mm (1/4インチ三脚ネジ通し穴)
        extrudes.addSimple(collect_all_profiles(sk7), val(CAP + 0.6), CUT)

        # 8. 天面外周の軽い面取り (0.9mm)
        top_edges = adsk.core.ObjectCollection.create()
        for i in range(body.faces.count):
            f = body.faces.item(i)
            bb = f.boundingBox
            if abs(bb.minPoint.z - H) < 1e-3 and abs(bb.maxPoint.z - H) < 1e-3:
                for j in range(f.loops.count):
                    lp = f.loops.item(j)
                    if lp.isOuter:
                        for k in range(lp.edges.count):
                            top_edges.add(lp.edges.item(k))
        if top_edges.count > 0:
            try:
                ch_in = chamfers.createInput2()
                ch_in.chamferEdgeSets.addEqualDistanceChamferEdgeSet(top_edges, val(0.09), True)
                chamfers.add(ch_in)
            except:
                pass

        # 9. 提出用 .f3d ネイティブファイル（設計履歴つき）を自動書き出し
        saved_files = []
        out_dir = r"C:\phone-robot\hardware\phone_mount"
        log_path = os.path.join(out_dir, "fusion_autobuild.log")
        if os.path.isdir(out_dir):
            exp_mgr = design.exportManager
            for fname in ["rc_phone_mount_v2.f3d", "AE86_スマホ固定治具_松田晴史_2527084.f3d"]:
                try:
                    fpath = os.path.join(out_dir, fname)
                    f3d_opts = exp_mgr.createFusionArchiveExportOptions(fpath)
                    exp_mgr.execute(f3d_opts)
                    saved_files.append(fpath)
                except Exception as ex:
                    with open(log_path, "a", encoding="utf-8") as lf:
                        lf.write("F3D_EXPORT_WARN ({}): {}\n".format(fname, ex))
            with open(log_path, "a", encoding="utf-8") as lf:
                lf.write("BUILD_SUCCESS saved={}\n".format(saved_files))

        app.activeViewport.fit()
        saved_msg = ("\n自動保存完了:\n" + "\n".join(saved_files)) if saved_files else "\n(ファイル -> エクスポート から .f3d 形式で保存できます)"
        ui.messageBox(
            "AE86 スマホ固定治具 v2（先生提出用・Fusion タイムライン履歴付き）を生成しました！"
            + saved_msg
        )
    except:
        if ui:
            ui.messageBox("エラーが発生しました:\n{}".format(traceback.format_exc()))
