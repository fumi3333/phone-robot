# Autodesk Fusion (個人用無料版 / 商用版 共通) パラメトリック生成スクリプト v2
# AE86 (1/16) 用 スマホ固定治具（単一ソリッド・角丸R4.5・安定フット・前面コの字モーター抜き・車軸逃げ・天面M3&1/4穴）
# 単位: Fusion API 内部単位は cm (1.0 = 10mm)

import adsk.core
import adsk.fusion
import traceback


def add_rounded_rect(sketch, cx, cy, w, h, r):
    """スケッチ平面上に角丸長方形の閉じたプロファイル線分＋円弧を描く（フィレット不要で確実）"""
    lines = sketch.sketchCurves.sketchLines
    arcs = sketch.sketchCurves.sketchArcs
    x0, x1 = cx - w / 2.0, cx + w / 2.0
    y0, y1 = cy - h / 2.0, cy + h / 2.0
    r = min(r, w / 2.0 - 0.02, h / 2.0 - 0.02)

    p = adsk.core.Point3D.create
    # 4直線
    l_bot = lines.addByTwoPoints(p(x0 + r, y0, 0), p(x1 - r, y0, 0))
    l_rgt = lines.addByTwoPoints(p(x1, y0 + r, 0), p(x1, y1 - r, 0))
    l_top = lines.addByTwoPoints(p(x1 - r, y1, 0), p(x0 + r, y1, 0))
    l_lft = lines.addByTwoPoints(p(x0, y1 - r, 0), p(x0, y0 + r, 0))

    # 4円弧 (反時計回り)
    arcs.addByCenterStartSweep(p(x1 - r, y0 + r, 0), l_bot.endSketchPoint, 1.57079632679)
    arcs.addByCenterStartSweep(p(x1 - r, y1 - r, 0), l_rgt.endSketchPoint, 1.57079632679)
    arcs.addByCenterStartSweep(p(x0 + r, y1 - r, 0), l_top.endSketchPoint, 1.57079632679)
    arcs.addByCenterStartSweep(p(x0 + r, y0 + r, 0), l_lft.endSketchPoint, 1.57079632679)


def run(context):
    ui = None
    try:
        app = adsk.core.Application.get()
        ui = app.userInterface
        design = adsk.fusion.Design.cast(app.activeProduct)
        if not design:
            ui.messageBox("デザインワークスペースを開いてから実行してください。")
            return

        # 新規コンポーネントを作成して履歴を綺麗に分離
        occs = design.rootComponent.occurrences
        occ = occs.addNewComponent(adsk.core.Matrix3D.create())
        comp = occ.component
        comp.name = "AE86_Phone_Mount_v2"

        sketches = comp.sketches
        extrudes = comp.features.extrudeFeatures
        planes = comp.constructionPlanes

        # ===== パラメータ（cm単位: 1.0cm = 10mm） =====
        W = 6.80          # フード外幅 (68mm)
        D = 6.30          # フード前後奥行 (63mm: Y=0 後端, Y=6.30 前端)
        H = 11.20         # 全高 (112mm)
        WALL = 0.30       # 壁厚 (3.0mm)
        CAP = 0.40        # 天面厚 (4.0mm)
        R_OUT = 0.45      # 外周角丸 (4.5mm)
        R_IN = 0.15       # 内周角丸 (1.5mm)

        FOOT_EXT = 1.10   # 左右安定フット張り出し (片側11mm -> 全幅90mm)
        FOOT_H = 0.35     # 安定フット厚 (3.5mm)

        SLOT_Y0 = 2.35    # スマホ横スリット後端 (23.5mm)
        SLOT_Y1 = 3.85    # スマホ横スリット前端 (幅15.0mm)
        SLOT_Z1 = 10.60   # スマホ横スリット上端高さ (106.0mm)

        AX_Y1 = 4.50      # 車軸逃げ前端 (45.0mm)
        AX_H = 1.80       # 車軸逃げ高さ (18.0mm)

        MOT_W = 3.00      # 前面モーター抜き幅 (30.0mm -> 左右太足各19mm)
        MOT_H = 3.08      # 前面モーター抜き高さ (30.8mm)

        REAR_W = 5.36     # 後面下端バンパー逃げ幅 (53.6mm)
        REAR_H = 0.40     # 後面下端バンパー逃げ高さ (4.0mm)

        val = adsk.core.ValueInput.createByReal
        NEW_BODY = adsk.fusion.FeatureOperations.NewBodyFeatureOperation
        JOIN = adsk.fusion.FeatureOperations.JoinFeatureOperation
        CUT = adsk.fusion.FeatureOperations.CutFeatureOperation

        # 1. 外殻モノブロック本体 (XY平面 -> +Zへ押し出し)
        sk1 = sketches.add(comp.xYConstructionPlane)
        sk1.name = "01_Outer_Shell"
        add_rounded_rect(sk1, 0.0, D / 2.0, W, D, R_OUT)
        extrudes.addSimple(sk1.profiles.item(0), val(H), NEW_BODY)

        # 2. 左右安定フット (XY平面 -> +Zへ結合押し出し)
        sk2 = sketches.add(comp.xYConstructionPlane)
        sk2.name = "02_Stability_Feet"
        add_rounded_rect(sk2, 0.0, SLOT_Y0 / 2.0, W + 2.0 * FOOT_EXT, SLOT_Y0, 0.30)
        # 複数プロファイルに分かれる場合があるため全プロファイルを選択
        profs2 = adsk.core.ObjectCollection.create()
        for i in range(sk2.profiles.count):
            profs2.add(sk2.profiles.item(i))
        extrudes.addSimple(profs2, val(FOOT_H), JOIN)

        # 3. 内部くり抜き (XY平面 -> Z=H-CAP までカット)
        sk3 = sketches.add(comp.xYConstructionPlane)
        sk3.name = "03_Inner_Cavity"
        add_rounded_rect(sk3, 0.0, D / 2.0, W - 2.0 * WALL, D - 2.0 * WALL, R_IN)
        profs3 = adsk.core.ObjectCollection.create()
        for i in range(sk3.profiles.count):
            profs3.add(sk3.profiles.item(i))
        extrudes.addSimple(profs3, val(H - CAP), CUT)

        # 4. スマホ横通しスリット + 車軸逃げ (YZ平面: modelToSketchSpaceで3D座標を正確に投影)
        sk4 = sketches.add(comp.yZConstructionPlane)
        sk4.name = "04_Phone_Slot_and_Axle_Notch"
        p_slot_a = sk4.modelToSketchSpace(adsk.core.Point3D.create(0, SLOT_Y0, -0.2))
        p_slot_b = sk4.modelToSketchSpace(adsk.core.Point3D.create(0, SLOT_Y1, SLOT_Z1))
        sk4.sketchCurves.sketchLines.addTwoPointRectangle(p_slot_a, p_slot_b)

        p_ax_a = sk4.modelToSketchSpace(adsk.core.Point3D.create(0, SLOT_Y1 - 0.1, -0.2))
        p_ax_b = sk4.modelToSketchSpace(adsk.core.Point3D.create(0, AX_Y1, AX_H))
        sk4.sketchCurves.sketchLines.addTwoPointRectangle(p_ax_a, p_ax_b)

        profs4 = adsk.core.ObjectCollection.create()
        for i in range(sk4.profiles.count):
            profs4.add(sk4.profiles.item(i))
        cut4 = extrudes.createInput(profs4, CUT)
        cut4.setSymmetricExtent(val(W + 2.0 * FOOT_EXT + 1.0), True)
        extrudes.add(cut4)

        # 5. 前面モーター抜き (XY底面から +Zへ MOT_H だけ押し出しカット -> 法線ミスが起きず100%確実)
        sk5 = sketches.add(comp.xYConstructionPlane)
        sk5.name = "05_Front_Motor_Cutout"
        sk5.sketchCurves.sketchLines.addTwoPointRectangle(
            adsk.core.Point3D.create(-MOT_W / 2.0, D - WALL - 0.3, 0),
            adsk.core.Point3D.create(MOT_W / 2.0, D + 0.3, 0),
        )
        profs5 = adsk.core.ObjectCollection.create()
        for i in range(sk5.profiles.count):
            profs5.add(sk5.profiles.item(i))
        extrudes.addSimple(profs5, val(MOT_H), CUT)

        # 6. 後面下端バンパー逃げ (XY底面から +Zへ REAR_H だけ押し出しカット)
        sk6 = sketches.add(comp.xYConstructionPlane)
        sk6.name = "06_Rear_Bumper_Relief"
        sk6.sketchCurves.sketchLines.addTwoPointRectangle(
            adsk.core.Point3D.create(-REAR_W / 2.0, -0.3, 0),
            adsk.core.Point3D.create(REAR_W / 2.0, WALL + 0.3, 0),
        )
        profs6 = adsk.core.ObjectCollection.create()
        for i in range(sk6.profiles.count):
            profs6.add(sk6.profiles.item(i))
        extrudes.addSimple(profs6, val(REAR_H), CUT)

        # 7. 天面拡張マウント穴 (4x M3 [φ3.4mm] + 中央 1/4" [φ6.5mm] 貫通穴)
        pl_top_in = planes.createInput()
        pl_top_in.setByOffset(comp.xYConstructionPlane, val(H + 0.1))
        top_plane = planes.add(pl_top_in)
        top_plane.name = "Top_Cap_Holes_Plane"

        sk7 = sketches.add(top_plane)
        sk7.name = "07_Top_Expansion_Holes"
        circles = sk7.sketchCurves.sketchCircles
        cy = D / 2.0
        for dx, dy in [(-1.2, -1.2), (1.2, -1.2), (-1.2, 1.2), (1.2, 1.2)]:
            c_pt = sk7.modelToSketchSpace(adsk.core.Point3D.create(dx, cy + dy, H + 0.1))
            circles.addByCenterRadius(c_pt, 0.17)  # φ3.4mm
        c_mid = sk7.modelToSketchSpace(adsk.core.Point3D.create(0.0, cy, H + 0.1))
        circles.addByCenterRadius(c_mid, 0.325)    # φ6.5mm

        profs7 = adsk.core.ObjectCollection.create()
        for i in range(sk7.profiles.count):
            profs7.add(sk7.profiles.item(i))
        cut7 = extrudes.createInput(profs7, CUT)
        cut7.setSymmetricExtent(val(CAP + 0.5), True)
        extrudes.add(cut7)

        app.activeViewport.fit()
        ui.messageBox(
            "AE86 スマホ固定治具 v2（単一ソリッド完全版）を生成しました！\n"
            "・角丸外殻 / 安定フット / 前面コの字モーター抜き / 車軸逃げ / 後面バンパー逃げ / 天面M3&1/4穴 すべて反映済み"
        )
    except:
        if ui:
            ui.messageBox("エラーが発生しました:\n{}".format(traceback.format_exc()))
