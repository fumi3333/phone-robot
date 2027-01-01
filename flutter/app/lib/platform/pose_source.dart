import 'dart:async';

import 'package:flutter/services.dart';
import 'package:phone_robot_core/phone_robot_core.dart';

/// 自己位置の出所（SPEC §5.1 の差し替え点）。
///
/// 実機では ARCore Motion Tracking のカメラポーズを使う。ARCore の
/// 座標系（右手系・y 上・カメラ後方 +z）は SPEC §1 の座標系と異なる
/// ため、ネイティブ側で一度だけ変換し、Dart 側はすべて SPEC §1 の
/// 座標で統一する。変換はセッション開始時の初期位置・初期方位で固定
/// する（ネイティブ側 ArCoreManager の契約）。
///
/// 注意: ARCore の自己位置にもドリフトがある（走行距離の 1〜5% が目安）。
/// 将来の対策（ToF 実測による位置補正、ループクロージャ）は Pose に
/// 補正量を差し込む形で拡張する想定（SPEC §5.1）。
abstract class PoseSource {
  Future<void> start();
  Stream<Pose> get poses;

  /// ARCore のトラッキング状態。値はネイティブ側の文字列そのまま:
  /// 'TRACKING' / 'PAUSED' / 'STOPPED' / 'UNSUPPORTED' / 'ERROR'。
  Stream<String> get trackingStates;

  /// カメラ映像を表示するための Android SurfaceTexture ID。未対応時は null。
  Future<int?> getCameraTextureId();

  /// ARCore の MP4 同時録画を開始し、保存予定パスを返す。未対応時は null。
  Future<String?> startMp4Recording(String runId);

  /// ARCore の MP4 同時録画を停止し、保存済みファイルパスを返す。未録画時は null。
  Future<String?> stopMp4Recording();

  Future<void> stop();
}

/// プラットフォームチャネル経由の ARCore 実装。
///
/// ネイティブ側（Android / ArCoreManager.kt）が SPEC §1 の座標系へ
/// 変換済みの {x, y, heading} を EventChannel で送る契約。
class MethodChannelPoseSource implements PoseSource {
  static const MethodChannel _method = MethodChannel('phone_robot/arcore');
  static const EventChannel _poseEvents = EventChannel(
    'phone_robot/arcore/pose',
  );
  static const EventChannel _trackingEvents = EventChannel(
    'phone_robot/arcore/tracking',
  );

  Stream<Pose>? _poseStream;
  Stream<String>? _trackingStream;

  @override
  Future<void> start() => _method.invokeMethod<void>('startPoseTracking');

  @override
  Stream<Pose> get poses {
    return _poseStream ??= _poseEvents.receiveBroadcastStream().map((
      dynamic e,
    ) {
      final m = e as Map<dynamic, dynamic>;
      return Pose(
        (m['x'] as num).toDouble(),
        (m['y'] as num).toDouble(),
        (m['heading'] as num).toDouble(),
      );
    });
  }

  @override
  Stream<String> get trackingStates {
    return _trackingStream ??= _trackingEvents.receiveBroadcastStream().map(
      (dynamic e) => e.toString(),
    );
  }

  @override
  Future<int?> getCameraTextureId() async {
    try {
      final id = await _method.invokeMethod<int>('getCameraTextureId');
      if (id == null || id < 0) return null;
      return id;
    } on MissingPluginException {
      return null;
    } catch (_) {
      return null;
    }
  }

  @override
  Future<String?> startMp4Recording(String runId) async {
    try {
      return await _method.invokeMethod<String>('startMp4Recording', {
        'runId': runId,
      });
    } on MissingPluginException {
      return null;
    } catch (_) {
      return null;
    }
  }

  @override
  Future<String?> stopMp4Recording() async {
    try {
      return await _method.invokeMethod<String>('stopMp4Recording');
    } on MissingPluginException {
      return null;
    } catch (_) {
      return null;
    }
  }

  /// ARCore 省電力モード切替 ('active' / 'idle')。
  Future<void> setPowerMode(String mode) async {
    try {
      await _method.invokeMethod<void>('setPowerMode', {'mode': mode});
    } on MissingPluginException {
      // テスト・未対応環境では無視
    } catch (_) {
      // 無視
    }
  }

  @override
  Future<void> stop() => _method.invokeMethod<void>('stopPoseTracking');
}
