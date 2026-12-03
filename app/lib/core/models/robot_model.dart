import 'dart:ui';

import 'pose_2d.dart';

class RobotModel {
  const RobotModel({
    required this.hwId,
    this.fidId,
    this.state = 'IDLE',
    this.visible = false,
    this.busy = false,
    this.disabled = false,
    this.manual = false,
    this.pausedMarker = false,
    this.yieldCollision = false,
    this.reconnecting = false,
    this.pose,
    this.cmdV = 0.0,
    this.cmdW = 0.0,
    this.wpIdx = 0,
    this.totalWp = 0,
    this.assignedPallet,
    this.assignedGoal,
    this.rttMs,
    this.crossTrackMm,
    this.latencyMs,
    this.dockAttempts = 0,
    this.deadlockBackoffs = 0,
    this.yieldCount = 0,
    this.imuYaw,
    this.imuGz,
    this.path = const [],
  });

  final int hwId;
  final int? fidId;
  final String state;
  final bool visible;
  final bool busy;
  final bool disabled;
  final bool manual;
  final bool pausedMarker;
  final bool yieldCollision;
  final bool reconnecting;
  final Pose2D? pose;
  final double cmdV;
  final double cmdW;
  final int wpIdx;
  final int totalWp;
  final int? assignedPallet;
  final int? assignedGoal;
  final num? rttMs;
  final double? crossTrackMm;
  final double? latencyMs;
  final int dockAttempts;
  final int deadlockBackoffs;
  final int yieldCount;
  final num? imuYaw;
  final num? imuGz;
  final List<Offset> path;

  factory RobotModel.placeholder(int hwId) => RobotModel(hwId: hwId);

  factory RobotModel.fromJson(Map<String, dynamic> json) {
    final vw = json['cmd_vw'] as List?;
    final rawPath = json['path'] as List?;
    final parsedPath = <Offset>[];
    if (rawPath != null) {
      for (final wp in rawPath) {
        if (wp is List && wp.length >= 2 && wp[0] is num && wp[1] is num) {
          parsedPath.add(Offset((wp[0] as num).toDouble(), (wp[1] as num).toDouble()));
        }
      }
    }

    return RobotModel(
      hwId: (json['hw_id'] as num?)?.toInt() ?? 0,
      fidId: (json['fid_id'] as num?)?.toInt(),
      state: json['state']?.toString() ?? 'IDLE',
      visible: json['visible'] == true,
      busy: json['busy'] == true,
      disabled: json['disabled'] == true,
      manual: json['manual'] == true,
      pausedMarker: json['paused_marker'] == true,
      yieldCollision: json['yield_collision'] == true,
      reconnecting: json['reconnecting'] == true,
      pose: Pose2D.fromList(json['pose']),
      cmdV: (vw != null && vw.isNotEmpty && vw[0] is num) ? (vw[0] as num).toDouble() : 0.0,
      cmdW: (vw != null && vw.length >= 2 && vw[1] is num) ? (vw[1] as num).toDouble() : 0.0,
      wpIdx: (json['wp_idx'] as num?)?.toInt() ?? 0,
      totalWp: (json['total_wp'] as num?)?.toInt() ?? 0,
      assignedPallet: (json['assigned_pallet'] as num?)?.toInt(),
      assignedGoal: (json['assigned_goal'] as num?)?.toInt(),
      rttMs: json['rtt_ms'] as num?,
      crossTrackMm: (json['cross_track_mm'] as num?)?.toDouble(),
      latencyMs: (json['latency_ms'] as num?)?.toDouble(),
      dockAttempts: (json['dock_attempts'] as num?)?.toInt() ?? 0,
      deadlockBackoffs: (json['deadlock_backoffs'] as num?)?.toInt() ?? 0,
      yieldCount: (json['yield_count'] as num?)?.toInt() ?? 0,
      imuYaw: json['imu_yaw'] as num?,
      imuGz: json['imu_gz'] as num?,
      path: parsedPath,
    );
  }
}
