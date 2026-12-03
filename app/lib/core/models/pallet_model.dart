import 'pose_2d.dart';

class PalletModel {
  const PalletModel({
    required this.id,
    this.state = 'PENDING',
    this.pose,
    this.dockPose,
  });

  final int id;
  final String state;
  final Pose2D? pose;
  final Pose2D? dockPose;

  bool get isAvailable => state == 'PENDING' || state == 'FAILED';

  factory PalletModel.fromJson(Map<String, dynamic> json) {
    return PalletModel(
      id: (json['id'] as num?)?.toInt() ?? 0,
      state: json['state']?.toString() ?? 'PENDING',
      pose: Pose2D.fromList(json['pose']),
      dockPose: Pose2D.fromList(json['dock_pose']),
    );
  }
}
