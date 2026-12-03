import 'pose_2d.dart';

class GoalModel {
  const GoalModel({
    required this.id,
    this.occupied = false,
    this.pose,
    this.dockPose,
  });

  final int id;
  final bool occupied;
  final Pose2D? pose;
  final Pose2D? dockPose;

  factory GoalModel.fromJson(Map<String, dynamic> json) {
    return GoalModel(
      id: (json['id'] as num?)?.toInt() ?? 0,
      occupied: json['occupied'] == true,
      pose: Pose2D.fromList(json['pose']),
      dockPose: Pose2D.fromList(json['dock_pose']),
    );
  }
}
