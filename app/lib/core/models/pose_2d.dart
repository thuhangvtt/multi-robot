import 'dart:ui';

class Pose2D {
  const Pose2D({
    required this.x,
    required this.y,
    this.theta = 0.0,
  });

  final double x;
  final double y;
  final double theta;

  Offset get offset => Offset(x, y);

  static Pose2D? fromList(dynamic raw) {
    if (raw is! List || raw.length < 2) return null;
    final xVal = raw[0];
    final yVal = raw[1];
    if (xVal is! num || yVal is! num) return null;
    final thetaVal = raw.length >= 3 && raw[2] is num ? (raw[2] as num).toDouble() : 0.0;
    return Pose2D(
      x: xVal.toDouble(),
      y: yVal.toDouble(),
      theta: thetaVal,
    );
  }
}
