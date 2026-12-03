import 'dart:ui';

import '../../widgets/app_color.dart';
import '../constants/warehouse_constants.dart';
import '../models/pose_2d.dart';

String formatRobotStateLabel(String raw) {
  switch (raw) {
    case 'DRIVING_TO_PALLET':
      return 'Đi lấy';
    case 'INSERTING_PALLET':
      return 'Đút càng';
    case 'BACKING_OFF':
      return 'Lùi lại';
    case 'WAITING_LIFT_UP':
      return 'Nâng hàng';
    case 'DRIVING_TO_GOAL':
      return 'Chở hàng';
    case 'WAITING_LIFT_DOWN':
      return 'Hạ hàng';
    case 'RETREATING_GOAL':
      return 'Rút càng';
    case 'DONE':
      return 'Xong';
    case 'FAILED':
      return 'Lỗi';
    case 'MANUAL':
      return 'Lái tay';
    default:
      return 'Rảnh';
  }
}

Color robotColorForHwId(int hwId) {
  final idx = (hwId - 1).clamp(0, WarehouseConstants.robotColors.length - 1);
  return WarehouseConstants.robotColors[idx];
}

String formatPoseLabel(Pose2D? pose) {
  if (pose == null) return 'Chưa thấy vị trí';
  final deg = (pose.theta * 57.2958).toStringAsFixed(0);
  return '(${pose.x.toStringAsFixed(0)}, ${pose.y.toStringAsFixed(0)}, $deg°)';
}

(String text, Color color) formatServerStatus({
  required bool connected,
  required String state,
  required String mode,
}) {
  if (!connected) {
    return ('CHƯA KẾT NỐI', AppColor.error);
  }
  return switch (state) {
    'ESTOP' => ('ĐÃ E-STOP', AppColor.error),
    'PAUSED' => ('TẠM DỪNG', AppColor.warning),
    'WAITING_APP' => ('CHỜ LỆNH APP', AppColor.warning),
    'COMPLETED' => ('HOÀN THÀNH', AppColor.success),
    _ => mode == 'sim'
        ? ('MÔ PHỎNG ($state)', AppColor.info)
        : (state, AppColor.primaryLight),
  };
}
