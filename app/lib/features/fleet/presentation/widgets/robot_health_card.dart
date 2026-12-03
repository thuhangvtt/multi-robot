import 'package:flutter/material.dart';

import '../../../../core/models/robot_model.dart';
import '../../../../core/utils/robot_formatters.dart';
import '../../../../widgets/app_color.dart';
import '../../../../widgets/app_section_card.dart';
import '../../../../widgets/app_typography.dart';
import '../../../../widgets/status_pill.dart';

class RobotHealthCard extends StatelessWidget {
  const RobotHealthCard({
    super.key,
    required this.robot,
    required this.connected,
    required this.onToggleDisabled,
  });

  final RobotModel robot;
  final bool connected;
  final ValueChanged<bool> onToggleDisabled;

  @override
  Widget build(BuildContext context) {
    final hasAlertChips = robot.disabled ||
        robot.manual ||
        robot.pausedMarker ||
        robot.yieldCollision ||
        robot.reconnecting;

    return AppSectionCard(
      margin: const EdgeInsets.only(bottom: 12),
      borderRadius: 18,
      child: Column(
        crossAxisAlignment: CrossAxisAlignment.start,
        children: [
          Row(
            children: [
              CircleAvatar(
                radius: 16,
                backgroundColor:
                    robot.visible ? AppColor.primarySurface : AppColor.bgField,
                child: Text(
                  'R${robot.hwId}',
                  style: AppTypography.captionBoldPrimary,
                ),
              ),
              const SizedBox(width: 10),
              Expanded(
                child: Column(
                  crossAxisAlignment: CrossAxisAlignment.start,
                  children: [
                    Text(
                      'Robot R${robot.hwId} (ArUco ${robot.fidId ?? '--'})',
                      style: AppTypography.bodyBold,
                    ),
                    Text(
                      '${formatRobotStateLabel(robot.state)} • RTT ${robot.rttMs ?? '--'} ms • Yaw ${robot.imuYaw ?? '--'}°',
                      style: AppTypography.captionSub,
                    ),
                    Text(
                      'Pose ${formatPoseLabel(robot.pose)} • V=${robot.cmdV.toStringAsFixed(0)} W=${robot.cmdW.toStringAsFixed(0)} • Gz ${robot.imuGz ?? '--'}°/s',
                      style: AppTypography.tinySub,
                    ),
                    if (robot.busy || robot.assignedPallet != null)
                      Text(
                        'Nhiệm vụ: P${robot.assignedPallet ?? '?'} → G${robot.assignedGoal ?? '?'} • WP ${robot.wpIdx}/${robot.totalWp}',
                        style: AppTypography.tinyBold.copyWith(
                          color: AppColor.primaryDark,
                        ),
                      ),
                  ],
                ),
              ),
              Switch.adaptive(
                value: !robot.disabled,
                activeTrackColor: AppColor.primaryLight,
                onChanged: connected ? (active) => onToggleDisabled(!active) : null,
              ),
            ],
          ),
          if (hasAlertChips) ...[
            const SizedBox(height: 8),
            Wrap(
              spacing: 6,
              runSpacing: 6,
              children: [
                if (robot.disabled)
                  const StatusPill(
                    compact: true,
                    label: 'Bảo trì (không giao việc)',
                    backgroundColor: AppColor.warningSurface,
                    foregroundColor: AppColor.textPrimary,
                  ),
                if (robot.manual)
                  const StatusPill(
                    compact: true,
                    label: 'Đang lái tay',
                    backgroundColor: AppColor.infoSurface,
                    foregroundColor: AppColor.infoDark,
                  ),
                if (robot.pausedMarker)
                  const StatusPill(
                    compact: true,
                    label: 'Tạm dừng: Mất marker',
                    backgroundColor: AppColor.errorSurface,
                    foregroundColor: AppColor.errorDark,
                  ),
                if (robot.yieldCollision)
                  const StatusPill(
                    compact: true,
                    label: 'Đang nhường đường xe khác',
                    backgroundColor: AppColor.warningSurface,
                    foregroundColor: AppColor.textPrimary,
                  ),
                if (robot.reconnecting)
                  const StatusPill(
                    compact: true,
                    label: 'Đang nối lại Wi-Fi',
                    backgroundColor: AppColor.errorSurface,
                    foregroundColor: AppColor.errorDark,
                  ),
              ],
            ),
          ],
        ],
      ),
    );
  }
}
