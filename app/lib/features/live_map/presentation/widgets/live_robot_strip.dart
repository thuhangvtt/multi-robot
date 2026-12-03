import 'package:flutter/material.dart';

import '../../../../core/models/robot_model.dart';
import '../../../../core/utils/robot_formatters.dart';
import '../../../../widgets/app_color.dart';
import '../../../../widgets/app_typography.dart';

class LiveRobotStrip extends StatelessWidget {
  const LiveRobotStrip({super.key, required this.robots});

  final List<RobotModel> robots;

  @override
  Widget build(BuildContext context) {
    return Wrap(
      spacing: 10,
      runSpacing: 10,
      children: robots.map((r) {
        final color = robotColorForHwId(r.hwId);
        final alertBorder = r.pausedMarker || r.reconnecting;
        return Container(
          width: 170,
          padding: const EdgeInsets.all(12),
          decoration: BoxDecoration(
            color: AppColor.bgCard,
            borderRadius: BorderRadius.circular(14),
            border: Border.all(
              color: alertBorder
                  ? AppColor.error
                  : (r.visible
                      ? color.withValues(alpha: 0.45)
                      : AppColor.borderDefault),
            ),
          ),
          child: Column(
            crossAxisAlignment: CrossAxisAlignment.start,
            children: [
              Row(
                children: [
                  CircleAvatar(
                    radius: 5,
                    backgroundColor: r.visible ? color : AppColor.textHint,
                  ),
                  const SizedBox(width: 6),
                  Text(
                    'R${r.hwId} (ID ${r.fidId ?? '--'})',
                    style: AppTypography.bodySmallBold,
                  ),
                  const Spacer(),
                  Text('${r.rttMs ?? '--'}ms', style: AppTypography.tinySub),
                ],
              ),
              const SizedBox(height: 4),
              Text(
                formatRobotStateLabel(r.state),
                style: AppTypography.captionBold.copyWith(color: color),
              ),
              Text(
                'V=${r.cmdV.toStringAsFixed(0)} W=${r.cmdW.toStringAsFixed(0)}'
                '${r.totalWp > 0 ? ' • WP ${r.wpIdx}/${r.totalWp}' : ''}',
                style: AppTypography.tinySub,
              ),
              if (r.assignedPallet != null)
                Text(
                  'Đơn: P${r.assignedPallet} → ${r.assignedGoal != null ? 'G${r.assignedGoal}' : '?'}',
                  style: AppTypography.tinyBold,
                ),
              if (r.pausedMarker || r.yieldCollision || r.reconnecting)
                Text(
                  r.pausedMarker
                      ? 'Mất marker'
                      : (r.reconnecting ? 'Nối Wi-Fi' : 'Nhường đường'),
                  style: AppTypography.tinyBold.copyWith(
                    color: alertBorder
                        ? AppColor.errorDark
                        : AppColor.accentOrange,
                  ),
                ),
            ],
          ),
        );
      }).toList(),
    );
  }
}
