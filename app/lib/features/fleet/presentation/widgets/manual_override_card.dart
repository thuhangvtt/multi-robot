import 'package:flutter/material.dart';

import '../../../../core/constants/warehouse_constants.dart';
import '../../../../widgets/app_color.dart';
import '../../../../widgets/app_section_card.dart';
import '../../../../widgets/app_typography.dart';
import '../../../../widgets/direction_pad.dart';

class ManualOverrideCard extends StatelessWidget {
  const ManualOverrideCard({
    super.key,
    required this.connected,
    required this.selectedHwId,
    required this.isManual,
    required this.speed,
    required this.turn,
    required this.onSelectRobot,
    required this.onToggleManual,
    required this.onDriveHold,
    required this.onReleaseDrive,
    required this.onStop,
    required this.onSpeedChanged,
    required this.onTurnChanged,
    required this.onLiftAction,
    required this.onOpenDirectEsp,
  });

  final bool connected;
  final int selectedHwId;
  final bool isManual;
  final double speed;
  final double turn;
  final ValueChanged<int> onSelectRobot;
  final ValueChanged<bool> onToggleManual;
  final void Function(double v, double w) onDriveHold;
  final VoidCallback onReleaseDrive;
  final VoidCallback onStop;
  final ValueChanged<double> onSpeedChanged;
  final ValueChanged<double> onTurnChanged;
  final ValueChanged<int> onLiftAction;
  final VoidCallback onOpenDirectEsp;

  @override
  Widget build(BuildContext context) {
    return AppSectionCard(
      icon: Icons.gamepad_outlined,
      title: 'Điều khiển tay (Qua Server)',
      headerSpacing: 8,
      trailing: TextButton.icon(
        onPressed: onOpenDirectEsp,
        icon: const Icon(Icons.wifi_tethering, size: 16),
        label: const Text('ESP32 trực tiếp'),
      ),
      child: Column(
        crossAxisAlignment: CrossAxisAlignment.start,
        children: [
          Wrap(
            spacing: 8,
            runSpacing: 8,
            crossAxisAlignment: WrapCrossAlignment.center,
            children: [
              const Text('Chọn xe:', style: AppTypography.bodySmallBold),
              for (final choice in WarehouseConstants.fleetRobotChoices)
                ChoiceChip(
                  label: Text(choice.$2),
                  selected: selectedHwId == choice.$1,
                  onSelected: (_) => onSelectRobot(choice.$1),
                ),
              FilterChip(
                label: Text(isManual ? 'Manual ON' : 'Auto'),
                selected: isManual,
                onSelected: connected ? onToggleManual : null,
              ),
            ],
          ),
          const SizedBox(height: 12),
          DirectionPad(
            enabled: connected,
            buttonWidth: 78,
            buttonHeight: 60,
            iconSize: 24,
            horizontalGap: 10,
            borderRadius: 14,
            onForwardDown: () => onDriveHold(speed, 0),
            onBackwardDown: () => onDriveHold(-speed, 0),
            onLeftDown: () => onDriveHold(0, turn),
            onRightDown: () => onDriveHold(0, -turn),
            onRelease: onReleaseDrive,
            onStop: onStop,
          ),
          const SizedBox(height: 12),
          Row(
            children: [
              const Text('V thẳng', style: AppTypography.captionBold),
              Expanded(
                child: Slider(
                  value: speed,
                  min: 35,
                  max: 140,
                  divisions: 21,
                  label: '${speed.round()} mm/s',
                  onChanged: onSpeedChanged,
                ),
              ),
              Text('${speed.round()} mm/s', style: AppTypography.captionBold),
            ],
          ),
          Row(
            children: [
              const Text('W xoay', style: AppTypography.captionBold),
              Expanded(
                child: Slider(
                  value: turn,
                  min: 20,
                  max: 100,
                  divisions: 16,
                  label: '${turn.round()} °/s',
                  onChanged: onTurnChanged,
                ),
              ),
              Text('${turn.round()} °/s', style: AppTypography.captionBold),
            ],
          ),
          Row(
            children: [
              Expanded(
                child: FilledButton.icon(
                  onPressed: connected ? () => onLiftAction(1) : null,
                  style: FilledButton.styleFrom(
                    backgroundColor: AppColor.primaryLight,
                  ),
                  icon: const Icon(Icons.arrow_upward),
                  label: const Text('Nâng pallet (1.5s)'),
                ),
              ),
              const SizedBox(width: 10),
              Expanded(
                child: FilledButton.tonalIcon(
                  onPressed: connected ? () => onLiftAction(2) : null,
                  icon: const Icon(Icons.arrow_downward),
                  label: const Text('Hạ pallet (1.5s)'),
                ),
              ),
            ],
          ),
        ],
      ),
    );
  }
}
