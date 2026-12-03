import 'package:flutter/material.dart';

import '../../../../widgets/app_color.dart';
import '../../../../widgets/app_section_card.dart';
import '../../../../widgets/app_typography.dart';

class ServoControlCard extends StatelessWidget {
  const ServoControlCard({
    super.key,
    required this.servoA,
    required this.servoB,
    required this.onTriggerAction,
    required this.onServoAChanged,
    required this.onServoBChanged,
  });

  final int servoA;
  final int servoB;
  final ValueChanged<int> onTriggerAction;
  final ValueChanged<int> onServoAChanged;
  final ValueChanged<int> onServoBChanged;

  @override
  Widget build(BuildContext context) {
    return AppSectionCard(
      padding: const EdgeInsets.all(18),
      borderRadius: 22,
      headerSpacing: 16,
      icon: Icons.tune,
      title: 'Cơ cấu servo',
      child: Column(
        children: [
          Row(
            children: [
              Expanded(
                child: FilledButton.icon(
                  onPressed: () => onTriggerAction(1),
                  style: FilledButton.styleFrom(
                    backgroundColor: AppColor.primaryLight,
                  ),
                  icon: const Icon(Icons.arrow_upward),
                  label: const Text('Nâng pallet'),
                ),
              ),
              const SizedBox(width: 10),
              Expanded(
                child: FilledButton.tonalIcon(
                  onPressed: () => onTriggerAction(2),
                  icon: const Icon(Icons.arrow_downward),
                  label: const Text('Hạ pallet'),
                ),
              ),
            ],
          ),
          const SizedBox(height: 10),
          _ServoSlider(
            label: 'Servo A',
            value: servoA,
            onChanged: onServoAChanged,
          ),
          _ServoSlider(
            label: 'Servo B',
            value: servoB,
            onChanged: onServoBChanged,
          ),
        ],
      ),
    );
  }
}

class _ServoSlider extends StatelessWidget {
  const _ServoSlider({
    required this.label,
    required this.value,
    required this.onChanged,
  });

  final String label;
  final int value;
  final ValueChanged<int> onChanged;

  @override
  Widget build(BuildContext context) {
    return Row(
      children: [
        SizedBox(
          width: 62,
          child: Text(label, style: AppTypography.bodySmall),
        ),
        Expanded(
          child: Slider(
            value: value.toDouble(),
            min: 0,
            max: 180,
            divisions: 180,
            label: '$value°',
            onChanged: (next) => onChanged(next.round()),
          ),
        ),
        Text('$value°', style: AppTypography.bodyBold),
      ],
    );
  }
}
