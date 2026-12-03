import 'package:flutter/material.dart';

import '../../../../widgets/app_color.dart';
import '../../../../widgets/app_section_card.dart';
import '../../../../widgets/app_typography.dart';

class OrderDispatchCard extends StatelessWidget {
  const OrderDispatchCard({
    super.key,
    required this.connected,
    required this.autoDispatch,
    required this.availablePallets,
    required this.freeGoals,
    required this.chosenPallet,
    required this.chosenGoal,
    required this.onAutoDispatchChanged,
    required this.onPalletChanged,
    required this.onGoalChanged,
    required this.onSubmit,
  });

  final bool connected;
  final bool autoDispatch;
  final List<int> availablePallets;
  final List<int> freeGoals;
  final int? chosenPallet;
  final int? chosenGoal;
  final ValueChanged<bool> onAutoDispatchChanged;
  final ValueChanged<int?> onPalletChanged;
  final ValueChanged<int?> onGoalChanged;
  final VoidCallback onSubmit;

  @override
  Widget build(BuildContext context) {
    return AppSectionCard(
      icon: Icons.assignment_add,
      title: 'Điều phối đơn hàng kho',
      headerSpacing: 0,
      child: Column(
        crossAxisAlignment: CrossAxisAlignment.start,
        children: [
          SwitchListTile(
            contentPadding: EdgeInsets.zero,
            title: const Text('Tự động gắp toàn kho', style: AppTypography.bodyBold),
            subtitle: const Text(
              'Server tự ghép các pallet mới với ô trống gần xe rảnh nhất',
              style: AppTypography.captionSub,
            ),
            value: autoDispatch,
            activeTrackColor: AppColor.primaryLight,
            onChanged: connected ? onAutoDispatchChanged : null,
          ),
          const Divider(),
          const SizedBox(height: 8),
          const Text(
            'Giao đơn chỉ định (Server tự chọn xe tối ưu):',
            style: AppTypography.bodySmallBold,
          ),
          const SizedBox(height: 10),
          Row(
            children: [
              Expanded(
                child: DropdownButtonFormField<int>(
                  key: ValueKey('pallet-$chosenPallet-${availablePallets.join(",")}'),
                  initialValue: chosenPallet,
                  decoration: const InputDecoration(
                    labelText: 'Pallet nguồn',
                    border: OutlineInputBorder(),
                    isDense: true,
                  ),
                  items: availablePallets
                      .map((id) => DropdownMenuItem(value: id, child: Text('Pallet P$id')))
                      .toList(),
                  onChanged: onPalletChanged,
                ),
              ),
              const SizedBox(width: 10),
              Expanded(
                child: DropdownButtonFormField<int>(
                  key: ValueKey('goal-$chosenGoal-${freeGoals.join(",")}'),
                  initialValue: chosenGoal,
                  decoration: const InputDecoration(
                    labelText: 'Ô đích trống',
                    border: OutlineInputBorder(),
                    isDense: true,
                  ),
                  items: freeGoals
                      .map((id) => DropdownMenuItem(value: id, child: Text('Ô đích G$id')))
                      .toList(),
                  onChanged: onGoalChanged,
                ),
              ),
            ],
          ),
          const SizedBox(height: 12),
          if (connected && (availablePallets.isEmpty || freeGoals.isEmpty))
            Padding(
              padding: const EdgeInsets.only(bottom: 10),
              child: Text(
                availablePallets.isEmpty
                    ? 'Không có pallet rảnh (đều đang giao hoặc chưa nhìn thấy).'
                    : 'Không còn ô đích trống để giao thêm đơn.',
                style: AppTypography.captionSub.copyWith(color: AppColor.accentOrange),
              ),
            ),
          SizedBox(
            width: double.infinity,
            child: FilledButton.icon(
              onPressed: (connected && chosenPallet != null && chosenGoal != null)
                  ? onSubmit
                  : null,
              style: FilledButton.styleFrom(
                backgroundColor: AppColor.primaryLight,
                padding: const EdgeInsets.symmetric(vertical: 12),
              ),
              icon: const Icon(Icons.send_rounded),
              label: const Text('Giao việc ngay (Tự chọn xe rảnh)'),
            ),
          ),
        ],
      ),
    );
  }
}
