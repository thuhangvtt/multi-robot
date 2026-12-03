import 'package:flutter/material.dart';

import '../../../../widgets/app_color.dart';
import '../../../../widgets/app_section_card.dart';
import '../../../../widgets/app_typography.dart';

class ControlDockCard extends StatelessWidget {
  const ControlDockCard({
    super.key,
    required this.connected,
    required this.paused,
    required this.onStart,
    required this.onTogglePause,
    required this.onEstop,
  });

  final bool connected;
  final bool paused;
  final VoidCallback onStart;
  final VoidCallback onTogglePause;
  final VoidCallback onEstop;

  @override
  Widget build(BuildContext context) {
    return AppSectionCard(
      padding: const EdgeInsets.all(14),
      child: Column(
        children: [
          Row(
            children: [
              Expanded(
                child: FilledButton.icon(
                  onPressed: connected ? onStart : null,
                  style: FilledButton.styleFrom(
                    backgroundColor: AppColor.primaryLight,
                    padding: const EdgeInsets.symmetric(vertical: 12),
                  ),
                  icon: const Icon(Icons.play_arrow_rounded),
                  label: const Text('Bắt đầu'),
                ),
              ),
              const SizedBox(width: 10),
              Expanded(
                child: FilledButton.tonalIcon(
                  onPressed: connected ? onTogglePause : null,
                  style: FilledButton.styleFrom(
                    padding: const EdgeInsets.symmetric(vertical: 12),
                  ),
                  icon: Icon(
                    paused ? Icons.play_circle_outline : Icons.pause_rounded,
                  ),
                  label: Text(paused ? 'Tiếp tục' : 'Tạm dừng'),
                ),
              ),
            ],
          ),
          const SizedBox(height: 10),
          SizedBox(
            width: double.infinity,
            child: FilledButton.icon(
              onPressed: connected ? onEstop : null,
              style: FilledButton.styleFrom(
                backgroundColor: AppColor.errorDark,
                padding: const EdgeInsets.symmetric(vertical: 14),
              ),
              icon: const Icon(Icons.emergency_share_outlined),
              label: const Text(
                'DỪNG KHẨN CẤP (E-STOP)',
                style: AppTypography.buttonBold,
              ),
            ),
          ),
        ],
      ),
    );
  }
}
