import 'package:flutter/material.dart';

import '../../../../core/models/event_log_model.dart';
import '../../../../widgets/app_color.dart';
import '../../../../widgets/app_section_card.dart';
import '../../../../widgets/app_typography.dart';

class EventLogCard extends StatelessWidget {
  const EventLogCard({
    super.key,
    required this.totalCount,
    required this.events,
    required this.showAll,
    required this.onToggleShowAll,
  });

  final int totalCount;
  final List<EventLogModel> events;
  final bool showAll;
  final VoidCallback onToggleShowAll;

  @override
  Widget build(BuildContext context) {
    return AppSectionCard(
      icon: Icons.history,
      title: 'Nhật ký hệ thống',
      headerSpacing: 8,
      trailing: totalCount > 8
          ? TextButton(
              onPressed: onToggleShowAll,
              child: Text(showAll ? 'Thu gọn' : 'Xem tất cả ($totalCount)'),
            )
          : null,
      child: events.isEmpty
          ? const Text('Chưa có sự kiện nào.', style: AppTypography.bodySmallSub)
          : Column(
              children: events.map((ev) {
                final c = switch (ev.level) {
                  'error' => AppColor.error,
                  'warn' => AppColor.accentOrange,
                  'success' => AppColor.success,
                  _ => AppColor.textSecondary,
                };
                return Padding(
                  padding: const EdgeInsets.symmetric(vertical: 4),
                  child: Row(
                    crossAxisAlignment: CrossAxisAlignment.start,
                    children: [
                      Text('[${ev.ts}s] ', style: AppTypography.tinySub),
                      Expanded(
                        child: Text(
                          ev.msg,
                          style: AppTypography.caption.copyWith(color: c),
                        ),
                      ),
                    ],
                  ),
                );
              }).toList(),
            ),
    );
  }
}
