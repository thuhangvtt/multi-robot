import 'package:flutter/material.dart';

import '../../../../core/models/order_model.dart';
import '../../../../widgets/app_color.dart';
import '../../../../widgets/app_section_card.dart';
import '../../../../widgets/app_typography.dart';

class OrderListCard extends StatelessWidget {
  const OrderListCard({
    super.key,
    required this.connected,
    required this.orders,
    required this.onCancelOrder,
    required this.onRetryOrder,
  });

  final bool connected;
  final List<OrderModel> orders;
  final ValueChanged<int> onCancelOrder;
  final ValueChanged<OrderModel> onRetryOrder;

  @override
  Widget build(BuildContext context) {
    return AppSectionCard(
      icon: Icons.inventory_2_outlined,
      title: 'Danh sách đơn hàng',
      headerSpacing: 10,
      child: orders.isEmpty
          ? const Padding(
              padding: EdgeInsets.symmetric(vertical: 12),
              child: Text(
                'Chưa có đơn hàng nào được ghi nhận.',
                style: AppTypography.bodySmallSub,
              ),
            )
          : Column(
              children: orders.map((o) {
                final (color, baseLabel) = switch (o.state) {
                  'DELIVERED' => (AppColor.success, 'Đã giao xong'),
                  'ASSIGNED' => (AppColor.info, 'R${o.robotId} đang chở'),
                  'FAILED' => (AppColor.error, 'Thất bại'),
                  _ => (
                      AppColor.accentOrange,
                      o.manual ? 'Chờ (Đơn App)' : 'Chờ xử lý',
                    ),
                };
                final label = o.requeues > 0
                    ? '$baseLabel • Lập lại đường lần ${o.requeues}'
                    : baseLabel;

                return ListTile(
                  contentPadding: EdgeInsets.zero,
                  leading: CircleAvatar(
                    backgroundColor: color.withValues(alpha: 0.14),
                    child: Text(
                      'P${o.palletId}',
                      style: AppTypography.captionBold.copyWith(color: color),
                    ),
                  ),
                  title: Text(
                    'Pallet P${o.palletId} → ${o.goalId != null ? 'Ô đích G${o.goalId}' : 'Chưa gán đích'}',
                    style: AppTypography.bodySmallBold,
                  ),
                  subtitle: Text(
                    label,
                    style: AppTypography.caption.copyWith(color: color),
                  ),
                  trailing: o.state == 'PENDING'
                      ? IconButton(
                          icon: const Icon(Icons.close, color: AppColor.error),
                          tooltip: 'Hủy đơn',
                          onPressed:
                              connected ? () => onCancelOrder(o.palletId) : null,
                        )
                      : (o.state == 'FAILED' && o.goalId != null
                          ? IconButton(
                              icon: const Icon(
                                Icons.replay,
                                color: AppColor.primaryLight,
                              ),
                              tooltip: 'Thử lại đơn',
                              onPressed: connected ? () => onRetryOrder(o) : null,
                            )
                          : null),
                );
              }).toList(),
            ),
    );
  }
}
