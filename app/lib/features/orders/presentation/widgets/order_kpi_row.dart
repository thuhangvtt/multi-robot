import 'package:flutter/material.dart';

import '../../../../core/models/order_model.dart';
import '../../../../widgets/app_color.dart';
import '../../../../widgets/metric_stat_card.dart';

class OrderKpiRow extends StatelessWidget {
  const OrderKpiRow({super.key, required this.counts});

  final OrderCounts counts;

  @override
  Widget build(BuildContext context) {
    return Row(
      children: [
        MetricStatCard(
          label: 'Hoàn thành',
          value: '${counts.delivered}',
          backgroundColor: AppColor.successSurface,
          foregroundColor: AppColor.successDark,
        ),
        const SizedBox(width: 8),
        MetricStatCard(
          label: 'Đang chạy',
          value: '${counts.assigned}',
          backgroundColor: AppColor.infoSurface,
          foregroundColor: AppColor.infoDark,
        ),
        const SizedBox(width: 8),
        MetricStatCard(
          label: 'Đang chờ',
          value: '${counts.pending}',
          backgroundColor: AppColor.warningSurface,
          foregroundColor: AppColor.textPrimary,
        ),
        const SizedBox(width: 8),
        MetricStatCard(
          label: 'Lỗi',
          value: '${counts.failed}',
          backgroundColor: AppColor.errorSurface,
          foregroundColor: AppColor.errorDark,
        ),
      ],
    );
  }
}
