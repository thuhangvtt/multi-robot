import 'package:flutter/material.dart';

import 'app_typography.dart';

class MetricStatCard extends StatelessWidget {
  const MetricStatCard({
    super.key,
    required this.label,
    required this.value,
    required this.backgroundColor,
    required this.foregroundColor,
  });

  final String label;
  final String value;
  final Color backgroundColor;
  final Color foregroundColor;

  @override
  Widget build(BuildContext context) {
    return Expanded(
      child: Container(
        padding: const EdgeInsets.symmetric(vertical: 12, horizontal: 8),
        decoration: BoxDecoration(
          color: backgroundColor,
          borderRadius: BorderRadius.circular(14),
        ),
        child: Column(
          children: [
            Text(value, style: AppTypography.h3.copyWith(color: foregroundColor)),
            const SizedBox(height: 2),
            Text(
              label,
              style: AppTypography.captionBold.copyWith(color: foregroundColor),
              textAlign: TextAlign.center,
            ),
          ],
        ),
      ),
    );
  }
}
