import 'package:flutter/material.dart';

import 'app_color.dart';
import 'app_typography.dart';

class AppSectionCard extends StatelessWidget {
  const AppSectionCard({
    super.key,
    this.title,
    this.icon,
    this.trailing,
    this.padding = const EdgeInsets.all(16),
    this.margin,
    this.borderRadius = 20,
    this.headerSpacing = 12,
    required this.child,
  });

  final String? title;
  final IconData? icon;
  final Widget? trailing;
  final EdgeInsetsGeometry padding;
  final EdgeInsetsGeometry? margin;
  final double borderRadius;
  final double headerSpacing;
  final Widget child;

  @override
  Widget build(BuildContext context) {
    return Container(
      margin: margin,
      padding: padding,
      decoration: BoxDecoration(
        color: AppColor.bgCard,
        borderRadius: BorderRadius.circular(borderRadius),
        boxShadow: const [
          BoxShadow(
            color: AppColor.overlayLight,
            blurRadius: 14,
            offset: Offset(0, 4),
          ),
        ],
      ),
      child: Column(
        crossAxisAlignment: CrossAxisAlignment.start,
        children: [
          if (title != null || icon != null || trailing != null) ...[
            Row(
              children: [
                if (icon != null) ...[
                  Icon(icon, color: AppColor.primaryLight),
                  const SizedBox(width: 8),
                ],
                if (title != null)
                  Expanded(
                    child: Text(title!, style: AppTypography.subtitleBold),
                  )
                else
                  const Spacer(),
                ?trailing,
              ],
            ),
            SizedBox(height: headerSpacing),
          ],
          child,
        ],
      ),
    );
  }
}
