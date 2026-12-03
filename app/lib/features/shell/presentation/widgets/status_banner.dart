import 'package:flutter/material.dart';
import 'package:get/get.dart';

import '../../../../widgets/app_color.dart';
import '../../../../widgets/app_typography.dart';
import '../../domain/shell_controller.dart';

class StatusBanner extends GetView<ShellController> {
  const StatusBanner({super.key});

  @override
  Widget build(BuildContext context) {
    return Obx(() {
      final err = controller.errorBanner;
      final fb = controller.feedbackMessage;
      if (err == null && fb == null) {
        return const SizedBox.shrink();
      }
      final isError = err != null;
      final fg = isError ? AppColor.errorDark : AppColor.primaryDark;

      return Container(
        width: double.infinity,
        padding: const EdgeInsets.symmetric(horizontal: 14, vertical: 8),
        color: isError ? AppColor.errorSurface : AppColor.primarySurface,
        child: Row(
          children: [
            Icon(
              isError ? Icons.warning_amber_rounded : Icons.info_outline,
              size: 16,
              color: fg,
            ),
            const SizedBox(width: 8),
            Expanded(
              child: Text(
                err ?? fb!,
                style: AppTypography.captionBold.copyWith(color: fg),
              ),
            ),
            if (!isError && fb != null)
              IconButton(
                visualDensity: VisualDensity.compact,
                padding: EdgeInsets.zero,
                constraints: const BoxConstraints(),
                icon: const Icon(
                  Icons.close,
                  size: 16,
                  color: AppColor.primaryDark,
                ),
                tooltip: 'Ẩn thông báo',
                onPressed: controller.clearFeedback,
              ),
          ],
        ),
      );
    });
  }
}
