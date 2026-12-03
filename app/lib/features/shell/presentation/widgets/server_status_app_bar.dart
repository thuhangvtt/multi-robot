import 'package:flutter/material.dart';
import 'package:get/get.dart';

import '../../../../core/utils/robot_formatters.dart';
import '../../../../widgets/app_color.dart';
import '../../../../widgets/app_typography.dart';
import '../../domain/shell_controller.dart';

class ServerStatusAppBar extends GetView<ShellController>
    implements PreferredSizeWidget {
  const ServerStatusAppBar({super.key});

  @override
  Size get preferredSize => const Size.fromHeight(kToolbarHeight);

  @override
  Widget build(BuildContext context) {
    return AppBar(
      backgroundColor: AppColor.primaryDark,
      foregroundColor: AppColor.textOnColor,
      title: Obx(() {
        final (statusText, statusColor) = formatServerStatus(
          connected: controller.connected,
          state: controller.serverState,
          mode: controller.mode,
        );

        return Row(
          children: [
            ClipRRect(
              borderRadius: BorderRadius.circular(10),
              child: Image.asset(
                'assets/images/app_logo.png',
                width: 36,
                height: 36,
                fit: BoxFit.cover,
              ),
            ),
            const SizedBox(width: 10),
            Expanded(
              child: Column(
                crossAxisAlignment: CrossAxisAlignment.start,
                children: [
                  const Text('WAREHOUSE', style: AppTypography.titleBoldOnColor),
                  Row(
                    children: [
                      Container(
                        width: 8,
                        height: 8,
                        margin: const EdgeInsets.only(right: 6),
                        decoration: BoxDecoration(
                          color: statusColor,
                          shape: BoxShape.circle,
                        ),
                      ),
                      Flexible(
                        child: Text(
                          '${controller.host}:${controller.port} • $statusText',
                          overflow: TextOverflow.ellipsis,
                          style: AppTypography.captionSubOnColor,
                        ),
                      ),
                    ],
                  ),
                ],
              ),
            ),
          ],
        );
      }),
      actions: [
        Obx(() {
          if (controller.discovering) {
            return const Padding(
              padding: EdgeInsets.all(14),
              child: SizedBox(
                width: 18,
                height: 18,
                child: CircularProgressIndicator(
                  strokeWidth: 2,
                  color: AppColor.white,
                ),
              ),
            );
          }
          return IconButton(
            icon: const Icon(Icons.radar),
            tooltip: 'Tự tìm Server',
            onPressed: controller.autoDiscover,
          );
        }),
        IconButton(
          icon: const Icon(Icons.settings_ethernet),
          tooltip: 'Cấu hình IP Server',
          onPressed: controller.openServerConfigDialog,
        ),
      ],
    );
  }
}
