import 'package:flutter/material.dart';
import 'package:get/get.dart';

import '../../../widgets/app_color.dart';
import '../../../widgets/status_pill.dart';
import '../domain/live_map_controller.dart';
import 'widgets/control_dock_card.dart';
import 'widgets/live_robot_strip.dart';
import 'widgets/warehouse_map_card.dart';

class LiveMapScreen extends GetView<LiveMapController> {
  const LiveMapScreen({super.key});

  @override
  Widget build(BuildContext context) {
    return Obx(() {
      final robots = controller.robots;
      final auto = controller.autoDispatch;

      return ListView(
        padding: const EdgeInsets.fromLTRB(16, 12, 16, 24),
        children: [
          Wrap(
            spacing: 8,
            runSpacing: 8,
            children: [
              StatusPill(
                icon: Icons.smart_toy_outlined,
                label:
                    'Xe thấy: ${controller.visibleRobotCount} | Đang chạy: ${controller.activeRobotCount}',
                backgroundColor: AppColor.infoSurface,
                foregroundColor: AppColor.infoDark,
              ),
              StatusPill(
                icon: Icons.speed,
                label:
                    '${controller.fps.toStringAsFixed(0)} FPS • CV ${controller.visLatMs?.toStringAsFixed(0) ?? '--'} ms • Ctrl ${controller.ctrlLatMs?.toStringAsFixed(0) ?? '--'} ms • RTT ${controller.avgRttMs?.toStringAsFixed(0) ?? '--'} ms',
                backgroundColor: AppColor.primarySurface,
                foregroundColor: AppColor.primaryDark,
              ),
              StatusPill(
                icon: Icons.alt_route,
                label:
                    'CTE ${controller.avgCteMm != null ? '${controller.avgCteMm!.toStringAsFixed(1)} mm' : '--'} • Đơn ${controller.deliveredOrderCount}/${controller.totalOrderCount} • Yield ${controller.totalYieldCount} • Backoff ${controller.totalBackoffCount}',
                backgroundColor: AppColor.successSurface,
                foregroundColor: AppColor.successDark,
              ),
              StatusPill(
                icon: auto ? Icons.auto_awesome : Icons.touch_app_outlined,
                label: auto ? 'Tự động toàn kho' : 'Theo đơn App',
                backgroundColor: AppColor.warningSurface,
                foregroundColor: AppColor.textPrimary,
              ),
            ],
          ),
          const SizedBox(height: 12),
          WarehouseMapCard(
            showCamera: controller.showCamera,
            hasTrails: controller.hasTrails,
            sandboxWidth: controller.sandboxWidth,
            sandboxHeight: controller.sandboxHeight,
            aspectRatio: controller.mapAspectRatio,
            cameraJpeg: controller.cameraJpeg,
            robots: robots,
            pallets: controller.pallets,
            goals: controller.goals,
            trails: controller.trails,
            onToggleCamera: controller.setShowCamera,
            onClearTrails: controller.clearTrails,
          ),
          const SizedBox(height: 14),
          ControlDockCard(
            connected: controller.connected,
            paused: controller.paused,
            onStart: controller.start,
            onTogglePause: controller.togglePause,
            onEstop: controller.estop,
          ),
          if (robots.isNotEmpty) ...[
            const SizedBox(height: 14),
            LiveRobotStrip(robots: robots),
          ],
        ],
      );
    });
  }
}
