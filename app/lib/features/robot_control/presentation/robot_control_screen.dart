import 'package:flutter/material.dart';
import 'package:get/get.dart';

import '../../../widgets/app_color.dart';
import '../../../widgets/app_section_card.dart';
import '../../../widgets/app_typography.dart';
import '../../../widgets/direction_pad.dart';
import '../domain/robot_controller.dart';
import 'widgets/esp_connection_card.dart';
import 'widgets/servo_control_card.dart';

class RobotControlScreen extends GetView<RobotController> {
  const RobotControlScreen({super.key});

  @override
  Widget build(BuildContext context) {
    return Scaffold(
      appBar: AppBar(
        title: const Column(
          crossAxisAlignment: CrossAxisAlignment.start,
          children: [
            Text('ROBOT CONTROL', style: AppTypography.titleBold),
            Text('Điều khiển xe', style: AppTypography.captionSub),
          ],
        ),
        actions: [
          IconButton(
            onPressed: controller.refreshStatus,
            icon: const Icon(Icons.refresh),
            tooltip: 'Kiểm tra kết nối',
          ),
        ],
      ),
      body: SafeArea(
        child: Obx(() {
          return ListView(
            padding: const EdgeInsets.fromLTRB(16, 8, 16, 28),
            children: [
              EspConnectionCard(
                online: controller.online.value,
                message: controller.message.value,
                hostController: controller.hostTextController,
                onSelectPresetOctet: controller.selectRobotByLastOctet,
                onHostChanged: controller.setHost,
                onRefreshStatus: controller.refreshStatus,
              ),
              if (controller.hasFault || controller.timedOut) ...[
                const SizedBox(height: 10),
                Container(
                  padding: const EdgeInsets.symmetric(
                    horizontal: 14,
                    vertical: 10,
                  ),
                  decoration: BoxDecoration(
                    color: AppColor.errorSurface,
                    borderRadius: BorderRadius.circular(14),
                    border: Border.all(color: AppColor.error),
                  ),
                  child: Row(
                    children: [
                      const Icon(
                        Icons.warning_amber_rounded,
                        color: AppColor.errorDark,
                        size: 18,
                      ),
                      const SizedBox(width: 8),
                      Expanded(
                        child: Text(
                          [
                            if (controller.hasFault)
                              'DRV8833 FAULT (Lỗi driver động cơ)',
                            if (controller.timedOut) 'WATCHDOG TIMED OUT',
                          ].join(' • '),
                          style: AppTypography.captionBold.copyWith(
                            color: AppColor.errorDark,
                          ),
                        ),
                      ),
                    ],
                  ),
                ),
              ],
              const SizedBox(height: 14),
              AppSectionCard(
                padding: const EdgeInsets.all(18),
                borderRadius: 22,
                headerSpacing: 16,
                icon: Icons.gamepad_outlined,
                title: 'Điều hướng',
                child: Column(
                  children: [
                    DirectionPad(
                      enabled: true,
                      buttonWidth: 88,
                      buttonHeight: 72,
                      iconSize: 30,
                      horizontalGap: 12,
                      borderRadius: 18,
                      onForwardDown: () => controller.startDrive(1, 1),
                      onBackwardDown: () => controller.startDrive(-1, -1),
                      onLeftDown: () => controller.startDrive(-1, 1),
                      onRightDown: () => controller.startDrive(1, -1),
                      onRelease: controller.stopDrive,
                      onStop: controller.emergencyStop,
                    ),
                    const SizedBox(height: 12),
                    Row(
                      children: [
                        const Text('Tốc độ', style: AppTypography.bodyBold),
                        Expanded(
                          child: Slider(
                            value: controller.speed.value.toDouble(),
                            min: 1,
                            max: 15,
                            divisions: 14,
                            label: '${controller.speed.value}',
                            onChanged: (v) => controller.updateSpeed(v.round()),
                          ),
                        ),
                        Text(
                          '${controller.speed.value}',
                          style: AppTypography.bodyBold,
                        ),
                      ],
                    ),
                  ],
                ),
              ),
              const SizedBox(height: 14),
              ServoControlCard(
                servoA: controller.servoA.value,
                servoB: controller.servoB.value,
                onTriggerAction: controller.triggerPalletAction,
                onServoAChanged: controller.updateServoA,
                onServoBChanged: controller.updateServoB,
              ),
              const SizedBox(height: 14),
              AppSectionCard(
                padding: const EdgeInsets.all(18),
                borderRadius: 22,
                headerSpacing: 16,
                icon: Icons.explore_outlined,
                title: 'Hỗ trợ lái',
                child: Column(
                  children: [
                    Material(
                      color: AppColor.transparent,
                      child: SwitchListTile(
                        contentPadding: EdgeInsets.zero,
                        title: const Text('Giữ hướng bằng gyro'),
                        subtitle: const Text('Robot tự cân bằng khi chạy thẳng'),
                        value: controller.straight.value,
                        onChanged: controller.setStraight,
                      ),
                    ),
                    const Divider(),
                    Material(
                      color: AppColor.transparent,
                      child: ListTile(
                        contentPadding: EdgeInsets.zero,
                        leading: const Icon(
                          Icons.explore,
                          color: AppColor.primaryLight,
                        ),
                        title: const Text('Đặt lại góc yaw'),
                        subtitle: Text('Yaw hiện tại: ${controller.yawLabel}°'),
                        trailing: IconButton(
                          onPressed: controller.resetYaw,
                          icon: const Icon(Icons.restart_alt),
                          tooltip: 'Đặt lại yaw',
                        ),
                      ),
                    ),
                  ],
                ),
              ),
              const SizedBox(height: 14),
              Text(
                'Motor trái: ${controller.leftMotorLabel}    Motor phải: ${controller.rightMotorLabel}',
                textAlign: TextAlign.center,
                style: AppTypography.captionSub,
              ),
              const SizedBox(height: 4),
              Text(
                'IMU: ${controller.imuLabel} • Gz: ${controller.gzLabel}°/s • Mode: ${controller.modeLabel}',
                textAlign: TextAlign.center,
                style: AppTypography.tinySub,
              ),
            ],
          );
        }),
      ),
    );
  }
}
