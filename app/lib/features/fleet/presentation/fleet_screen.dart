import 'package:flutter/material.dart';
import 'package:get/get.dart';

import '../domain/fleet_controller.dart';
import 'widgets/manual_override_card.dart';
import 'widgets/robot_health_card.dart';

class FleetScreen extends GetView<FleetController> {
  const FleetScreen({super.key});

  @override
  Widget build(BuildContext context) {
    return Obx(() {
      final list = controller.displayRobots;
      final hw = controller.manualHwId.value;
      final isConnected = controller.connected;

      return ListView(
        padding: const EdgeInsets.fromLTRB(16, 12, 16, 24),
        children: [
          ...list.map(
            (r) => RobotHealthCard(
              robot: r,
              connected: isConnected,
              onToggleDisabled: (disabled) =>
                  controller.setRobotDisabled(r.hwId, disabled),
            ),
          ),
          const SizedBox(height: 6),
          ManualOverrideCard(
            connected: isConnected,
            selectedHwId: hw,
            isManual: controller.isSelectedRobotManual,
            speed: controller.manualSpeed.value,
            turn: controller.manualTurn.value,
            onSelectRobot: controller.selectRobot,
            onToggleManual: (enabled) => controller.setManualOverride(hw, enabled),
            onDriveHold: controller.startDriveHold,
            onReleaseDrive: controller.stopDriveHold,
            onStop: controller.stopManual,
            onSpeedChanged: controller.setManualSpeed,
            onTurnChanged: controller.setManualTurn,
            onLiftAction: controller.triggerLiftAction,
            onOpenDirectEsp: controller.openDirectRobotControl,
          ),
        ],
      );
    });
  }
}
