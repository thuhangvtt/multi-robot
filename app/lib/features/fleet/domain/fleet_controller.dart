import 'dart:async';

import 'package:get/get.dart';

import '../../../core/constants/warehouse_constants.dart';
import '../../../core/controllers/warehouse_controller.dart';
import '../../../core/models/robot_model.dart';
import '../../../routes/app_routes.dart';

class FleetController extends GetxController {
  FleetController({WarehouseController? warehouse})
      : _warehouseOverride = warehouse;

  final WarehouseController? _warehouseOverride;
  WarehouseController get _warehouse =>
      _warehouseOverride ?? Get.find<WarehouseController>();

  Timer? _holdTimer;

  final manualHwId = 1.obs;
  final manualSpeed = 65.0.obs;
  final manualTurn = 55.0.obs;

  bool get connected => _warehouse.connected.value;

  List<RobotModel> get displayRobots {
    if (_warehouse.robots.isNotEmpty) {
      return _warehouse.robots.toList();
    }
    return const [1, 2, 3].map(RobotModel.placeholder).toList();
  }

  bool get isSelectedRobotManual {
    final hw = manualHwId.value;
    for (final r in _warehouse.robots) {
      if (r.hwId == hw) return r.manual;
    }
    return false;
  }

  void selectRobot(int hwId) => manualHwId.value = hwId;
  void setManualSpeed(double value) => manualSpeed.value = value;
  void setManualTurn(double value) => manualTurn.value = value;

  Future<void> setRobotDisabled(int hwId, bool disabled) =>
      _warehouse.setRobotDisabled(hwId, disabled);

  Future<void> setManualOverride(int hwId, bool enabled) =>
      _warehouse.setManualOverride(hwId, enabled);

  void startDriveHold(double v, double w) {
    _holdTimer?.cancel();
    _warehouse.sendManualDrive(manualHwId.value, v, w);
    _holdTimer = Timer.periodic(
      WarehouseConstants.manualHoldInterval,
      (_) => _warehouse.sendManualDrive(manualHwId.value, v, w),
    );
  }

  void stopDriveHold() {
    _holdTimer?.cancel();
    _holdTimer = null;
    _warehouse.sendManualDrive(manualHwId.value, 0, 0);
  }

  Future<void> stopManual() =>
      _warehouse.sendManualDrive(manualHwId.value, 0, 0);

  Future<void> triggerLiftAction(int action) =>
      _warehouse.sendManualDrive(manualHwId.value, 0, 0, action: action);

  void openDirectRobotControl() => Get.toNamed<void>(AppRoutes.directRobot);

  @override
  void onClose() {
    _holdTimer?.cancel();
    _holdTimer = null;
    super.onClose();
  }
}
