import 'dart:typed_data';
import 'dart:ui';

import 'package:get/get.dart';

import '../../../core/controllers/warehouse_controller.dart';
import '../../../core/models/goal_model.dart';
import '../../../core/models/pallet_model.dart';
import '../../../core/models/robot_model.dart';

class LiveMapController extends GetxController {
  LiveMapController({WarehouseController? warehouse})
      : _warehouseOverride = warehouse;

  final WarehouseController? _warehouseOverride;
  WarehouseController get _warehouse =>
      _warehouseOverride ?? Get.find<WarehouseController>();

  bool get connected => _warehouse.connected.value;
  bool get paused => _warehouse.paused.value;
  bool get autoDispatch => _warehouse.autoDispatch.value;
  bool get showCamera => _warehouse.showCamera.value;
  Uint8List? get cameraJpeg => _warehouse.cameraJpeg.value;
  double get fps => _warehouse.fps.value;
  double? get visLatMs => _warehouse.visLatMs.value;
  double? get ctrlLatMs => _warehouse.ctrlLatMs.value;
  double get sandboxWidth => _warehouse.sandboxWidth.value;
  double get sandboxHeight => _warehouse.sandboxHeight.value;

  List<RobotModel> get robots => _warehouse.robots.toList();
  List<PalletModel> get pallets => _warehouse.pallets.toList();
  List<GoalModel> get goals => _warehouse.goals.toList();
  Map<int, List<Offset>> get trails =>
      Map<int, List<Offset>>.of(_warehouse.robotTrails);

  bool get hasTrails => _warehouse.robotTrails.isNotEmpty;
  int get activeRobotCount => _warehouse.robots.where((r) => r.busy).length;
  int get visibleRobotCount =>
      _warehouse.robots.where((r) => r.visible).length;

  double? get avgRttMs {
    final values = _warehouse.robots
        .map((r) => r.rttMs?.toDouble())
        .whereType<double>()
        .toList();
    if (values.isEmpty) return null;
    return values.reduce((a, b) => a + b) / values.length;
  }

  double? get avgCteMm {
    final values = _warehouse.robots
        .where((r) => r.busy && r.crossTrackMm != null)
        .map((r) => r.crossTrackMm!)
        .toList();
    if (values.isEmpty) return null;
    return values.reduce((a, b) => a + b) / values.length;
  }

  int get deliveredOrderCount => _warehouse.orderCounts.value.delivered;
  int get totalOrderCount => _warehouse.orders.length;
  int get totalYieldCount =>
      _warehouse.robots.fold(0, (sum, r) => sum + r.yieldCount);
  int get totalBackoffCount =>
      _warehouse.robots.fold(0, (sum, r) => sum + r.deadlockBackoffs);

  double get mapAspectRatio {
    final w = sandboxWidth;
    final h = sandboxHeight;
    return w > 0 && h > 0 ? w / h : 4 / 3;
  }

  void setShowCamera(bool enabled) => _warehouse.setShowCamera(enabled);
  void clearTrails() => _warehouse.clearTrails();
  Future<void> start() => _warehouse.start();
  Future<void> togglePause() => _warehouse.togglePause();
  Future<void> estop() => _warehouse.estop();
}
