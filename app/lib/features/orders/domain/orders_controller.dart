import 'package:get/get.dart';

import '../../../core/controllers/warehouse_controller.dart';
import '../../../core/models/event_log_model.dart';
import '../../../core/models/order_model.dart';

class OrdersController extends GetxController {
  OrdersController({WarehouseController? warehouse})
      : _warehouseOverride = warehouse;

  final WarehouseController? _warehouseOverride;
  WarehouseController get _warehouse =>
      _warehouseOverride ?? Get.find<WarehouseController>();

  final selectedPallet = RxnInt();
  final selectedGoal = RxnInt();
  final showAllEvents = false.obs;

  bool get connected => _warehouse.connected.value;
  bool get autoDispatch => _warehouse.autoDispatch.value;
  OrderCounts get orderCounts => _warehouse.orderCounts.value;
  List<OrderModel> get orders => _warehouse.orders.toList();
  List<EventLogModel> get events => _warehouse.events.toList();

  List<EventLogModel> get visibleEvents {
    final all = _warehouse.events;
    return showAllEvents.value ? all.toList() : all.take(8).toList();
  }

  List<int> get availablePallets => _warehouse.pallets
      .where((p) => p.isAvailable)
      .map((p) => p.id)
      .toList();

  List<int> get freeGoals => _warehouse.goals
      .where((g) => !g.occupied)
      .map((g) => g.id)
      .toList();

  int? get chosenPallet {
    final avail = availablePallets;
    final sel = selectedPallet.value;
    if (sel != null && avail.contains(sel)) return sel;
    return avail.isNotEmpty ? avail.first : null;
  }

  int? get chosenGoal {
    final free = freeGoals;
    final sel = selectedGoal.value;
    if (sel != null && free.contains(sel)) return sel;
    return free.isNotEmpty ? free.first : null;
  }

  void selectPallet(int? id) => selectedPallet.value = id;
  void selectGoal(int? id) => selectedGoal.value = id;
  void toggleShowAllEvents() => showAllEvents.toggle();

  Future<void> setAutoDispatch(bool enabled) =>
      _warehouse.setAutoDispatch(enabled);

  Future<void> submitSelectedOrder() async {
    final p = chosenPallet;
    final g = chosenGoal;
    if (p == null || g == null) return;
    await _warehouse.createOrder(p, g);
  }

  Future<void> retryOrder(OrderModel order) async {
    final g = order.goalId;
    if (g == null) return;
    await _warehouse.createOrder(order.palletId, g);
  }

  Future<void> cancelOrder(int palletId) => _warehouse.cancelOrder(palletId);
}
