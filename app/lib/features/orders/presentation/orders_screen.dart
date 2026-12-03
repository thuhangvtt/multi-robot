import 'package:flutter/material.dart';
import 'package:get/get.dart';

import '../domain/orders_controller.dart';
import 'widgets/event_log_card.dart';
import 'widgets/order_dispatch_card.dart';
import 'widgets/order_kpi_row.dart';
import 'widgets/order_list_card.dart';

class OrdersScreen extends GetView<OrdersController> {
  const OrdersScreen({super.key});

  @override
  Widget build(BuildContext context) {
    return Obx(() {
      final availPallets = controller.availablePallets;
      final freeGoals = controller.freeGoals;
      final chosenPallet = controller.chosenPallet;
      final chosenGoal = controller.chosenGoal;

      return ListView(
        padding: const EdgeInsets.fromLTRB(16, 12, 16, 24),
        children: [
          OrderKpiRow(counts: controller.orderCounts),
          const SizedBox(height: 14),
          OrderDispatchCard(
            connected: controller.connected,
            autoDispatch: controller.autoDispatch,
            availablePallets: availPallets,
            freeGoals: freeGoals,
            chosenPallet: chosenPallet,
            chosenGoal: chosenGoal,
            onAutoDispatchChanged: controller.setAutoDispatch,
            onPalletChanged: controller.selectPallet,
            onGoalChanged: controller.selectGoal,
            onSubmit: controller.submitSelectedOrder,
          ),
          const SizedBox(height: 14),
          OrderListCard(
            connected: controller.connected,
            orders: controller.orders,
            onCancelOrder: controller.cancelOrder,
            onRetryOrder: controller.retryOrder,
          ),
          const SizedBox(height: 14),
          EventLogCard(
            totalCount: controller.events.length,
            events: controller.visibleEvents,
            showAll: controller.showAllEvents.value,
            onToggleShowAll: controller.toggleShowAllEvents,
          ),
        ],
      );
    });
  }
}
