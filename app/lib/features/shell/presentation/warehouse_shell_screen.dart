import 'package:flutter/material.dart';
import 'package:get/get.dart';

import '../../../widgets/app_bottom_navigation.dart';
import '../../fleet/presentation/fleet_screen.dart';
import '../../live_map/presentation/live_map_screen.dart';
import '../../orders/presentation/orders_screen.dart';
import '../domain/shell_controller.dart';
import 'widgets/server_status_app_bar.dart';
import 'widgets/status_banner.dart';

class WarehouseShellScreen extends GetView<ShellController> {
  const WarehouseShellScreen({super.key});

  @override
  Widget build(BuildContext context) {
    return Scaffold(
      appBar: const ServerStatusAppBar(),
      body: Column(
        children: [
          const StatusBanner(),
          Expanded(
            child: Obx(
              () => IndexedStack(
                index: controller.tabIndex.value,
                children: const [
                  LiveMapScreen(),
                  OrdersScreen(),
                  FleetScreen(),
                ],
              ),
            ),
          ),
        ],
      ),
      bottomNavigationBar: Obx(
        () => AppBottomNavigation(
          selectedIndex: controller.tabIndex.value,
          onDestinationSelected: controller.setTabIndex,
        ),
      ),
    );
  }
}
