import 'package:get/get.dart';

import '../core/controllers/warehouse_controller.dart';
import '../features/fleet/domain/fleet_controller.dart';
import '../features/live_map/domain/live_map_controller.dart';
import '../features/orders/domain/orders_controller.dart';
import '../features/robot_control/domain/robot_controller.dart';
import '../features/robot_control/presentation/robot_control_screen.dart';
import '../features/shell/domain/shell_controller.dart';
import '../features/shell/presentation/warehouse_shell_screen.dart';
import '../features/splash/domain/splash_controller.dart';
import '../features/splash/presentation/splash_screen.dart';
import 'app_routes.dart';

class SplashBinding extends Bindings {
  SplashBinding({this.delay = const Duration(milliseconds: 1800)});

  final Duration delay;

  @override
  void dependencies() {
    Get.lazyPut<SplashController>(() => SplashController(delay: delay));
  }
}

class WarehouseBinding extends Bindings {
  WarehouseBinding({
    this.startPolling = true,
    this.autoDiscoverOnStart = false,
  });

  final bool startPolling;
  final bool autoDiscoverOnStart;

  @override
  void dependencies() {
    Get.lazyPut<WarehouseController>(
      () => WarehouseController(
        startPollingOnInit: startPolling,
        autoDiscoverOnStart: autoDiscoverOnStart,
      ),
    );
    Get.lazyPut<ShellController>(() => ShellController());
    Get.lazyPut<LiveMapController>(() => LiveMapController());
    Get.lazyPut<OrdersController>(() => OrdersController());
    Get.lazyPut<FleetController>(() => FleetController());
  }
}

class RobotControlBinding extends Bindings {
  @override
  void dependencies() {
    Get.lazyPut<RobotController>(() => RobotController());
  }
}

abstract final class AppPages {
  static List<GetPage<dynamic>> pages({
    bool startPolling = true,
    Duration splashDelay = const Duration(milliseconds: 1800),
  }) =>
      [
        GetPage<dynamic>(
          name: AppRoutes.splash,
          page: () => const SplashScreen(),
          binding: SplashBinding(delay: splashDelay),
        ),
        GetPage<dynamic>(
          name: AppRoutes.warehouse,
          page: () => const WarehouseShellScreen(),
          binding: WarehouseBinding(
            startPolling: startPolling,
            autoDiscoverOnStart: false,
          ),
          transition: Transition.fadeIn,
          transitionDuration: const Duration(milliseconds: 350),
        ),
        GetPage<dynamic>(
          name: AppRoutes.directRobot,
          page: () => const RobotControlScreen(),
          binding: RobotControlBinding(),
        ),
      ];
}
