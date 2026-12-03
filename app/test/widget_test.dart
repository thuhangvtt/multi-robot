import 'package:flutter/material.dart';
import 'package:flutter_test/flutter_test.dart';
import 'package:get/get.dart';

import 'package:app/core/controllers/warehouse_controller.dart';
import 'package:app/core/models/goal_model.dart';
import 'package:app/core/models/pallet_model.dart';
import 'package:app/core/models/pose_2d.dart';
import 'package:app/core/models/robot_model.dart';
import 'package:app/core/models/warehouse_snapshot.dart';
import 'package:app/features/fleet/domain/fleet_controller.dart';
import 'package:app/features/live_map/domain/live_map_controller.dart';
import 'package:app/features/live_map/presentation/widgets/warehouse_map_card.dart';
import 'package:app/features/orders/domain/orders_controller.dart';
import 'package:app/features/shell/domain/shell_controller.dart';
import 'package:app/features/splash/domain/splash_controller.dart';
import 'package:app/main.dart';
import 'package:app/routes/app_routes.dart';

void main() {
  test('WarehouseSnapshot.fromJson parses full server state payload cleanly', () {
    final snap = WarehouseSnapshot.fromJson({
      'mode': 'sim',
      'server_state': 'RUNNING',
      'auto_dispatch': false,
      'paused': true,
      'fps': 29.4,
      'vision_latency_ms': 14.2,
      'sandbox': {'width_mm': 2200, 'height_mm': 1600},
      'robots': [
        {
          'hw_id': 1,
          'fid_id': 0,
          'state': 'DRIVING_TO_GOAL',
          'visible': true,
          'busy': true,
          'disabled': false,
          'manual': false,
          'paused_marker': false,
          'yield_collision': false,
          'reconnecting': false,
          'pose': [450.0, 620.0, 1.57],
          'cmd_vw': [65.0, -10.0],
          'wp_idx': 2,
          'total_wp': 5,
          'assigned_pallet': 11,
          'assigned_goal': 2,
          'rtt_ms': 18,
          'imu_yaw': 90,
          'imu_gz': -1.2,
          'path': [
            [450.0, 620.0],
            [800.0, 620.0],
          ],
        },
      ],
      'pallets': [
        {
          'id': 11,
          'state': 'PENDING',
          'pose': [300, 400, 0],
          'dock_pose': [220, 400, 0],
        },
      ],
      'goals': [
        {
          'id': 2,
          'occupied': false,
          'pose': [1700, 900, 0],
          'dock_pose': [1580, 900, 0],
        },
      ],
      'orders': {
        'counts': {'pending': 1, 'assigned': 2, 'delivered': 3, 'failed': 0},
        'tasks': [
          {
            'pallet_id': 11,
            'goal_id': 2,
            'robot_id': 1,
            'state': 'ASSIGNED',
            'manual': true,
            'requeues': 1,
          },
        ],
      },
      'events': [
        {'ts': '12.4', 'level': 'info', 'msg': 'Assigned P11 -> G2'},
      ],
    });

    expect(snap.mode, 'sim');
    expect(snap.serverState, 'RUNNING');
    expect(snap.autoDispatch, isFalse);
    expect(snap.paused, isTrue);
    expect(snap.sandboxWidthMm, 2200);
    expect(snap.sandboxHeightMm, 1600);
    expect(snap.robots.single.hwId, 1);
    expect(snap.robots.single.pose?.x, 450.0);
    expect(snap.robots.single.path.length, 2);
    expect(snap.pallets.single.isAvailable, isTrue);
    expect(snap.goals.single.dockPose?.x, 1580);
    expect(snap.orders.single.requeues, 1);
    expect(snap.orderCounts.delivered, 3);
    expect(snap.events.single.msg, 'Assigned P11 -> G2');
  });

  testWidgets('SplashScreen renders branding and auto-navigates to WarehouseShellScreen',
      (WidgetTester tester) async {
    addTearDown(Get.reset);
    tester.view.physicalSize = const Size(430, 932);
    tester.view.devicePixelRatio = 1.0;
    addTearDown(() {
      tester.view.resetPhysicalSize();
      tester.view.resetDevicePixelRatio();
    });

    await tester.pumpWidget(
      const RobotControlApp(
        startPolling: false,
        splashDelay: Duration(milliseconds: 300),
      ),
    );
    await tester.pump();

    expect(Get.isRegistered<SplashController>(), isTrue);
    expect(find.text('WAREHOUSE FMS'), findsOneWidget);
    expect(find.text('Hệ thống điều phối đa robot kho tự hành'), findsOneWidget);

    await tester.pump(const Duration(milliseconds: 350));
    await tester.pumpAndSettle();

    expect(Get.isRegistered<WarehouseController>(), isTrue);
    expect(find.text('Bản đồ'), findsOneWidget);
    expect(find.text('Hệ thống điều phối đa robot kho tự hành'), findsNothing);
  });

  testWidgets('GetX warehouse shell registers controllers and switches 3 tabs',
      (WidgetTester tester) async {
    addTearDown(Get.reset);
    tester.view.physicalSize = const Size(430, 932);
    tester.view.devicePixelRatio = 1.0;
    addTearDown(() {
      tester.view.resetPhysicalSize();
      tester.view.resetDevicePixelRatio();
    });

    await tester.pumpWidget(
      const RobotControlApp(
        startPolling: false,
        initialRoute: AppRoutes.warehouse,
      ),
    );

    expect(Get.isRegistered<WarehouseController>(), isTrue);
    expect(Get.isRegistered<ShellController>(), isTrue);
    expect(Get.isRegistered<LiveMapController>(), isTrue);
    expect(find.text('WAREHOUSE FMS'), findsOneWidget);
    expect(find.text('Bản đồ'), findsOneWidget);
    expect(find.text('Đơn hàng'), findsOneWidget);
    expect(find.text('Đội xe'), findsOneWidget);
    expect(find.text('DỪNG KHẨN CẤP (E-STOP)'), findsOneWidget);
    expect(find.text('Xóa vệt'), findsOneWidget);

    await tester.tap(find.text('Đơn hàng'));
    await tester.pumpAndSettle();
    expect(Get.isRegistered<OrdersController>(), isTrue);
    expect(find.text('Điều phối đơn hàng kho'), findsOneWidget);
    expect(find.text('Giao việc ngay (Tự chọn xe rảnh)'), findsOneWidget);

    await tester.tap(find.text('Đội xe'));
    await tester.pumpAndSettle();
    expect(Get.isRegistered<FleetController>(), isTrue);
    expect(find.text('Điều khiển tay (Qua Server)'), findsOneWidget);
    expect(find.text('R1 (ID 0)'), findsOneWidget);
    expect(find.text('W xoay'), findsOneWidget);
    expect(find.text('Nâng pallet (1.5s)'), findsOneWidget);
  });

  testWidgets(
      'Get.dialog server settings supports IP/Port, preset chip and clean close',
      (WidgetTester tester) async {
    addTearDown(Get.reset);
    tester.view.physicalSize = const Size(430, 932);
    tester.view.devicePixelRatio = 1.0;
    addTearDown(() {
      tester.view.resetPhysicalSize();
      tester.view.resetDevicePixelRatio();
    });

    await tester.pumpWidget(
      const RobotControlApp(
        startPolling: false,
        initialRoute: AppRoutes.warehouse,
      ),
    );
    await tester.tap(find.byTooltip('Cấu hình IP Server'));
    await tester.pumpAndSettle();

    expect(find.text('Kết nối Server Python'), findsOneWidget);
    expect(find.text('Địa chỉ IP Laptop'), findsOneWidget);
    expect(find.text('Cổng REST API (Port)'), findsOneWidget);
    expect(find.text('Hotspot Laptop: 192.168.137.1'), findsOneWidget);

    await tester.tap(find.text('Hotspot Laptop: 192.168.137.1'));
    await tester.pumpAndSettle();
    expect(find.text('192.168.137.1'), findsOneWidget);

    await tester.tap(find.text('Đóng'));
    await tester.pumpAndSettle();
    expect(find.text('Kết nối Server Python'), findsNothing);
  });

  testWidgets(
      'Get.toNamed navigates to direct ESP32 RobotControlScreen with binding and pops back cleanly',
      (WidgetTester tester) async {
    addTearDown(Get.reset);
    tester.view.physicalSize = const Size(430, 932);
    tester.view.devicePixelRatio = 1.0;
    addTearDown(() {
      tester.view.resetPhysicalSize();
      tester.view.resetDevicePixelRatio();
    });

    await tester.pumpWidget(
      const RobotControlApp(
        startPolling: false,
        initialRoute: AppRoutes.warehouse,
      ),
    );
    await tester.tap(find.text('Đội xe'));
    await tester.pumpAndSettle();

    await tester.tap(find.text('ESP32 trực tiếp'));
    await tester.pumpAndSettle();

    expect(find.text('R1 (.101)'), findsOneWidget);
    expect(find.text('R2 (.102)'), findsOneWidget);
    expect(find.text('R3 (.103)'), findsOneWidget);
    expect(find.text('Nâng pallet'), findsOneWidget);
    expect(find.text('Hạ pallet'), findsOneWidget);

    Get.back<void>();
    await tester.pumpAndSettle();
    expect(find.text('Điều khiển tay (Qua Server)'), findsOneWidget);
  });

  testWidgets('WarehouseMapCard renders upgraded 2D vector map cleanly',
      (WidgetTester tester) async {
    await tester.pumpWidget(
      MaterialApp(
        home: Scaffold(
          body: SingleChildScrollView(
            child: WarehouseMapCard(
              showCamera: false,
              hasTrails: true,
              sandboxWidth: 2000,
              sandboxHeight: 1500,
              aspectRatio: 4 / 3,
              cameraJpeg: null,
              robots: const [
                RobotModel(
                  hwId: 1,
                  fidId: 0,
                  state: 'DRIVING_TO_GOAL',
                  visible: true,
                  busy: true,
                  pose: Pose2D(x: 900, y: 700, theta: 0.4),
                  assignedPallet: 6,
                  assignedGoal: 9,
                  path: [
                    Offset(900, 700),
                    Offset(500, 700),
                    Offset(200, 600),
                  ],
                ),
                RobotModel(
                  hwId: 2,
                  fidId: 3,
                  state: 'DRIVING_TO_PALLET',
                  visible: true,
                  busy: true,
                  yieldCollision: true,
                  pose: Pose2D(x: 1300, y: 1050, theta: 3.1),
                  assignedPallet: 12,
                  assignedGoal: 11,
                ),
              ],
              pallets: const [
                PalletModel(
                  id: 12,
                  state: 'ASSIGNED',
                  pose: Pose2D(x: 600, y: 1100, theta: 0.0),
                  dockPose: Pose2D(x: 685, y: 1100, theta: 3.14),
                ),
                PalletModel(
                  id: 2,
                  state: 'DELIVERED',
                  pose: Pose2D(x: 150, y: 600, theta: 1.57),
                ),
              ],
              goals: const [
                GoalModel(
                  id: 9,
                  occupied: false,
                  pose: Pose2D(x: 30, y: 600, theta: 1.57),
                  dockPose: Pose2D(x: 125, y: 600, theta: 3.14),
                ),
                GoalModel(
                  id: 11,
                  occupied: true,
                  pose: Pose2D(x: 850, y: 30, theta: 0.0),
                  dockPose: Pose2D(x: 850, y: 125, theta: 1.57),
                ),
              ],
              trails: const {
                1: [Offset(1600, 700), Offset(1200, 700), Offset(900, 700)],
              },
              onToggleCamera: (_) {},
              onClearTrails: () {},
            ),
          ),
        ),
      ),
    );
    await tester.pumpAndSettle();

    expect(find.text('Xe nâng & càng'), findsOneWidget);
    expect(find.text('Quỹ đạo 4D'), findsOneWidget);
    expect(find.text('Phóng to bằng 2 ngón'), findsOneWidget);
    expect(tester.takeException(), isNull);
  });
}
