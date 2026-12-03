import '../constants/warehouse_constants.dart';
import 'event_log_model.dart';
import 'goal_model.dart';
import 'order_model.dart';
import 'pallet_model.dart';
import 'robot_model.dart';

class WarehouseSnapshot {
  const WarehouseSnapshot({
    this.mode = 'real',
    this.serverState = 'RUNNING',
    this.autoDispatch = true,
    this.paused = false,
    this.fps = 0.0,
    this.visionLatencyMs,
    this.controlLatencyMs,
    this.sandboxWidthMm = WarehouseConstants.defaultSandboxWidthMm,
    this.sandboxHeightMm = WarehouseConstants.defaultSandboxHeightMm,
    this.robots = const [],
    this.pallets = const [],
    this.goals = const [],
    this.orders = const [],
    this.orderCounts = const OrderCounts(),
    this.events = const [],
  });

  final String mode;
  final String serverState;
  final bool autoDispatch;
  final bool paused;
  final double fps;
  final double? visionLatencyMs;
  final double? controlLatencyMs;
  final double sandboxWidthMm;
  final double sandboxHeightMm;
  final List<RobotModel> robots;
  final List<PalletModel> pallets;
  final List<GoalModel> goals;
  final List<OrderModel> orders;
  final OrderCounts orderCounts;
  final List<EventLogModel> events;

  factory WarehouseSnapshot.fromJson(Map<String, dynamic> json) {
    final sandbox = json['sandbox'] as Map<String, dynamic>?;
    final ord = json['orders'] as Map<String, dynamic>?;

    return WarehouseSnapshot(
      mode: json['mode']?.toString() ?? 'real',
      serverState: json['server_state']?.toString() ?? 'RUNNING',
      autoDispatch: json['auto_dispatch'] == true,
      paused: json['paused'] == true,
      fps: (json['fps'] as num?)?.toDouble() ?? 0.0,
      visionLatencyMs: (json['vision_latency_ms'] as num?)?.toDouble(),
      controlLatencyMs: (json['control_latency_ms'] as num?)?.toDouble(),
      sandboxWidthMm: (sandbox?['width_mm'] as num?)?.toDouble() ??
          WarehouseConstants.defaultSandboxWidthMm,
      sandboxHeightMm: (sandbox?['height_mm'] as num?)?.toDouble() ??
          WarehouseConstants.defaultSandboxHeightMm,
      robots: _parseList(json['robots'], RobotModel.fromJson),
      pallets: _parseList(json['pallets'], PalletModel.fromJson),
      goals: _parseList(json['goals'], GoalModel.fromJson),
      orders: _parseList(ord?['tasks'], OrderModel.fromJson),
      orderCounts: OrderCounts.fromJson(ord?['counts'] as Map<String, dynamic>?),
      events: _parseList(json['events'], EventLogModel.fromJson),
    );
  }

  static List<T> _parseList<T>(
    dynamic raw,
    T Function(Map<String, dynamic>) builder,
  ) {
    if (raw is! List) return const [];
    return raw.whereType<Map<String, dynamic>>().map(builder).toList();
  }
}
