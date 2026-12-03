class OrderModel {
  const OrderModel({
    required this.palletId,
    this.goalId,
    this.robotId,
    this.state = 'PENDING',
    this.manual = false,
    this.requeues = 0,
  });

  final int palletId;
  final int? goalId;
  final int? robotId;
  final String state;
  final bool manual;
  final int requeues;

  factory OrderModel.fromJson(Map<String, dynamic> json) {
    return OrderModel(
      palletId: (json['pallet_id'] as num?)?.toInt() ?? 0,
      goalId: (json['goal_id'] as num?)?.toInt(),
      robotId: (json['robot_id'] as num?)?.toInt(),
      state: json['state']?.toString() ?? 'PENDING',
      manual: json['manual'] == true,
      requeues: (json['requeues'] as num?)?.toInt() ?? 0,
    );
  }
}

class OrderCounts {
  const OrderCounts({
    this.pending = 0,
    this.assigned = 0,
    this.delivered = 0,
    this.failed = 0,
  });

  final int pending;
  final int assigned;
  final int delivered;
  final int failed;

  factory OrderCounts.fromJson(Map<String, dynamic>? json) {
    if (json == null) return const OrderCounts();
    return OrderCounts(
      pending: (json['pending'] as num?)?.toInt() ?? 0,
      assigned: (json['assigned'] as num?)?.toInt() ?? 0,
      delivered: (json['delivered'] as num?)?.toInt() ?? 0,
      failed: (json['failed'] as num?)?.toInt() ?? 0,
    );
  }
}
