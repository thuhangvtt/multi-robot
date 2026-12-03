class EventLogModel {
  const EventLogModel({
    required this.ts,
    this.level = 'info',
    this.msg = '',
  });

  final String ts;
  final String level;
  final String msg;

  factory EventLogModel.fromJson(Map<String, dynamic> json) {
    return EventLogModel(
      ts: json['ts']?.toString() ?? '--',
      level: json['level']?.toString() ?? 'info',
      msg: json['msg']?.toString() ?? '',
    );
  }
}
