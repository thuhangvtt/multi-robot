import 'dart:async';

import 'package:flutter/material.dart';
import 'package:get/get.dart';

import '../../../core/constants/warehouse_constants.dart';
import '../data/robot_api.dart';

class RobotController extends GetxController {
  RobotController({String initialHost = WarehouseConstants.defaultEspHost}) {
    host.value = initialHost;
    _api = RobotApi(initialHost);
  }

  late RobotApi _api;
  late final TextEditingController hostTextController;
  Timer? _driveTimer;
  Timer? _statusTimer;
  bool _sending = false;
  bool _disposed = false;
  int _generation = 0;

  final host = WarehouseConstants.defaultEspHost.obs;
  final online = false.obs;
  final straight = true.obs;
  final speed = 5.obs;
  final servoA = 0.obs;
  final servoB = 0.obs;
  final message = 'Chưa kết nối'.obs;
  final status = <String, dynamic>{}.obs;

  String get leftMotorLabel => status['motorLeft']?.toString() ?? '--';
  String get rightMotorLabel => status['motorRight']?.toString() ?? '--';
  String get yawLabel => status['yaw']?.toString() ?? '--';
  String get gzLabel => status['gz']?.toString() ?? '--';
  String get imuLabel {
    final imuReady = status['imuReady'];
    if (imuReady == null) return '--';
    return imuReady == 1 ? 'OK' : 'ERR';
  }

  String get modeLabel => status['mode']?.toString() ?? '--';
  bool get hasFault => status['fault'] == 1;
  bool get timedOut => status['timedOut'] == true;

  @override
  void onInit() {
    super.onInit();
    hostTextController = TextEditingController(text: host.value);
    _statusTimer = Timer.periodic(
      const Duration(seconds: 3),
      (_) => refreshStatus(),
    );
  }

  void setHost(String value) {
    ++_generation;
    final hadActiveDrive = _driveTimer != null;
    _driveTimer?.cancel();
    final previous = _api;
    if (hadActiveDrive) {
      unawaited(
        previous.emergencyStop().catchError((Object _) {}).whenComplete(previous.close),
      );
    } else {
      previous.close();
    }
    _driveTimer = null;
    final next = value.trim();
    host.value = next;
    _api = RobotApi(next);
    online.value = false;
  }

  Future<void> send(Map<String, String> parameters, {String? success}) async {
    if (_sending || _disposed) return;
    _sending = true;
    try {
      await _api.sendCommand(parameters);
      online.value = true;
      message.value = success ?? 'Đã gửi lệnh';
    } catch (error) {
      _driveTimer?.cancel();
      message.value = 'Lệnh thất bại: $error';
      online.value = false;
      try {
        await _api.emergencyStop();
      } catch (_) {
        // Watchdog fallback on firmware
      }
    } finally {
      _sending = false;
    }
  }

  Future<void> refreshStatus() async {
    if (_disposed) return;
    try {
      final fetched = await _api.fetchStatus();
      status.assignAll(fetched);
      online.value = fetched.containsKey('robotId');
      message.value = 'Robot online (HTTP)';
    } catch (_) {
      online.value = false;
    }
  }

  void startDrive(int left, int right) {
    _driveTimer?.cancel();
    final generation = ++_generation;
    void drive() {
      if (generation == _generation && !_disposed) {
        final s = speed.value;
        send({'l': '${90 + left * s}', 'r': '${90 + right * s}'});
      }
    }

    drive();
    _driveTimer = Timer.periodic(
      const Duration(milliseconds: 150),
      (_) => drive(),
    );
  }

  void stopDrive() {
    ++_generation;
    _driveTimer?.cancel();
    _driveTimer = null;
    if (!_disposed) {
      unawaited(_stopAfterPendingSend());
    }
  }

  Future<void> _stopAfterPendingSend() async {
    while (_sending && !_disposed) {
      await Future<void>.delayed(const Duration(milliseconds: 10));
    }
    if (!_disposed) {
      await _neutral();
    }
  }

  Future<void> _neutral() async {
    try {
      await _api.sendCommand({'l': '90', 'r': '90'});
    } catch (_) {
      try {
        await _api.emergencyStop();
      } catch (_) {}
    }
  }

  Future<void> emergencyStop() async {
    ++_generation;
    _driveTimer?.cancel();
    try {
      while (_sending && !_disposed) {
        await Future<void>.delayed(const Duration(milliseconds: 10));
      }
      await _api.emergencyStop();
      message.value = 'Đã dừng robot';
    } catch (error) {
      message.value = 'Chưa xác nhận STOP: $error';
    }
  }

  void updateSpeed(int value) => speed.value = value.clamp(1, 15);

  void updateServoA(int value) {
    servoA.value = value;
    send({'servo_a': '$value', 'servo_b': '${servoB.value}'});
  }

  void updateServoB(int value) {
    servoB.value = value;
    send({'servo_a': '${servoA.value}', 'servo_b': '$value'});
  }

  void setStraight(bool value) {
    straight.value = value;
    send({'stabilizer': value ? '1' : '0'});
  }

  Future<void> resetYaw() => send({'zero_yaw': '1'}, success: 'Đã đặt lại yaw');

  Future<void> triggerPalletAction(int action) => send(
        {'action': '$action'},
        success: action == 1 ? 'Đang nâng pallet' : 'Đang hạ pallet',
      );

  void selectRobotByLastOctet(int lastOctet) {
    final parts = hostTextController.text.trim().split('.');
    final prefix = (parts.length == 4)
        ? '${parts[0]}.${parts[1]}.${parts[2]}'
        : WarehouseConstants.defaultEspPrefix;
    final ip = '$prefix.$lastOctet';
    hostTextController.text = ip;
    setHost(ip);
    refreshStatus();
  }

  @override
  void onClose() {
    _disposed = true;
    ++_generation;
    _driveTimer?.cancel();
    _driveTimer = null;
    _statusTimer?.cancel();
    _statusTimer = null;
    hostTextController.dispose();
    _api.close();
    super.onClose();
  }
}
