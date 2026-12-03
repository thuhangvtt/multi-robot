import 'dart:async';
import 'dart:typed_data';
import 'dart:ui';

import 'package:get/get.dart';

import '../api/warehouse_api.dart';
import '../constants/warehouse_constants.dart';
import '../models/event_log_model.dart';
import '../models/goal_model.dart';
import '../models/order_model.dart';
import '../models/pallet_model.dart';
import '../models/robot_model.dart';

class WarehouseController extends GetxController {
  WarehouseController({
    WarehouseApi? api,
    this.startPollingOnInit = true,
    this.autoDiscoverOnStart = false,
  }) : _api = api ?? WarehouseApi();

  final WarehouseApi _api;
  final bool startPollingOnInit;
  final bool autoDiscoverOnStart;

  Timer? _stateTimer;
  Timer? _cameraTimer;
  bool _pollingState = false;
  bool _pollingCam = false;
  bool _closed = false;

  final connected = false.obs;
  final discovering = false.obs;
  final showCamera = false.obs;
  final errorBanner = RxnString();
  final feedbackMessage = RxnString();
  final cameraJpeg = Rxn<Uint8List>();

  // Endpoint & live server snapshot fields
  final host = WarehouseConstants.defaultServerHost.obs;
  final port = WarehouseConstants.defaultServerPort.obs;
  final mode = 'real'.obs;
  final serverState = 'DISCONNECTED'.obs;
  final autoDispatch = true.obs;
  final paused = false.obs;
  final fps = 0.0.obs;
  final visLatMs = RxnDouble();
  final ctrlLatMs = RxnDouble();
  final sandboxWidth = WarehouseConstants.defaultSandboxWidthMm.obs;
  final sandboxHeight = WarehouseConstants.defaultSandboxHeightMm.obs;

  final robots = <RobotModel>[].obs;
  final pallets = <PalletModel>[].obs;
  final goals = <GoalModel>[].obs;
  final orders = <OrderModel>[].obs;
  final orderCounts = const OrderCounts().obs;
  final events = <EventLogModel>[].obs;
  final robotTrails = <int, List<Offset>>{}.obs;

  @override
  void onInit() {
    super.onInit();
    host.value = _api.host;
    port.value = _api.port;
    if (startPollingOnInit) {
      startPolling(autoDiscoverFirst: autoDiscoverOnStart);
    }
  }

  void startPolling({bool autoDiscoverFirst = false}) {
    _stateTimer?.cancel();
    _stateTimer = Timer.periodic(
      WarehouseConstants.statePollInterval,
      (_) => refreshState(),
    );
    if (autoDiscoverFirst) {
      unawaited(autoDiscover());
    } else {
      unawaited(refreshState());
    }
  }

  void setShowCamera(bool enabled) {
    if (showCamera.value == enabled) return;
    showCamera.value = enabled;
    _cameraTimer?.cancel();
    _cameraTimer = null;
    if (enabled) {
      unawaited(refreshCamera());
      _cameraTimer = Timer.periodic(
        WarehouseConstants.cameraPollInterval,
        (_) => refreshCamera(),
      );
    }
  }

  void clearTrails() => robotTrails.clear();

  void clearFeedback() => feedbackMessage.value = null;

  Future<void> connectTo(
    String nextHost, {
    int nextPort = WarehouseConstants.defaultServerPort,
  }) async {
    _api.updateEndpoint(nextHost, port: nextPort);
    host.value = _api.host;
    port.value = _api.port;
    errorBanner.value = null;
    feedbackMessage.value = 'Đang kết nối tới ${_api.host}:${_api.port}...';
    await refreshState();
  }

  Future<bool> autoDiscover() async {
    if (discovering.value) return false;
    discovering.value = true;
    errorBanner.value = null;
    try {
      final found = await _api.discoverServer();
      if (found != null) {
        _api.updateEndpoint(found.host, port: found.port);
        host.value = _api.host;
        port.value = _api.port;
        feedbackMessage.value =
            'Tìm thấy Server tại ${found.host}:${found.port}';
        await refreshState();
        return true;
      }
      feedbackMessage.value =
          'Không tự tìm thấy Server trên LAN — nhập IP laptop';
      return false;
    } finally {
      discovering.value = false;
    }
  }

  Future<void> refreshState() async {
    if (_pollingState || _closed) return;
    _pollingState = true;
    try {
      final snap = await _api.fetchState();
      connected.value = true;
      errorBanner.value = null;
      mode.value = snap.mode;
      serverState.value = snap.serverState;
      autoDispatch.value = snap.autoDispatch;
      paused.value = snap.paused;
      fps.value = snap.fps;
      visLatMs.value = snap.visionLatencyMs;
      ctrlLatMs.value = snap.controlLatencyMs;
      sandboxWidth.value = snap.sandboxWidthMm;
      sandboxHeight.value = snap.sandboxHeightMm;

      robots.assignAll(snap.robots);
      pallets.assignAll(snap.pallets);
      goals.assignAll(snap.goals);
      orders.assignAll(snap.orders);
      orderCounts.value = snap.orderCounts;
      events.assignAll(snap.events);

      for (final r in snap.robots) {
        final pose = r.pose;
        if (r.hwId > 0 && pose != null) {
          final pt = pose.offset;
          final list = robotTrails[r.hwId] ?? <Offset>[];
          if (list.isEmpty ||
              (list.last - pt).distance > WarehouseConstants.trailMinStepMm) {
            list.add(pt);
            if (list.length > WarehouseConstants.maxTrailPoints) {
              list.removeAt(0);
            }
            robotTrails[r.hwId] = List<Offset>.of(list);
          }
        }
      }
    } catch (_) {
      connected.value = false;
      serverState.value = 'DISCONNECTED';
      errorBanner.value = 'Chưa kết nối tới Server (${_api.host}:${_api.port})';
    } finally {
      _pollingState = false;
    }
  }

  Future<void> refreshCamera() async {
    if (_pollingCam || _closed || !showCamera.value || !connected.value) return;
    _pollingCam = true;
    try {
      final bytes = await _api.fetchCameraJpeg();
      if (bytes != null && bytes.isNotEmpty) {
        cameraJpeg.value = bytes;
      }
    } catch (_) {
    } finally {
      _pollingCam = false;
    }
  }

  Future<void> start({bool? auto}) => _runCommand(
        () => _api.start(autoDispatch: auto),
        'Đã kích hoạt hệ thống',
      );

  Future<void> togglePause() => paused.value
      ? _runCommand(_api.resume, 'Tiếp tục chạy')
      : _runCommand(_api.pause, 'Đã tạm dừng đội xe');

  Future<void> estop() =>
      _runCommand(_api.estop, 'ĐÃ DỪNG KHẨN CẤP (E-STOP)');

  Future<void> setAutoDispatch(bool enabled) => _runCommand(
        () => _api.setAutoDispatch(enabled),
        enabled
            ? 'Bật phân công tự động toàn kho'
            : 'Chuyển sang giao đơn thủ công',
      );

  Future<void> createOrder(int palletId, int goalId) => _runCommand(
        () => _api.createOrder(palletId, goalId),
        'Đã giao đơn Pallet P$palletId -> G$goalId',
      );

  Future<void> cancelOrder(int palletId) => _runCommand(
        () => _api.cancelOrder(palletId),
        'Đã hủy đơn Pallet P$palletId',
      );

  Future<void> setRobotDisabled(int hwId, bool disabled) => _runCommand(
        () => _api.setRobotDisabled(hwId, disabled),
        disabled ? 'R$hwId: Chuyển sang bảo trì' : 'R$hwId: Sẵn sàng nhận việc',
      );

  Future<void> setManualOverride(int hwId, bool enabled) => _runCommand(
        () => _api.sendManual(hwId, enabled: enabled),
        enabled ? 'R$hwId: Chế độ lái tay' : 'R$hwId: Chế độ tự động',
      );

  Future<void> sendManualDrive(
    int hwId,
    double v,
    double w, {
    int action = 0,
  }) =>
      _runCommand(
        () => _api.sendManual(hwId, enabled: true, v: v, w: w, action: action),
        null,
      );

  Future<void> _runCommand(
    Future<Map<String, dynamic>> Function() fn,
    String? okMsg,
  ) async {
    try {
      await fn();
      if (okMsg != null) feedbackMessage.value = okMsg;
      errorBanner.value = null;
      unawaited(refreshState());
    } catch (e) {
      feedbackMessage.value = e.toString().replaceFirst('Exception: ', '');
    }
  }

  @override
  void onClose() {
    _closed = true;
    _stateTimer?.cancel();
    _cameraTimer?.cancel();
    _api.close();
    super.onClose();
  }
}
