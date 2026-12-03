import 'package:get/get.dart';

import '../../../core/controllers/warehouse_controller.dart';
import '../presentation/widgets/server_config_dialog.dart';

class ShellController extends GetxController {
  ShellController({WarehouseController? warehouse})
      : _warehouseOverride = warehouse;

  final WarehouseController? _warehouseOverride;
  WarehouseController get _warehouse =>
      _warehouseOverride ?? Get.find<WarehouseController>();

  final tabIndex = 0.obs;

  String get host => _warehouse.host.value;
  int get port => _warehouse.port.value;
  bool get connected => _warehouse.connected.value;
  String get serverState => _warehouse.serverState.value;
  String get mode => _warehouse.mode.value;
  bool get discovering => _warehouse.discovering.value;
  String? get errorBanner => _warehouse.errorBanner.value;
  String? get feedbackMessage => _warehouse.feedbackMessage.value;

  void setTabIndex(int idx) => tabIndex.value = idx;

  void clearFeedback() => _warehouse.clearFeedback();

  Future<bool> autoDiscover() => _warehouse.autoDiscover();

  Future<void> openServerConfigDialog() async {
    final result = await Get.dialog<({bool discover, String host, int port})>(
      ServerConfigDialog(
        initialHost: _warehouse.host.value,
        initialPort: _warehouse.port.value,
      ),
    );

    if (result == null) return;
    if (result.discover) {
      await _warehouse.autoDiscover();
    } else if (result.host.isNotEmpty) {
      await _warehouse.connectTo(result.host, nextPort: result.port);
    }
  }
}
