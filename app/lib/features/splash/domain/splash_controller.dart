import 'dart:async';

import 'package:flutter/widgets.dart';
import 'package:get/get.dart';

import '../../../routes/app_routes.dart';

class SplashController extends GetxController {
  SplashController({this.delay = const Duration(milliseconds: 1800)});

  final Duration delay;
  Timer? _navTimer;

  final ready = false.obs;
  final statusText = 'Đang khởi động hệ thống...'.obs;

  @override
  void onInit() {
    super.onInit();
    WidgetsBinding.instance.addPostFrameCallback((_) {
      if (!isClosed) ready.value = true;
    });
    _navTimer = Timer(delay, _goToWarehouse);
  }

  void _goToWarehouse() {
    if (isClosed) return;
    Get.offAllNamed<void>(AppRoutes.warehouse);
  }

  @override
  void onClose() {
    _navTimer?.cancel();
    _navTimer = null;
    super.onClose();
  }
}
