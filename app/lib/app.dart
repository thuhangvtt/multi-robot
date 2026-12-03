import 'package:flutter/material.dart';
import 'package:get/get.dart';

import 'routes/app_pages.dart';
import 'routes/app_routes.dart';
import 'widgets/app_theme.dart';

class RobotControlApp extends StatelessWidget {
  const RobotControlApp({
    super.key,
    this.startPolling = true,
    this.initialRoute = AppRoutes.splash,
    this.splashDelay = const Duration(milliseconds: 1800),
  });

  final bool startPolling;
  final String initialRoute;
  final Duration splashDelay;

  @override
  Widget build(BuildContext context) {
    return GetMaterialApp(
      title: 'Warehouse Multi-Robot',
      debugShowCheckedModeBanner: false,
      theme: AppTheme.light,
      initialRoute: initialRoute,
      getPages: AppPages.pages(
        startPolling: startPolling,
        splashDelay: splashDelay,
      ),
    );
  }
}
