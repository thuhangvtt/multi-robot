import 'package:flutter/material.dart';
import 'package:get/get.dart';

import '../../../widgets/app_color.dart';
import '../../../widgets/app_typography.dart';
import '../domain/splash_controller.dart';

class SplashScreen extends GetView<SplashController> {
  const SplashScreen({super.key});

  @override
  Widget build(BuildContext context) {
    return Scaffold(
      body: Container(
        width: double.infinity,
        decoration: const BoxDecoration(
          gradient: LinearGradient(
            begin: Alignment.topCenter,
            end: Alignment.bottomCenter,
            colors: [
              AppColor.splashBgStart,
              AppColor.splashBgMid,
              AppColor.splashBgEnd,
            ],
          ),
        ),
        child: SafeArea(
          child: Padding(
            padding: const EdgeInsets.symmetric(horizontal: 24, vertical: 20),
            child: Column(
              children: [
                const Spacer(),
                Obx(() {
                  final visible = controller.ready.value;
                  return AnimatedOpacity(
                    opacity: visible ? 1.0 : 0.0,
                    duration: const Duration(milliseconds: 550),
                    curve: Curves.easeOutCubic,
                    child: AnimatedScale(
                      scale: visible ? 1.0 : 0.88,
                      duration: const Duration(milliseconds: 550),
                      curve: Curves.easeOutCubic,
                      child: Column(
                        mainAxisSize: MainAxisSize.min,
                        children: [
                          Container(
                            decoration: BoxDecoration(
                              borderRadius: BorderRadius.circular(30),
                              border: Border.all(
                                color: AppColor.splashBorder,
                                width: 1.5,
                              ),
                              boxShadow: [
                                BoxShadow(
                                  color: AppColor.primaryLight
                                      .withValues(alpha: 0.28),
                                  blurRadius: 32,
                                  spreadRadius: 2,
                                  offset: const Offset(0, 10),
                                ),
                              ],
                            ),
                            child: ClipRRect(
                              borderRadius: BorderRadius.circular(28),
                              child: Image.asset(
                                'assets/images/app_logo.png',
                                width: 136,
                                height: 136,
                                fit: BoxFit.cover,
                              ),
                            ),
                          ),
                          const SizedBox(height: 24),
                          const Text(
                            'WAREHOUSE FMS',
                            style: AppTypography.splashTitle,
                            textAlign: TextAlign.center,
                          ),
                          const SizedBox(height: 8),
                          const Text(
                            'Hệ thống điều phối đa robot kho tự hành',
                            style: AppTypography.bodySmallSubOnColor,
                            textAlign: TextAlign.center,
                          ),
                          const SizedBox(height: 32),
                          SizedBox(
                            width: 160,
                            child: ClipRRect(
                              borderRadius: BorderRadius.circular(99),
                              child: const LinearProgressIndicator(
                                minHeight: 4,
                                backgroundColor: AppColor.splashTrack,
                                color: AppColor.primaryLight,
                              ),
                            ),
                          ),
                          const SizedBox(height: 12),
                          Text(
                            controller.statusText.value,
                            style: AppTypography.captionSubOnColor,
                          ),
                        ],
                      ),
                    ),
                  );
                }),
                const Spacer(),
                const Text(
                  'Multi-Robot Autonomous Logistics',
                  style: AppTypography.tinySubOnColor,
                ),
              ],
            ),
          ),
        ),
      ),
    );
  }
}
