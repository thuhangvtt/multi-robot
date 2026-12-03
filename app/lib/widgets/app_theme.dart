import 'package:flutter/material.dart';

import 'app_color.dart';
import 'app_typography.dart';

class AppTheme {
  AppTheme._();

  static ThemeData get light => ThemeData(
        colorScheme: ColorScheme.fromSeed(seedColor: AppColor.primaryLight),
        scaffoldBackgroundColor: AppColor.bgDefault,
        textTheme: const TextTheme(
          bodyLarge: AppTypography.body,
          bodyMedium: AppTypography.body,
          bodySmall: AppTypography.bodySmall,
          titleMedium: AppTypography.title,
        ),
        useMaterial3: true,
      );
}
