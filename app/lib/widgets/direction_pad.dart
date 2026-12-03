import 'package:flutter/material.dart';

import 'app_color.dart';
import 'app_typography.dart';

class DirectionPad extends StatelessWidget {
  const DirectionPad({
    super.key,
    required this.enabled,
    required this.onForwardDown,
    required this.onBackwardDown,
    required this.onLeftDown,
    required this.onRightDown,
    required this.onRelease,
    required this.onStop,
    this.buttonWidth = 78,
    this.buttonHeight = 60,
    this.iconSize = 24,
    this.horizontalGap = 10,
    this.borderRadius = 14,
  });

  final bool enabled;
  final VoidCallback onForwardDown;
  final VoidCallback onBackwardDown;
  final VoidCallback onLeftDown;
  final VoidCallback onRightDown;
  final VoidCallback onRelease;
  final VoidCallback onStop;
  final double buttonWidth;
  final double buttonHeight;
  final double iconSize;
  final double horizontalGap;
  final double borderRadius;

  @override
  Widget build(BuildContext context) {
    return Center(
      child: Column(
        children: [
          _HoldDirectionButton(
            icon: Icons.keyboard_arrow_up,
            label: 'TIẾN',
            enabled: enabled,
            onDown: onForwardDown,
            onRelease: onRelease,
            width: buttonWidth,
            height: buttonHeight,
            iconSize: iconSize,
            borderRadius: borderRadius,
          ),
          const SizedBox(height: 8),
          Row(
            mainAxisAlignment: MainAxisAlignment.center,
            children: [
              _HoldDirectionButton(
                icon: Icons.keyboard_arrow_left,
                label: 'TRÁI',
                enabled: enabled,
                onDown: onLeftDown,
                onRelease: onRelease,
                width: buttonWidth,
                height: buttonHeight,
                iconSize: iconSize,
                borderRadius: borderRadius,
              ),
              SizedBox(width: horizontalGap),
              GestureDetector(
                onTap: enabled ? onStop : null,
                child: Container(
                  width: buttonWidth,
                  height: buttonHeight,
                  decoration: BoxDecoration(
                    color: enabled ? AppColor.errorDark : AppColor.textHint,
                    borderRadius: BorderRadius.circular(borderRadius),
                  ),
                  child: Column(
                    mainAxisAlignment: MainAxisAlignment.center,
                    children: [
                      Icon(Icons.stop, color: AppColor.textOnColor, size: iconSize),
                      const Text('DỪNG', style: AppTypography.tinyBoldOnColor),
                    ],
                  ),
                ),
              ),
              SizedBox(width: horizontalGap),
              _HoldDirectionButton(
                icon: Icons.keyboard_arrow_right,
                label: 'PHẢI',
                enabled: enabled,
                onDown: onRightDown,
                onRelease: onRelease,
                width: buttonWidth,
                height: buttonHeight,
                iconSize: iconSize,
                borderRadius: borderRadius,
              ),
            ],
          ),
          const SizedBox(height: 8),
          _HoldDirectionButton(
            icon: Icons.keyboard_arrow_down,
            label: 'LÙI',
            enabled: enabled,
            onDown: onBackwardDown,
            onRelease: onRelease,
            width: buttonWidth,
            height: buttonHeight,
            iconSize: iconSize,
            borderRadius: borderRadius,
          ),
        ],
      ),
    );
  }
}

class _HoldDirectionButton extends StatelessWidget {
  const _HoldDirectionButton({
    required this.icon,
    required this.label,
    required this.enabled,
    required this.onDown,
    required this.onRelease,
    required this.width,
    required this.height,
    required this.iconSize,
    required this.borderRadius,
  });

  final IconData icon;
  final String label;
  final bool enabled;
  final VoidCallback onDown;
  final VoidCallback onRelease;
  final double width;
  final double height;
  final double iconSize;
  final double borderRadius;

  @override
  Widget build(BuildContext context) {
    return GestureDetector(
      onTapDown: enabled ? (_) => onDown() : null,
      onTapUp: enabled ? (_) => onRelease() : null,
      onTapCancel: enabled ? onRelease : null,
      child: Container(
        width: width,
        height: height,
        decoration: BoxDecoration(
          color: enabled ? AppColor.primarySurface : AppColor.bgField,
          borderRadius: BorderRadius.circular(borderRadius),
          border: Border.all(
            color: enabled ? AppColor.primaryLight : AppColor.borderDefault,
          ),
        ),
        child: Column(
          mainAxisAlignment: MainAxisAlignment.center,
          children: [
            Icon(
              icon,
              color: enabled ? AppColor.primaryDark : AppColor.textHint,
              size: iconSize,
            ),
            Text(
              label,
              style: AppTypography.tinyBold.copyWith(
                color: enabled ? AppColor.textPrimary : AppColor.textHint,
              ),
            ),
          ],
        ),
      ),
    );
  }
}
