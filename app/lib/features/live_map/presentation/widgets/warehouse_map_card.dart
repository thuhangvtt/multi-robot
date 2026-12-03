import 'dart:typed_data';

import 'package:flutter/material.dart';

import '../../../../core/models/goal_model.dart';
import '../../../../core/models/pallet_model.dart';
import '../../../../core/models/robot_model.dart';
import '../../../../widgets/app_color.dart';
import '../../../../widgets/app_section_card.dart';
import '../../../../widgets/app_typography.dart';
import 'warehouse_map_painter.dart';

class WarehouseMapCard extends StatefulWidget {
  const WarehouseMapCard({
    super.key,
    required this.showCamera,
    required this.hasTrails,
    required this.sandboxWidth,
    required this.sandboxHeight,
    required this.aspectRatio,
    required this.cameraJpeg,
    required this.robots,
    required this.pallets,
    required this.goals,
    required this.trails,
    required this.onToggleCamera,
    required this.onClearTrails,
  });

  final bool showCamera;
  final bool hasTrails;
  final double sandboxWidth;
  final double sandboxHeight;
  final double aspectRatio;
  final Uint8List? cameraJpeg;
  final List<RobotModel> robots;
  final List<PalletModel> pallets;
  final List<GoalModel> goals;
  final Map<int, List<Offset>> trails;
  final ValueChanged<bool> onToggleCamera;
  final VoidCallback onClearTrails;

  @override
  State<WarehouseMapCard> createState() => _WarehouseMapCardState();
}

class _WarehouseMapCardState extends State<WarehouseMapCard> {
  final TransformationController _transformController = TransformationController();
  double _zoomScale = 1.0;

  @override
  void initState() {
    super.initState();
    _transformController.addListener(_handleTransformChanged);
  }

  @override
  void dispose() {
    _transformController.removeListener(_handleTransformChanged);
    _transformController.dispose();
    super.dispose();
  }

  void _handleTransformChanged() {
    final scale = _transformController.value.getMaxScaleOnAxis();
    if ((scale - _zoomScale).abs() > 0.02) {
      setState(() {
        _zoomScale = scale;
      });
    }
  }

  void _resetZoom() {
    _transformController.value = Matrix4.identity();
  }

  @override
  Widget build(BuildContext context) {
    return AppSectionCard(
      padding: const EdgeInsets.all(14),
      headerSpacing: 10,
      icon: Icons.map_outlined,
      title: widget.showCamera
          ? 'Ảnh Camera trực tiếp'
          : 'Bản đồ kho 2D (${widget.sandboxWidth.toInt()}×${widget.sandboxHeight.toInt()} mm)',
      trailing: Row(
        mainAxisSize: MainAxisSize.min,
        children: [
          if (!widget.showCamera)
            TextButton.icon(
              onPressed: widget.hasTrails ? widget.onClearTrails : null,
              style: TextButton.styleFrom(
                padding: const EdgeInsets.symmetric(horizontal: 8),
                visualDensity: VisualDensity.compact,
              ),
              icon: const Icon(Icons.cleaning_services_outlined, size: 15),
              label: const Text('Xóa vệt', style: AppTypography.tinyBold),
            ),
          const Text('Camera', style: AppTypography.captionSub),
          const SizedBox(width: 4),
          Switch.adaptive(
            value: widget.showCamera,
            activeTrackColor: AppColor.primaryLight,
            onChanged: widget.onToggleCamera,
          ),
        ],
      ),
      child: Column(
        crossAxisAlignment: CrossAxisAlignment.start,
        children: [
          AspectRatio(
            aspectRatio: widget.aspectRatio,
            child: ClipRRect(
              borderRadius: BorderRadius.circular(14),
              child: widget.showCamera ? _buildCameraView() : _buildVectorMap(),
            ),
          ),
          const SizedBox(height: 10),
          const Wrap(
            spacing: 14,
            runSpacing: 6,
            children: [
              _LegendSwatch(
                color: AppColor.robot1,
                icon: Icons.precision_manufacturing_outlined,
                label: 'Xe nâng & càng',
              ),
              _LegendSwatch(
                color: AppColor.pallet,
                icon: Icons.inventory_2_outlined,
                label: 'Pallet & hướng vào',
              ),
              _LegendSwatch(
                color: AppColor.primaryLight,
                icon: Icons.crop_free,
                label: 'Kệ trả (G)',
              ),
              _LegendSwatch(
                color: AppColor.robot2,
                icon: Icons.route_outlined,
                label: 'Quỹ đạo 4D',
              ),
              _LegendSwatch(
                color: AppColor.warning,
                icon: Icons.pause_circle_outline,
                label: 'Nhường / Cảnh báo',
              ),
            ],
          ),
        ],
      ),
    );
  }

  Widget _buildCameraView() {
    final bytes = widget.cameraJpeg;
    if (bytes == null) {
      return Container(
        color: AppColor.bgDark,
        alignment: Alignment.center,
        child: const Column(
          mainAxisSize: MainAxisSize.min,
          children: [
            CircularProgressIndicator(color: AppColor.primaryLight),
            SizedBox(height: 10),
            Text(
              'Đang tải khung hình (~3 FPS)...',
              style: AppTypography.captionOnColor,
            ),
          ],
        ),
      );
    }
    return Container(
      color: AppColor.black,
      child: Image.memory(bytes, gaplessPlayback: true, fit: BoxFit.contain),
    );
  }

  Widget _buildVectorMap() {
    final isZoomed = _zoomScale > 1.05;
    return Container(
      decoration: BoxDecoration(
        color: AppColor.mapSurface,
        borderRadius: BorderRadius.circular(14),
        border: Border.all(color: AppColor.borderDefault),
      ),
      child: Stack(
        fit: StackFit.expand,
        children: [
          InteractiveViewer(
            transformationController: _transformController,
            minScale: 1.0,
            maxScale: 3.5,
            boundaryMargin: const EdgeInsets.all(24),
            child: CustomPaint(
              painter: WarehouseMapPainter(
                widthMm: widget.sandboxWidth,
                heightMm: widget.sandboxHeight,
                robots: widget.robots,
                pallets: widget.pallets,
                goals: widget.goals,
                trails: widget.trails,
              ),
              child: const SizedBox.expand(),
            ),
          ),
          Positioned(
            right: 8,
            top: 8,
            child: Container(
              padding: const EdgeInsets.symmetric(horizontal: 8, vertical: 3),
              decoration: BoxDecoration(
                color: AppColor.white.withValues(alpha: 0.9),
                borderRadius: BorderRadius.circular(999),
                border: Border.all(
                  color: AppColor.mapBorder.withValues(alpha: 0.25),
                ),
              ),
              child: Text(
                isZoomed ? '${_zoomScale.toStringAsFixed(1)}×' : 'Phóng to bằng 2 ngón',
                style: AppTypography.tinyBold.copyWith(
                  color: AppColor.mapRulerText,
                  fontSize: 10,
                ),
              ),
            ),
          ),
          if (isZoomed)
            Positioned(
              right: 8,
              bottom: 8,
              child: Material(
                color: AppColor.white.withValues(alpha: 0.94),
                elevation: 2,
                borderRadius: BorderRadius.circular(999),
                child: InkWell(
                  onTap: _resetZoom,
                  borderRadius: BorderRadius.circular(999),
                  child: Padding(
                    padding: const EdgeInsets.symmetric(horizontal: 10, vertical: 5),
                    child: Row(
                      mainAxisSize: MainAxisSize.min,
                      children: [
                        const Icon(
                          Icons.center_focus_strong_outlined,
                          size: 14,
                          color: AppColor.primaryDark,
                        ),
                        const SizedBox(width: 4),
                        Text(
                          'Thu gọn',
                          style: AppTypography.tinyBold.copyWith(
                            color: AppColor.primaryDark,
                          ),
                        ),
                      ],
                    ),
                  ),
                ),
              ),
            ),
        ],
      ),
    );
  }
}

class _LegendSwatch extends StatelessWidget {
  const _LegendSwatch({
    required this.color,
    required this.icon,
    required this.label,
  });

  final Color color;
  final IconData icon;
  final String label;

  @override
  Widget build(BuildContext context) {
    return Row(
      mainAxisSize: MainAxisSize.min,
      children: [
        Container(
          padding: const EdgeInsets.all(3),
          decoration: BoxDecoration(
            color: color.withValues(alpha: 0.14),
            borderRadius: BorderRadius.circular(5),
            border: Border.all(color: color.withValues(alpha: 0.4)),
          ),
          child: Icon(icon, size: 11, color: color),
        ),
        const SizedBox(width: 5),
        Text(label, style: AppTypography.captionSub),
      ],
    );
  }
}
