import 'dart:math' as math;

import 'package:flutter/material.dart';

import '../../../../core/models/goal_model.dart';
import '../../../../core/models/pallet_model.dart';
import '../../../../core/models/robot_model.dart';
import '../../../../core/utils/robot_formatters.dart';
import '../../../../widgets/app_color.dart';
import '../../../../widgets/app_typography.dart';

class WarehouseMapPainter extends CustomPainter {
  WarehouseMapPainter({
    required this.widthMm,
    required this.heightMm,
    required this.robots,
    required this.pallets,
    required this.goals,
    required this.trails,
    this.pulse = 0.0,
  });

  final double widthMm;
  final double heightMm;
  final List<RobotModel> robots;
  final List<PalletModel> pallets;
  final List<GoalModel> goals;
  final Map<int, List<Offset>> trails;
  final double pulse;

  static const double _leftPad = 24.0;
  static const double _topPad = 18.0;
  static const double _rightPad = 12.0;
  static const double _bottomPad = 14.0;

  Offset _toPx(double xMm, double yMm, Size size) {
    final w = math.max(1.0, size.width - _leftPad - _rightPad);
    final h = math.max(1.0, size.height - _topPad - _bottomPad);
    return Offset(
      _leftPad + (xMm / widthMm) * w,
      _topPad + (yMm / heightMm) * h,
    );
  }

  double _pxPerMm(Size size) {
    final w = math.max(1.0, size.width - _leftPad - _rightPad);
    final h = math.max(1.0, size.height - _topPad - _bottomPad);
    return math.min(w / widthMm, h / heightMm);
  }

  @override
  void paint(Canvas canvas, Size size) {
    final arenaRect = Rect.fromPoints(
      _toPx(0, 0, size),
      _toPx(widthMm, heightMm, size),
    );
    final arenaRRect = RRect.fromRectAndRadius(arenaRect, const Radius.circular(10));

    _paintFloorAndGrid(canvas, size, arenaRect, arenaRRect);
    _paintGoals(canvas, size);
    _paintPallets(canvas, size);
    _paintTrailsAndPaths(canvas, size);
    _paintRobots(canvas, size);
    _paintScaleBar(canvas, size, arenaRect);
  }

  void _paintFloorAndGrid(
    Canvas canvas,
    Size size,
    Rect arenaRect,
    RRect arenaRRect,
  ) {
    // Subtle gradient floor inside arena
    canvas.save();
    canvas.clipRRect(arenaRRect);
    canvas.drawRect(
      arenaRect,
      Paint()
        ..shader = const LinearGradient(
          begin: Alignment.topLeft,
          end: Alignment.bottomRight,
          colors: [AppColor.mapSurfaceTop, AppColor.mapSurfaceBottom],
        ).createShader(arenaRect),
    );

    // Minor grid every 100 mm
    final minorPaint = Paint()
      ..color = AppColor.mapGridMinor
      ..strokeWidth = 0.65;
    for (double x = 100; x < widthMm; x += 100) {
      if (x % 500 == 0) continue;
      canvas.drawLine(_toPx(x, 0, size), _toPx(x, heightMm, size), minorPaint);
    }
    for (double y = 100; y < heightMm; y += 100) {
      if (y % 500 == 0) continue;
      canvas.drawLine(_toPx(0, y, size), _toPx(widthMm, y, size), minorPaint);
    }

    // Major grid every 500 mm
    final majorPaint = Paint()
      ..color = AppColor.mapGridMajor
      ..strokeWidth = 1.05;
    for (double x = 500; x < widthMm; x += 500) {
      canvas.drawLine(_toPx(x, 0, size), _toPx(x, heightMm, size), majorPaint);
    }
    for (double y = 500; y < heightMm; y += 500) {
      canvas.drawLine(_toPx(0, y, size), _toPx(widthMm, y, size), majorPaint);
    }
    canvas.restore();

    // Arena border
    canvas.drawRRect(
      arenaRRect,
      Paint()
        ..color = AppColor.mapBorder.withValues(alpha: 0.55)
        ..style = PaintingStyle.stroke
        ..strokeWidth = 1.6,
    );

    // 4 Corner calibration brackets (ArUco C corners)
    _paintCornerBrackets(canvas, arenaRect);

    // Metric axis rulers
    const rulerStyle = TextStyle(
      fontSize: 8.5,
      fontWeight: FontWeight.w600,
      color: AppColor.mapRulerText,
    );
    for (double x = 0; x <= widthMm; x += 500) {
      final pt = _toPx(x, 0, size);
      final label = x == 0 ? '0' : '${(x / 1000).toStringAsFixed(1)}m';
      final tp = TextPainter(
        text: TextSpan(text: label, style: rulerStyle),
        textDirection: TextDirection.ltr,
      )..layout();
      tp.paint(
        canvas,
        Offset(
          (pt.dx - tp.width / 2).clamp(2.0, size.width - tp.width - 2.0),
          math.max(2.0, arenaRect.top - tp.height - 3.0),
        ),
      );
    }
    for (double y = 500; y <= heightMm; y += 500) {
      final pt = _toPx(0, y, size);
      final label = '${(y / 1000).toStringAsFixed(1)}m';
      final tp = TextPainter(
        text: TextSpan(text: label, style: rulerStyle),
        textDirection: TextDirection.ltr,
      )..layout();
      tp.paint(
        canvas,
        Offset(
          math.max(1.0, arenaRect.left - tp.width - 3.0),
          (pt.dy - tp.height / 2).clamp(2.0, size.height - tp.height - 2.0),
        ),
      );
    }
  }

  void _paintCornerBrackets(Canvas canvas, Rect rect) {
    const len = 8.0;
    const inset = 4.0;
    final p = Paint()
      ..color = AppColor.mapBorder.withValues(alpha: 0.45)
      ..strokeWidth = 1.5
      ..style = PaintingStyle.stroke
      ..strokeCap = StrokeCap.round;

    final corners = [
      [
        Offset(rect.left + inset, rect.top + inset + len),
        Offset(rect.left + inset, rect.top + inset),
        Offset(rect.left + inset + len, rect.top + inset),
      ],
      [
        Offset(rect.right - inset - len, rect.top + inset),
        Offset(rect.right - inset, rect.top + inset),
        Offset(rect.right - inset, rect.top + inset + len),
      ],
      [
        Offset(rect.right - inset - len, rect.bottom - inset),
        Offset(rect.right - inset, rect.bottom - inset),
        Offset(rect.right - inset, rect.bottom - inset - len),
      ],
      [
        Offset(rect.left + inset, rect.bottom - inset - len),
        Offset(rect.left + inset, rect.bottom - inset),
        Offset(rect.left + inset + len, rect.bottom - inset),
      ],
    ];
    for (final c in corners) {
      canvas.drawPath(
        Path()
          ..moveTo(c[0].dx, c[0].dy)
          ..lineTo(c[1].dx, c[1].dy)
          ..lineTo(c[2].dx, c[2].dy),
        p,
      );
    }
  }

  void _paintGoals(Canvas canvas, Size size) {
    final pxMm = _pxPerMm(size);
    final bayW = (130.0 * pxMm).clamp(22.0, 34.0);
    final bayH = (115.0 * pxMm).clamp(20.0, 30.0);

    for (final g in goals) {
      final pose = g.pose;
      if (pose == null) continue;
      final c = _toPx(pose.x, pose.y, size);
      final dock = g.dockPose;
      final goalColor = g.occupied ? AppColor.accentOrange : AppColor.primaryLight;

      // Approach angle from dockPose -> pose, fallback pose.theta + pi/2
      double approachTheta = pose.theta + math.pi / 2.0;
      Offset? dPt;
      if (dock != null) {
        dPt = _toPx(dock.x, dock.y, size);
        final diff = c - dPt;
        if (diff.distance > 1.0) {
          approachTheta = math.atan2(-diff.dy, diff.dx);
        }
      }

      // Soft bay glow
      canvas.drawCircle(
        c,
        bayW * 0.72,
        Paint()..color = goalColor.withValues(alpha: g.occupied ? 0.14 : 0.10),
      );

      // Rotated docking bay
      canvas.save();
      canvas.translate(c.dx, c.dy);
      canvas.rotate(-approachTheta);
      final bayRect = Rect.fromCenter(center: Offset.zero, width: bayW, height: bayH);
      final bayRRect = RRect.fromRectAndRadius(bayRect, const Radius.circular(6));

      canvas.drawRRect(
        bayRRect,
        Paint()..color = goalColor.withValues(alpha: g.occupied ? 0.22 : 0.12),
      );

      if (g.occupied) {
        // Subtle diagonal occupied hatch
        canvas.save();
        canvas.clipRRect(bayRRect);
        final hatch = Paint()
          ..color = goalColor.withValues(alpha: 0.25)
          ..strokeWidth = 1.2;
        for (double dx = -bayW; dx <= bayW; dx += 6.0) {
          canvas.drawLine(
            Offset(dx, -bayH / 2),
            Offset(dx + bayH, bayH / 2),
            hatch,
          );
        }
        canvas.restore();
        canvas.drawRRect(
          bayRRect,
          Paint()
            ..color = goalColor
            ..style = PaintingStyle.stroke
            ..strokeWidth = 1.8,
        );
      } else {
        _drawDashedRRect(
          canvas,
          bayRRect,
          Paint()
            ..color = goalColor.withValues(alpha: 0.85)
            ..style = PaintingStyle.stroke
            ..strokeWidth = 1.6,
          dash: 4.5,
          gap: 3.0,
        );
      }

      // Corner bay L-ticks
      final tickPaint = Paint()
        ..color = goalColor
        ..strokeWidth = 2.0
        ..strokeCap = StrokeCap.round;
      const tLen = 4.5;
      canvas.drawLine(bayRect.topLeft, bayRect.topLeft + const Offset(tLen, 0), tickPaint);
      canvas.drawLine(bayRect.topLeft, bayRect.topLeft + const Offset(0, tLen), tickPaint);
      canvas.drawLine(bayRect.topRight, bayRect.topRight + const Offset(-tLen, 0), tickPaint);
      canvas.drawLine(bayRect.topRight, bayRect.topRight + const Offset(0, tLen), tickPaint);
      canvas.drawLine(bayRect.bottomLeft, bayRect.bottomLeft + const Offset(tLen, 0), tickPaint);
      canvas.drawLine(bayRect.bottomLeft, bayRect.bottomLeft + const Offset(0, -tLen), tickPaint);
      canvas.drawLine(bayRect.bottomRight, bayRect.bottomRight + const Offset(-tLen, 0), tickPaint);
      canvas.drawLine(bayRect.bottomRight, bayRect.bottomRight + const Offset(0, -tLen), tickPaint);
      canvas.restore();

      // Approach arrow from dockPose -> center
      if (dPt != null) {
        _drawArrow(
          canvas,
          dPt,
          c,
          goalColor.withValues(alpha: 0.85),
          strokeWidth: 1.8,
          headSize: 5.5,
        );
        canvas.drawCircle(dPt, 2.5, Paint()..color = goalColor);
      }

      _drawPillBadge(
        canvas,
        size,
        'G${g.id}',
        c + Offset(0, bayH * 0.5 + 11),
        g.occupied ? AppColor.accentOrange : AppColor.primaryDark,
      );
    }
  }

  void _paintPallets(Canvas canvas, Size size) {
    final pxMm = _pxPerMm(size);
    final palSize = (78.0 * pxMm).clamp(15.0, 24.0);

    for (final p in pallets) {
      final pose = p.pose;
      if (pose == null) continue;
      final pTheta = pose.theta + math.pi / 2.0;
      final c = _toPx(pose.x, pose.y, size);

      // Status accent color
      Color statusColor = AppColor.palletWoodDark;
      if (p.state == 'ASSIGNED') {
        statusColor = AppColor.info;
      } else if (p.state == 'DELIVERED') {
        statusColor = AppColor.success;
      } else if (p.state == 'FAILED') {
        statusColor = AppColor.error;
      }

      // Status outer ring for non-pending pallets
      if (p.state != 'PENDING') {
        _drawDashedCircle(
          canvas,
          c,
          palSize * 0.78,
          Paint()
            ..color = statusColor.withValues(alpha: 0.78)
            ..style = PaintingStyle.stroke
            ..strokeWidth = 1.5,
          dashAngle: 0.35,
          gapAngle: 0.22,
        );
      }

      // Top-down wooden pallet body
      canvas.save();
      canvas.translate(c.dx, c.dy);
      canvas.rotate(-pose.theta);
      final palRect = Rect.fromCenter(center: Offset.zero, width: palSize, height: palSize);
      final palRRect = RRect.fromRectAndRadius(palRect, const Radius.circular(3.5));

      // Drop shadow
      canvas.drawRRect(
        palRRect.shift(const Offset(1.0, 1.5)),
        Paint()..color = AppColor.black.withValues(alpha: 0.16),
      );

      // Wood fill
      canvas.drawRRect(
        palRRect,
        Paint()
          ..shader = const LinearGradient(
            begin: Alignment.topLeft,
            end: Alignment.bottomRight,
            colors: [AppColor.palletWood, AppColor.pallet],
          ).createShader(palRect),
      );

      // Horizontal wood plank slats
      final slatPaint = Paint()
        ..color = AppColor.palletWoodDark.withValues(alpha: 0.55)
        ..strokeWidth = 1.0;
      canvas.drawLine(
        Offset(-palSize * 0.38, -palSize * 0.18),
        Offset(palSize * 0.38, -palSize * 0.18),
        slatPaint,
      );
      canvas.drawLine(
        Offset(-palSize * 0.38, palSize * 0.18),
        Offset(palSize * 0.38, palSize * 0.18),
        slatPaint,
      );

      // Trim border
      canvas.drawRRect(
        palRRect,
        Paint()
          ..color = AppColor.palletWoodDark
          ..style = PaintingStyle.stroke
          ..strokeWidth = 1.3,
      );
      canvas.restore();

      // Approach arrow
      final dock = p.dockPose;
      if (dock != null) {
        final dPt = _toPx(dock.x, dock.y, size);
        _drawArrow(
          canvas,
          dPt,
          c,
          AppColor.palletLabel.withValues(alpha: 0.9),
          strokeWidth: 1.8,
          headSize: 5.0,
        );
      } else {
        final from = c - Offset(18 * math.cos(pTheta), -18 * math.sin(pTheta));
        _drawArrow(
          canvas,
          from,
          c,
          AppColor.palletLabel.withValues(alpha: 0.7),
          strokeWidth: 1.6,
          headSize: 4.5,
        );
      }

      _drawPillBadge(
        canvas,
        size,
        'P${p.id}',
        c + Offset(0, -palSize * 0.5 - 10),
        statusColor,
      );
    }
  }

  void _paintTrailsAndPaths(Canvas canvas, Size size) {
    for (final r in robots) {
      final color = robotColorForHwId(r.hwId);

      // Historical breadcrumb trail
      final trail = trails[r.hwId];
      if (trail != null && trail.length >= 2) {
        final tObj = Path();
        for (int i = 0; i < trail.length; i++) {
          final pt = _toPx(trail[i].dx, trail[i].dy, size);
          if (i == 0) {
            tObj.moveTo(pt.dx, pt.dy);
          } else {
            tObj.lineTo(pt.dx, pt.dy);
          }
        }
        canvas.drawPath(
          tObj,
          Paint()
            ..color = color.withValues(alpha: 0.35)
            ..style = PaintingStyle.stroke
            ..strokeWidth = 1.8
            ..strokeCap = StrokeCap.round
            ..strokeJoin = StrokeJoin.round,
        );
        final startPt = _toPx(trail.first.dx, trail.first.dy, size);
        canvas.drawCircle(startPt, 2.3, Paint()..color = color.withValues(alpha: 0.45));
      }

      // Planned 4D path with glow + directional chevrons
      if (r.path.length >= 2) {
        final pObj = Path();
        final pxPts = <Offset>[];
        for (int i = 0; i < r.path.length; i++) {
          final wp = r.path[i];
          final pt = _toPx(wp.dx, wp.dy, size);
          pxPts.add(pt);
          if (i == 0) {
            pObj.moveTo(pt.dx, pt.dy);
          } else {
            pObj.lineTo(pt.dx, pt.dy);
          }
        }

        // Glow underlay
        canvas.drawPath(
          pObj,
          Paint()
            ..color = color.withValues(alpha: 0.16)
            ..style = PaintingStyle.stroke
            ..strokeWidth = 6.5
            ..strokeCap = StrokeCap.round
            ..strokeJoin = StrokeJoin.round,
        );
        // Core line
        canvas.drawPath(
          pObj,
          Paint()
            ..color = color.withValues(alpha: 0.88)
            ..style = PaintingStyle.stroke
            ..strokeWidth = 2.4
            ..strokeCap = StrokeCap.round
            ..strokeJoin = StrokeJoin.round,
        );

        // Directional chevrons every ~44 px
        final chevronPaint = Paint()
          ..color = color
          ..style = PaintingStyle.stroke
          ..strokeWidth = 1.8
          ..strokeCap = StrokeCap.round
          ..strokeJoin = StrokeJoin.round;
        for (final metric in pObj.computeMetrics()) {
          for (double d = 24.0; d < metric.length - 12.0; d += 44.0) {
            final tangent = metric.getTangentForOffset(d);
            if (tangent == null) continue;
            final pos = tangent.position;
            final ang = math.atan2(tangent.vector.dy, tangent.vector.dx);
            const chev = 4.2;
            final p1 = pos + Offset(math.cos(ang + 2.45) * chev, math.sin(ang + 2.45) * chev);
            final p2 = pos + Offset(math.cos(ang - 2.45) * chev, math.sin(ang - 2.45) * chev);
            canvas.drawPath(
              Path()
                ..moveTo(p1.dx, p1.dy)
                ..lineTo(pos.dx, pos.dy)
                ..lineTo(p2.dx, p2.dy),
              chevronPaint,
            );
          }
        }

        // Target end ring
        final endPt = pxPts.last;
        canvas.drawCircle(
          endPt,
          4.2,
          Paint()..color = AppColor.white,
        );
        canvas.drawCircle(
          endPt,
          4.2,
          Paint()
            ..color = color
            ..style = PaintingStyle.stroke
            ..strokeWidth = 1.8,
        );
      }
    }
  }

  void _paintRobots(Canvas canvas, Size size) {
    final pxMm = _pxPerMm(size);
    final bodyLen = (105.0 * pxMm).clamp(22.0, 32.0);
    final bodyWid = (88.0 * pxMm).clamp(18.0, 26.0);

    for (final r in robots) {
      final pose = r.pose;
      if (pose == null) continue;
      final color = robotColorForHwId(r.hwId);
      final center = _toPx(pose.x, pose.y, size);
      final isAlert = r.pausedMarker || r.reconnecting;
      final isCarrying = r.state == 'DRIVING_TO_GOAL' ||
          r.state == 'WAITING_LIFT_UP' ||
          r.state == 'WAITING_LIFT_DOWN';

      // Status halo ring
      if (isAlert) {
        _drawDashedCircle(
          canvas,
          center,
          bodyLen * 0.72 + pulse * 2.0,
          Paint()
            ..color = AppColor.error
            ..style = PaintingStyle.stroke
            ..strokeWidth = 2.0,
          dashAngle: 0.42,
          gapAngle: 0.25,
        );
      } else if (r.yieldCollision) {
        canvas.drawCircle(
          center,
          bodyLen * 0.70,
          Paint()
            ..color = AppColor.warning.withValues(alpha: 0.22 + pulse * 0.08),
        );
        canvas.drawCircle(
          center,
          bodyLen * 0.70,
          Paint()
            ..color = AppColor.warning
            ..style = PaintingStyle.stroke
            ..strokeWidth = 1.8,
        );
      } else if (r.busy) {
        canvas.drawCircle(
          center,
          bodyLen * 0.66,
          Paint()..color = color.withValues(alpha: 0.14 + pulse * 0.06),
        );
      }

      // Top-down forklift vehicle
      canvas.save();
      canvas.translate(center.dx, center.dy);
      canvas.rotate(-pose.theta);

      // Front metallic forklift prongs
      final forkLen = bodyLen * 0.34;
      final forkPaint = Paint()
        ..color = AppColor.robotFork
        ..strokeWidth = 2.4
        ..strokeCap = StrokeCap.round;
      final prongY = bodyWid * 0.27;
      canvas.drawLine(
        Offset(bodyLen * 0.35, -prongY),
        Offset(bodyLen * 0.45 + forkLen, -prongY),
        forkPaint,
      );
      canvas.drawLine(
        Offset(bodyLen * 0.35, prongY),
        Offset(bodyLen * 0.45 + forkLen, prongY),
        forkPaint,
      );

      // Carrying mini pallet on forks
      if (isCarrying) {
        final loadSize = bodyWid * 0.68;
        final loadRect = Rect.fromCenter(
          center: Offset(bodyLen * 0.56 + forkLen * 0.45, 0),
          width: loadSize * 0.85,
          height: loadSize,
        );
        final loadRRect = RRect.fromRectAndRadius(loadRect, const Radius.circular(2.5));
        canvas.drawRRect(loadRRect, Paint()..color = AppColor.palletWood);
        canvas.drawRRect(
          loadRRect,
          Paint()
            ..color = AppColor.palletWoodDark
            ..style = PaintingStyle.stroke
            ..strokeWidth = 1.2,
        );
      }

      // Two rear side wheels
      final wheelW = bodyLen * 0.36;
      final wheelH = 3.6;
      final wheelPaint = Paint()..color = AppColor.robotWheel;
      canvas.drawRRect(
        RRect.fromRectAndRadius(
          Rect.fromCenter(
            center: Offset(-bodyLen * 0.16, -bodyWid * 0.5 - 1.2),
            width: wheelW,
            height: wheelH,
          ),
          const Radius.circular(1.5),
        ),
        wheelPaint,
      );
      canvas.drawRRect(
        RRect.fromRectAndRadius(
          Rect.fromCenter(
            center: Offset(-bodyLen * 0.16, bodyWid * 0.5 + 1.2),
            width: wheelW,
            height: wheelH,
          ),
          const Radius.circular(1.5),
        ),
        wheelPaint,
      );

      // Chassis shadow
      final chassisRect = Rect.fromCenter(
        center: Offset.zero,
        width: bodyLen,
        height: bodyWid,
      );
      final chassisRRect = RRect.fromRectAndRadius(chassisRect, const Radius.circular(5.5));
      canvas.drawRRect(
        chassisRRect.shift(const Offset(1.4, 2.2)),
        Paint()..color = AppColor.black.withValues(alpha: 0.22),
      );

      // Chassis gradient fill
      final fillColor = r.yieldCollision ? AppColor.warning : color;
      canvas.drawRRect(
        chassisRRect,
        Paint()
          ..shader = LinearGradient(
            begin: Alignment.topLeft,
            end: Alignment.bottomRight,
            colors: [
              Color.lerp(fillColor, AppColor.white, 0.18)!,
              fillColor,
            ],
          ).createShader(chassisRect),
      );
      canvas.drawRRect(
        chassisRRect,
        Paint()
          ..color = AppColor.white.withValues(alpha: 0.85)
          ..style = PaintingStyle.stroke
          ..strokeWidth = 1.2,
      );

      // Top ArUco marker pad (rear-center of chassis)
      final markerPad = Rect.fromCenter(
        center: Offset(-bodyLen * 0.10, 0),
        width: bodyWid * 0.42,
        height: bodyWid * 0.42,
      );
      canvas.drawRRect(
        RRect.fromRectAndRadius(markerPad, const Radius.circular(2.0)),
        Paint()..color = AppColor.robotWheel.withValues(alpha: 0.82),
      );
      canvas.drawRRect(
        RRect.fromRectAndRadius(markerPad.deflate(2.0), const Radius.circular(1.0)),
        Paint()..color = AppColor.white.withValues(alpha: 0.88),
      );

      // Nose forward chevron
      final noseTip = bodyLen * 0.40;
      final noseBack = bodyLen * 0.16;
      canvas.drawPath(
        Path()
          ..moveTo(noseBack, -bodyWid * 0.24)
          ..lineTo(noseTip, 0)
          ..lineTo(noseBack, bodyWid * 0.24),
        Paint()
          ..color = AppColor.white
          ..style = PaintingStyle.stroke
          ..strokeWidth = 2.2
          ..strokeCap = StrokeCap.round
          ..strokeJoin = StrokeJoin.round,
      );

      canvas.restore();

      // Floating pill label (auto flips below if near top edge)
      final stateText = r.yieldCollision
          ? 'Nhường'
          : (r.pausedMarker ? 'Mất cam' : formatRobotStateLabel(r.state));
      final routeSuffix = (r.assignedPallet != null && r.assignedGoal != null)
          ? ' · P${r.assignedPallet}→G${r.assignedGoal}'
          : '';
      final label = 'R${r.hwId} · $stateText$routeSuffix';
      final yOffset = center.dy < 46.0 ? (bodyWid * 0.65 + 14.0) : (-bodyWid * 0.65 - 14.0);
      _drawPillBadge(
        canvas,
        size,
        label,
        center + Offset(0, yOffset),
        isAlert ? AppColor.error : (r.yieldCollision ? AppColor.palletLabel : color),
        leadingDotColor: isAlert ? AppColor.error : color,
      );
    }
  }

  void _paintScaleBar(Canvas canvas, Size size, Rect arenaRect) {
    final pxPer25Cm = 250.0 * _pxPerMm(size);
    if (pxPer25Cm < 16.0) return;

    final barRight = arenaRect.right - 8.0;
    final barLeft = barRight - pxPer25Cm;
    final barY = arenaRect.bottom - 8.0;

    final bgRect = RRect.fromRectAndRadius(
      Rect.fromLTRB(barLeft - 6, barY - 13, barRight + 6, barY + 4),
      const Radius.circular(4),
    );
    canvas.drawRRect(
      bgRect,
      Paint()..color = AppColor.white.withValues(alpha: 0.78),
    );

    final linePaint = Paint()
      ..color = AppColor.mapRulerText
      ..strokeWidth = 1.4
      ..strokeCap = StrokeCap.round;
    canvas.drawLine(Offset(barLeft, barY), Offset(barRight, barY), linePaint);
    canvas.drawLine(Offset(barLeft, barY - 3), Offset(barLeft, barY), linePaint);
    canvas.drawLine(Offset(barRight, barY - 3), Offset(barRight, barY), linePaint);

    final tp = TextPainter(
      text: const TextSpan(
        text: '25 cm',
        style: TextStyle(
          fontSize: 8,
          fontWeight: FontWeight.w700,
          color: AppColor.mapRulerText,
        ),
      ),
      textDirection: TextDirection.ltr,
    )..layout();
    tp.paint(canvas, Offset((barLeft + barRight - tp.width) / 2, barY - tp.height - 1));
  }

  void _drawArrow(
    Canvas canvas,
    Offset from,
    Offset to,
    Color color, {
    double strokeWidth = 1.8,
    double headSize = 5.0,
  }) {
    final diff = to - from;
    if (diff.distance < 3.0) return;
    final dir = diff / diff.distance;
    final end = to - dir * 5.0;
    final paint = Paint()
      ..color = color
      ..strokeWidth = strokeWidth
      ..strokeCap = StrokeCap.round;
    canvas.drawLine(from, end, paint);

    final ang = math.atan2(dir.dy, dir.dx);
    final p1 = end + Offset(math.cos(ang + 2.55) * headSize, math.sin(ang + 2.55) * headSize);
    final p2 = end + Offset(math.cos(ang - 2.55) * headSize, math.sin(ang - 2.55) * headSize);
    canvas.drawPath(
      Path()
        ..moveTo(p1.dx, p1.dy)
        ..lineTo(end.dx, end.dy)
        ..lineTo(p2.dx, p2.dy),
      paint..style = PaintingStyle.stroke,
    );
  }

  void _drawDashedRRect(
    Canvas canvas,
    RRect rrect,
    Paint paint, {
    double dash = 4.0,
    double gap = 3.0,
  }) {
    final path = Path()..addRRect(rrect);
    for (final metric in path.computeMetrics()) {
      double d = 0.0;
      while (d < metric.length) {
        final next = math.min(metric.length, d + dash);
        canvas.drawPath(metric.extractPath(d, next), paint);
        d += dash + gap;
      }
    }
  }

  void _drawDashedCircle(
    Canvas canvas,
    Offset center,
    double radius,
    Paint paint, {
    double dashAngle = 0.35,
    double gapAngle = 0.2,
  }) {
    final rect = Rect.fromCircle(center: center, radius: radius);
    double ang = 0.0;
    while (ang < math.pi * 2.0) {
      final sweep = math.min(dashAngle, math.pi * 2.0 - ang);
      canvas.drawArc(rect, ang, sweep, false, paint);
      ang += dashAngle + gapAngle;
    }
  }

  void _drawPillBadge(
    Canvas canvas,
    Size size,
    String text,
    Offset desiredCenter,
    Color textColor, {
    Color? leadingDotColor,
  }) {
    final tp = TextPainter(
      text: TextSpan(
        text: text,
        style: AppTypography.mapLabel.copyWith(
          color: textColor,
          fontSize: 9.5,
          fontWeight: FontWeight.w700,
        ),
      ),
      textDirection: TextDirection.ltr,
    )..layout();

    final dotSpace = leadingDotColor != null ? 9.0 : 0.0;
    const hPad = 6.0;
    const vPad = 2.5;
    final pillW = tp.width + hPad * 2 + dotSpace;
    final pillH = tp.height + vPad * 2;

    final cx = desiredCenter.dx
        .clamp(pillW / 2 + 2.0, math.max(pillW / 2 + 2.0, size.width - pillW / 2 - 2.0))
        .toDouble();
    final cy = desiredCenter.dy
        .clamp(pillH / 2 + 2.0, math.max(pillH / 2 + 2.0, size.height - pillH / 2 - 2.0))
        .toDouble();
    final rect = Rect.fromCenter(center: Offset(cx, cy), width: pillW, height: pillH);
    final rrect = RRect.fromRectAndRadius(rect, const Radius.circular(6));

    canvas.drawRRect(
      rrect.shift(const Offset(0, 1.0)),
      Paint()..color = AppColor.black.withValues(alpha: 0.08),
    );
    canvas.drawRRect(
      rrect,
      Paint()..color = AppColor.white.withValues(alpha: 0.92),
    );
    canvas.drawRRect(
      rrect,
      Paint()
        ..color = textColor.withValues(alpha: 0.35)
        ..style = PaintingStyle.stroke
        ..strokeWidth = 0.9,
    );

    if (leadingDotColor != null) {
      canvas.drawCircle(
        Offset(rect.left + hPad + 2.5, rect.center.dy),
        2.5,
        Paint()..color = leadingDotColor,
      );
    }
    tp.paint(canvas, Offset(rect.left + hPad + dotSpace, rect.top + vPad));
  }

  @override
  bool shouldRepaint(covariant WarehouseMapPainter oldDelegate) => true;
}
