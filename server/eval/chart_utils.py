"""Minimal chart renderer using OpenCV (cv2) + NumPy so charts work with zero extra dependencies."""

from __future__ import annotations
import os
import cv2 as cv
import numpy as np


def _ensure_dir(path: str) -> None:
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)


def save_grouped_bar_chart(
    out_png: str,
    title: str,
    x_labels: list[str],
    series: list[tuple[str, list[float], tuple[int, int, int]]],
    y_label: str = "ms",
    subtitle: str = "",
) -> None:
    """Render a clean grouped bar chart (BGR colors) to a PNG file."""
    _ensure_dir(out_png)
    w, h = 1100, 660
    img = np.full((h, w, 3), 255, dtype=np.uint8)

    ml, mr, mt, mb = 100, 50, 95, 105
    pw, ph = w - ml - mr, h - mt - mb

    cv.putText(img, title, (ml, 42), cv.FONT_HERSHEY_SIMPLEX, 0.95, (30, 35, 45), 2, cv.LINE_AA)
    if subtitle:
        cv.putText(img, subtitle, (ml, 70), cv.FONT_HERSHEY_SIMPLEX, 0.55, (100, 110, 125), 1, cv.LINE_AA)

    all_vals = [v for _, vals, _ in series for v in vals]
    max_val = max(all_vals) if all_vals and max(all_vals) > 0 else 1.0
    y_top = max_val * 1.22

    # Grid lines + Y ticks
    for step in range(6):
        frac = step / 5.0
        y = int(mt + ph * (1.0 - frac))
        cv.line(img, (ml, y), (ml + pw, y), (230, 234, 240), 1, cv.LINE_AA)
        val = y_top * frac
        cv.putText(img, f"{val:.1f}" if y_top < 20 else f"{val:.0f}", (18, y + 5),
                   cv.FONT_HERSHEY_SIMPLEX, 0.5, (90, 100, 115), 1, cv.LINE_AA)

    cv.line(img, (ml, mt), (ml, mt + ph), (120, 130, 145), 2)
    cv.line(img, (ml, mt + ph), (ml + pw, mt + ph), (120, 130, 145), 2)
    cv.putText(img, y_label, (16, mt - 12), cv.FONT_HERSHEY_SIMPLEX, 0.6, (50, 55, 65), 1, cv.LINE_AA)

    n_groups = max(1, len(x_labels))
    n_series = max(1, len(series))
    group_w = pw / n_groups
    bar_w = max(16, int((group_w * 0.66) / n_series))
    gap = 6

    for gi, label in enumerate(x_labels):
        gx_center = ml + int((gi + 0.5) * group_w)
        total_bars_w = n_series * bar_w + (n_series - 1) * gap
        start_x = gx_center - total_bars_w // 2

        for si, (_, vals, color) in enumerate(series):
            val = vals[gi] if gi < len(vals) else 0.0
            bh = int((val / y_top) * ph)
            x1 = start_x + si * (bar_w + gap)
            y1 = mt + ph - bh
            x2 = x1 + bar_w
            y2 = mt + ph
            cv.rectangle(img, (x1, y1), (x2, y2), color, -1)
            cv.putText(img, f"{val:.1f}", (x1, max(mt + 14, y1 - 7)),
                       cv.FONT_HERSHEY_SIMPLEX, 0.48, (40, 45, 55), 1, cv.LINE_AA)

        cv.putText(img, label, (gx_center - len(label) * 5, mt + ph + 32),
                   cv.FONT_HERSHEY_SIMPLEX, 0.62, (35, 40, 50), 1, cv.LINE_AA)

    # Legend at bottom
    lx = ml
    ly = h - 28
    for name, _, color in series:
        cv.rectangle(img, (lx, ly - 14), (lx + 18, ly), color, -1)
        cv.putText(img, name, (lx + 26, ly - 2), cv.FONT_HERSHEY_SIMPLEX, 0.55, (45, 50, 60), 1, cv.LINE_AA)
        lx += 36 + len(name) * 11 + 24

    cv.imwrite(out_png, img)


def save_line_chart(
    out_png: str,
    title: str,
    x_labels: list[str],
    series: list[tuple[str, list[float], tuple[int, int, int]]],
    y_label: str = "Speedup (x)",
    subtitle: str = "",
) -> None:
    """Render a clean line chart with markers to a PNG file."""
    _ensure_dir(out_png)
    w, h = 1000, 620
    img = np.full((h, w, 3), 255, dtype=np.uint8)

    ml, mr, mt, mb = 95, 50, 95, 95
    pw, ph = w - ml - mr, h - mt - mb

    cv.putText(img, title, (ml, 42), cv.FONT_HERSHEY_SIMPLEX, 0.92, (30, 35, 45), 2, cv.LINE_AA)
    if subtitle:
        cv.putText(img, subtitle, (ml, 70), cv.FONT_HERSHEY_SIMPLEX, 0.55, (100, 110, 125), 1, cv.LINE_AA)

    all_vals = [v for _, vals, _ in series for v in vals]
    max_val = max(all_vals) if all_vals and max(all_vals) > 0 else 1.0
    y_top = max_val * 1.2

    for step in range(6):
        frac = step / 5.0
        y = int(mt + ph * (1.0 - frac))
        cv.line(img, (ml, y), (ml + pw, y), (230, 234, 240), 1, cv.LINE_AA)
        val = y_top * frac
        cv.putText(img, f"{val:.2f}" if y_top <= 5 else f"{val:.1f}", (18, y + 5),
                   cv.FONT_HERSHEY_SIMPLEX, 0.5, (90, 100, 115), 1, cv.LINE_AA)

    cv.line(img, (ml, mt), (ml, mt + ph), (120, 130, 145), 2)
    cv.line(img, (ml, mt + ph), (ml + pw, mt + ph), (120, 130, 145), 2)
    cv.putText(img, y_label, (16, mt - 12), cv.FONT_HERSHEY_SIMPLEX, 0.58, (50, 55, 65), 1, cv.LINE_AA)

    n = max(1, len(x_labels))
    xs = [ml + int((i + 0.5) * pw / n) for i in range(n)]
    for i, lbl in enumerate(x_labels):
        cv.putText(img, lbl, (xs[i] - len(lbl) * 5, mt + ph + 30),
                   cv.FONT_HERSHEY_SIMPLEX, 0.6, (35, 40, 50), 1, cv.LINE_AA)

    for name, vals, color in series:
        pts = []
        for i, val in enumerate(vals):
            py = int(mt + ph * (1.0 - val / y_top))
            pts.append((xs[i], py))
        for i in range(len(pts) - 1):
            cv.line(img, pts[i], pts[i + 1], color, 3, cv.LINE_AA)
        for i, (px, py) in enumerate(pts):
            cv.circle(img, (px, py), 6, color, -1, cv.LINE_AA)
            cv.putText(img, f"{vals[i]:.2f}", (px + 8, py - 8),
                       cv.FONT_HERSHEY_SIMPLEX, 0.52, color, 1, cv.LINE_AA)

    lx, ly = ml, h - 25
    for name, _, color in series:
        cv.line(img, (lx, ly - 6), (lx + 24, ly - 6), color, 3, cv.LINE_AA)
        cv.putText(img, name, (lx + 30, ly), cv.FONT_HERSHEY_SIMPLEX, 0.55, (45, 50, 60), 1, cv.LINE_AA)
        lx += 40 + len(name) * 11 + 24

    cv.imwrite(out_png, img)


def save_trajectory_plot(
    out_png: str,
    title: str,
    trajectories: dict[str, list[tuple[float, float]]],
    width_mm: float = 2000.0,
    height_mm: float = 1500.0,
    subtitle: str = "",
) -> None:
    """Render robot (x, y) trajectories on the 2000x1500 mm sandbox."""
    _ensure_dir(out_png)
    w, h = 1050, 820
    img = np.full((h, w, 3), 255, dtype=np.uint8)
    ml, mr, mt, mb = 85, 45, 90, 80
    pw, ph = w - ml - mr, h - mt - mb

    cv.putText(img, title, (ml, 40), cv.FONT_HERSHEY_SIMPLEX, 0.9, (30, 35, 45), 2, cv.LINE_AA)
    if subtitle:
        cv.putText(img, subtitle, (ml, 68), cv.FONT_HERSHEY_SIMPLEX, 0.52, (100, 110, 125), 1, cv.LINE_AA)

    cv.rectangle(img, (ml, mt), (ml + pw, mt + ph), (130, 140, 155), 2)
    for gx in range(0, int(width_mm) + 1, 500):
        px = ml + int((gx / width_mm) * pw)
        cv.line(img, (px, mt), (px, mt + ph), (235, 238, 242), 1)
        cv.putText(img, str(gx), (px - 15, mt + ph + 24), cv.FONT_HERSHEY_SIMPLEX, 0.48, (90, 100, 115), 1)
    for gy in range(0, int(height_mm) + 1, 500):
        py = mt + int((gy / height_mm) * ph)
        cv.line(img, (ml, py), (ml + pw, py), (235, 238, 242), 1)
        cv.putText(img, str(gy), (ml - 48, py + 5), cv.FONT_HERSHEY_SIMPLEX, 0.48, (90, 100, 115), 1)

    palette = [
        (235, 130, 35),   # Blue-ish
        (60, 170, 50),    # Green
        (45, 70, 225),    # Red
        (190, 75, 160),   # Purple
    ]

    lx, ly = ml, h - 22
    for idx, (label, pts_mm) in enumerate(sorted(trajectories.items())):
        color = palette[idx % len(palette)]
        if len(pts_mm) >= 2:
            pix = [
                (
                    ml + int(max(0.0, min(1.0, x / width_mm)) * pw),
                    mt + int(max(0.0, min(1.0, y / height_mm)) * ph),
                )
                for x, y in pts_mm
            ]
            for i in range(len(pix) - 1):
                cv.line(img, pix[i], pix[i + 1], color, 2, cv.LINE_AA)
            cv.circle(img, pix[0], 6, color, 2, cv.LINE_AA)
            cv.circle(img, pix[-1], 6, color, -1, cv.LINE_AA)

        cv.line(img, (lx, ly - 6), (lx + 22, ly - 6), color, 3, cv.LINE_AA)
        cv.putText(img, label, (lx + 28, ly), cv.FONT_HERSHEY_SIMPLEX, 0.54, (45, 50, 60), 1, cv.LINE_AA)
        lx += 38 + len(label) * 11 + 20

    cv.imwrite(out_png, img)
