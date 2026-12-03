"""Offline Planner Benchmark (P.A.R.R.O.T. Section 7.5 equivalent).

Runs 50 randomized 2000x1500 mm warehouse layouts for 1, 2, and 3 robots
using the C++ A* 4D PlannerService without needing physical hardware.
"""

from __future__ import annotations
import argparse
import json
import math
import os
import random
import sys
import time

EVAL_DIR = os.path.dirname(os.path.abspath(__file__))
SERVER_DIR = os.path.dirname(EVAL_DIR)
PLANNER_DIR = os.path.join(SERVER_DIR, "planner")
OUT_DIR = os.path.join(EVAL_DIR, "out")

for p in (SERVER_DIR, PLANNER_DIR, EVAL_DIR):
    if p not in sys.path:
        sys.path.insert(0, p)

from planner_service import PlannerService  # noqa: E402
from chart_utils import save_grouped_bar_chart  # noqa: E402


MAP_SIZE = [2000, 1500]
MARGIN_MM = 220.0
MIN_SEPARATION_MM = 280.0
COLLISION_DIST_MM = 160.0  # 2 * 80 mm robot body radius


def _sample_non_overlapping_poses(rng: random.Random, count: int, existing: list[list[float]]) -> list[list[float]]:
    poses = []
    for _ in range(count):
        for _attempt in range(300):
            x = rng.uniform(MARGIN_MM, MAP_SIZE[0] - MARGIN_MM)
            y = rng.uniform(MARGIN_MM, MAP_SIZE[1] - MARGIN_MM)
            theta = rng.choice([0.0, math.pi / 2, math.pi, -math.pi / 2])
            ok = all(math.hypot(x - px, y - py) >= MIN_SEPARATION_MM for px, py, _ in (existing + poses))
            if ok:
                poses.append([round(x, 1), round(y, 1), theta])
                break
        else:
            raise RuntimeError("Could not sample non-overlapping pose")
    return poses


def _interp_pose_at_t(path: list[list[float]], t: float) -> tuple[float, float] | None:
    if not path:
        return None
    if t <= path[0][3]:
        return float(path[0][0]), float(path[0][1])
    if t >= path[-1][3]:
        return float(path[-1][0]), float(path[-1][1])
    for i in range(len(path) - 1):
        t0, t1 = float(path[i][3]), float(path[i + 1][3])
        if t0 <= t <= t1:
            if t1 <= t0:
                return float(path[i][0]), float(path[i][1])
            alpha = (t - t0) / (t1 - t0)
            x = path[i][0] + alpha * (path[i + 1][0] - path[i][0])
            y = path[i][1] + alpha * (path[i + 1][1] - path[i][1])
            return float(x), float(y)
    return float(path[-1][0]), float(path[-1][1])


def _check_spacetime_collision(paths: list[list[list[float]]]) -> tuple[bool, float]:
    if len(paths) < 2:
        return False, float("inf")
    max_t = max((float(p[-1][3]) for p in paths if p), default=0.0)
    min_dist = float("inf")
    t = 0.0
    while t <= max_t + 1e-6:
        pts = [_interp_pose_at_t(p, t) for p in paths]
        for i in range(len(pts)):
            for j in range(i + 1, len(pts)):
                if pts[i] is None or pts[j] is None:
                    continue
                d = math.hypot(pts[i][0] - pts[j][0], pts[i][1] - pts[j][1])
                if d < min_dist:
                    min_dist = d
                if d < COLLISION_DIST_MM:
                    return True, min_dist
        t += 0.1
    return False, min_dist


def run_benchmark(num_layouts: int = 50, seed: int = 42) -> dict:
    rng = random.Random(seed)
    results = {}

    for n_robots in (1, 2, 3):
        service = PlannerService(num_robots=n_robots)
        times_ms = []
        successes = 0
        collisions = 0
        min_clearances = []

        for _ in range(num_layouts):
            robots = _sample_non_overlapping_poses(rng, n_robots, [])
            pallets = _sample_non_overlapping_poses(rng, n_robots, robots)
            goals = _sample_non_overlapping_poses(rng, n_robots, robots + pallets)

            t0 = time.perf_counter()
            paths = service.plan_trajectories(MAP_SIZE, robots, pallets, goals)
            elapsed_ms = (time.perf_counter() - t0) * 1000.0
            times_ms.append(elapsed_ms)

            ok = len(paths) == n_robots and all(p and len(p) >= 2 for p in paths)
            if ok:
                successes += 1
                has_col, min_d = _check_spacetime_collision(paths)
                if has_col:
                    collisions += 1
                if min_d < float("inf"):
                    min_clearances.append(min_d)

        sorted_t = sorted(times_ms)
        p95_idx = min(len(sorted_t) - 1, int(0.95 * len(sorted_t)))
        results[str(n_robots)] = {
            "num_robots": n_robots,
            "layouts": num_layouts,
            "success_count": successes,
            "success_rate_pct": round(100.0 * successes / num_layouts, 1),
            "collision_count": collisions,
            "collision_rate_pct": round(100.0 * collisions / max(1, successes), 1),
            "avg_time_ms": round(sum(times_ms) / len(times_ms), 2),
            "max_time_ms": round(max(times_ms), 2),
            "p95_time_ms": round(sorted_t[p95_idx], 2),
            "min_clearance_mm": round(min(min_clearances), 1) if min_clearances else None,
        }

    return results


def main() -> None:
    parser = argparse.ArgumentParser(description="Benchmark A* 4D planner on N random layouts.")
    parser.add_argument("--layouts", type=int, default=50, help="Number of random layouts per robot count")
    parser.add_argument("--seed", type=int, default=42, help="Random seed")
    args = parser.parse_args()

    os.makedirs(OUT_DIR, exist_ok=True)
    summary = run_benchmark(num_layouts=args.layouts, seed=args.seed)

    json_path = os.path.join(OUT_DIR, "planner_benchmark.json")
    with open(json_path, "w", encoding="utf-8") as f:
        json.dump(summary, f, indent=2, ensure_ascii=False)

    labels = ["1 Robot", "2 Robots", "3 Robots"]
    avg_ms = [summary[str(n)]["avg_time_ms"] for n in (1, 2, 3)]
    p95_ms = [summary[str(n)]["p95_time_ms"] for n in (1, 2, 3)]
    chart_path = os.path.join(OUT_DIR, "planner_benchmark.png")
    save_grouped_bar_chart(
        out_png=chart_path,
        title=f"A* 4D Planner Benchmark ({args.layouts} Random Layouts)",
        subtitle="2000x1500 mm Sandbox | Space-Time Collision Check (0.1 s step)",
        x_labels=labels,
        series=[
            ("Avg Plan Time (ms)", avg_ms, (215, 120, 40)),
            ("P95 Plan Time (ms)", p95_ms, (65, 165, 85)),
        ],
        y_label="ms",
    )

    print("=== A* 4D PLANNER BENCHMARK SUMMARY ===")
    for n in ("1", "2", "3"):
        r = summary[n]
        print(
            f"  {n} Robot(s): success={r['success_rate_pct']}% ({r['success_count']}/{r['layouts']}), "
            f"collisions={r['collision_rate_pct']}%, avg={r['avg_time_ms']} ms, "
            f"p95={r['p95_time_ms']} ms, min_clearance={r['min_clearance_mm']} mm"
        )
    print(f"Saved: {json_path}")
    print(f"Saved: {chart_path}")


if __name__ == "__main__":
    main()
