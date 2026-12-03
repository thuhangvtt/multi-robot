"""Analyze server/runtime/run-*.jsonl logs and generate Chapter 5 charts.

Extracts:
  - Vision, Control, and Wi-Fi RTT latency grouped by active robot count (1, 2, 3)
  - Cross-track error (cross_track_mm) when present
  - Yield / Deadlock backoff / Packet drop statistics
  - Sample multi-robot (x, y) trajectory plot
  - Optional Speedup chart via --speedup T1 T2 T3
"""

from __future__ import annotations
import argparse
import glob
import json
import os
import sys

EVAL_DIR = os.path.dirname(os.path.abspath(__file__))
SERVER_DIR = os.path.dirname(EVAL_DIR)
RUNTIME_DIR = os.path.join(SERVER_DIR, "runtime")
OUT_DIR = os.path.join(EVAL_DIR, "out")

for p in (SERVER_DIR, EVAL_DIR):
    if p not in sys.path:
        sys.path.insert(0, p)

from config import constants  # noqa: E402
from chart_utils import save_grouped_bar_chart, save_line_chart, save_trajectory_plot  # noqa: E402


FID_TO_HW = {
    fid: hw for fid, hw in zip(constants.ROBOT_FIDUCIALS, constants.ROBOT_HARDWARE_NUMBERS)
}


def _mean(vals: list[float]) -> float | None:
    return round(sum(vals) / len(vals), 2) if vals else None


def _p95(vals: list[float]) -> float | None:
    if not vals:
        return None
    s = sorted(vals)
    return round(s[min(len(s) - 1, int(0.95 * len(s)))], 2)


def analyze_logs(log_paths: list[str]) -> dict:
    by_n_robots = {
        1: {"vis": [], "ctrl": [], "rtt": [], "cte": []},
        2: {"vis": [], "ctrl": [], "rtt": [], "cte": []},
        3: {"vis": [], "ctrl": [], "rtt": [], "cte": []},
    }
    all_cte = []
    net_sent_total = 0
    net_drop_total = 0
    best_run = None
    best_score = -1

    for path in log_paths:
        if os.path.getsize(path) == 0:
            continue
        run_trajs: dict[str, list[tuple[float, float]]] = {}
        run_running_ticks = 0
        run_active_robots = set()
        run_t_start = None
        run_t_end = None
        last_sent = {}
        last_drop = {}

        with open(path, "r", encoding="utf-8", errors="ignore") as f:
            for line in f:
                line = line.strip()
                if not line:
                    continue
                try:
                    rec = json.loads(line)
                except json.JSONDecodeError:
                    continue

                ctrls = rec.get("controllers") or {}
                n_active = sum(1 for c in ctrls.values() if not c.get("done", False))
                vis = rec.get("vision_latency_ms")
                ctrl = rec.get("control_latency_ms")
                net = rec.get("network") or {}

                if rec.get("state") == "RUNNING" and n_active >= 1:
                    run_running_ticks += 1
                    t_at = rec.get("at")
                    if t_at is not None:
                        if run_t_start is None:
                            run_t_start = float(t_at)
                        run_t_end = float(t_at)

                    if n_active in by_n_robots:
                        bucket = by_n_robots[n_active]
                        if isinstance(vis, (int, float)):
                            bucket["vis"].append(float(vis))
                        if isinstance(ctrl, (int, float)):
                            bucket["ctrl"].append(float(ctrl))
                        for c in ctrls.values():
                            hw = c.get("hw_id")
                            run_active_robots.add(hw)
                            cte = c.get("cross_track_mm")
                            if isinstance(cte, (int, float)):
                                bucket["cte"].append(float(cte))
                                all_cte.append(float(cte))
                            ns = net.get(str(hw), {})
                            rtt = ns.get("rtt_ms")
                            if isinstance(rtt, (int, float)):
                                bucket["rtt"].append(float(rtt))

                for k, ns in net.items():
                    if isinstance(ns, dict):
                        last_sent[k] = int(ns.get("sent", last_sent.get(k, 0)))
                        last_drop[k] = int(ns.get("dropped", last_drop.get(k, 0)))

                markers = rec.get("markers") or {}
                if rec.get("state") == "RUNNING":
                    for fid_str, pose in markers.items():
                        try:
                            fid = int(fid_str)
                        except ValueError:
                            continue
                        if fid in FID_TO_HW and isinstance(pose, list) and len(pose) >= 2:
                            lbl = f"R{FID_TO_HW[fid]}"
                            run_trajs.setdefault(lbl, []).append((float(pose[0]), float(pose[1])))

        net_sent_total += sum(last_sent.values())
        net_drop_total += sum(last_drop.values())

        score = run_running_ticks * max(1, len(run_active_robots))
        if len(run_active_robots) >= 2 and run_running_ticks >= 50 and score > best_score:
            best_score = score
            best_run = {
                "file": os.path.basename(path),
                "ticks": run_running_ticks,
                "duration_s": round(run_t_end - run_t_start, 2) if (run_t_start is not None and run_t_end is not None) else None,
                "trajectories": run_trajs,
            }

    latency_summary = {}
    for n in (1, 2, 3):
        b = by_n_robots[n]
        latency_summary[str(n)] = {
            "samples": len(b["ctrl"]),
            "vision_avg_ms": _mean(b["vis"]),
            "control_avg_ms": _mean(b["ctrl"]),
            "rtt_avg_ms": _mean(b["rtt"]),
            "cte_avg_mm": _mean(b["cte"]),
        }

    return {
        "files_analyzed": len(log_paths),
        "latency_by_active_robots": latency_summary,
        "cte_overall": {
            "samples": len(all_cte),
            "avg_mm": _mean(all_cte),
            "p95_mm": _p95(all_cte),
            "max_mm": round(max(all_cte), 2) if all_cte else None,
        },
        "network_overall": {
            "total_sent": net_sent_total,
            "total_dropped": net_drop_total,
            "drop_rate_pct": round(100.0 * net_drop_total / max(1, net_sent_total), 2),
        },
        "sample_multi_robot_run": {
            "file": best_run["file"] if best_run else None,
            "ticks": best_run["ticks"] if best_run else 0,
            "duration_s": best_run["duration_s"] if best_run else None,
            "robots": sorted(best_run["trajectories"].keys()) if best_run else [],
        },
        "_best_trajectories": best_run["trajectories"] if best_run else {},
        "_best_run_file": best_run["file"] if best_run else "",
    }


def main() -> None:
    parser = argparse.ArgumentParser(description="Analyze run-*.jsonl logs and plot Chapter 5 charts.")
    parser.add_argument("--latest", type=int, default=40, help="Analyze the latest N non-empty log files (0 = all)")
    parser.add_argument("--speedup", nargs=3, type=float, metavar=("T1", "T2", "T3"),
                        help="Optional completion times (s) for 1, 2, 3 robots to plot speedup_chart.png")
    args = parser.parse_args()

    os.makedirs(OUT_DIR, exist_ok=True)
    all_logs = sorted(glob.glob(os.path.join(RUNTIME_DIR, "run-*.jsonl")), key=os.path.getmtime)
    non_empty = [p for p in all_logs if os.path.getsize(p) > 0]
    if args.latest > 0:
        non_empty = non_empty[-args.latest:]

    summary = analyze_logs(non_empty)
    best_trajs = summary.pop("_best_trajectories", {})
    best_file = summary.pop("_best_run_file", "")

    json_path = os.path.join(OUT_DIR, "log_summary.json")
    with open(json_path, "w", encoding="utf-8") as f:
        json.dump(summary, f, indent=2, ensure_ascii=False)

    # 1. Latency Scalability chart (for active robot counts that have samples)
    lat_data = summary["latency_by_active_robots"]
    valid_ns = [n for n in ("1", "2", "3") if lat_data[n]["samples"] > 0]
    if valid_ns:
        x_labels = [f"{n} Robot{'s' if n != '1' else ''}" for n in valid_ns]
        vis_vals = [lat_data[n]["vision_avg_ms"] or 0.0 for n in valid_ns]
        ctrl_vals = [lat_data[n]["control_avg_ms"] or 0.0 for n in valid_ns]
        rtt_vals = [lat_data[n]["rtt_avg_ms"] or 0.0 for n in valid_ns]
        lat_chart = os.path.join(OUT_DIR, "latency_scalability.png")
        save_grouped_bar_chart(
            out_png=lat_chart,
            title="System Loop Latency vs Active Robots",
            subtitle=f"Extracted from {summary['files_analyzed']} real run logs",
            x_labels=x_labels,
            series=[
                ("Vision (ms)", vis_vals, (215, 120, 40)),
                ("Control Loop (ms)", ctrl_vals, (65, 165, 85)),
                ("Wi-Fi RTT (ms)", rtt_vals, (50, 90, 220)),
            ],
            y_label="ms",
        )
        print(f"Saved: {lat_chart}")

    # 2. Sample multi-robot trajectory chart
    if best_trajs:
        traj_chart = os.path.join(OUT_DIR, "trajectory_sample.png")
        save_trajectory_plot(
            out_png=traj_chart,
            title="Measured Multi-Robot Trajectories (2000x1500 mm)",
            subtitle=f"Log: {best_file} | Circle = Start, Dot = End",
            trajectories=best_trajs,
        )
        print(f"Saved: {traj_chart}")

    # 3. Optional Speedup chart
    if args.speedup:
        t1, t2, t3 = args.speedup
        measured = [1.0, round(t1 / t2, 2), round(t1 / t3, 2)]
        amdahl = [round(1.0 / ((1.0 - 0.75) + 0.75 / n), 2) for n in (1, 2, 3)]
        spd_chart = os.path.join(OUT_DIR, "speedup_chart.png")
        save_line_chart(
            out_png=spd_chart,
            title="Multi-Robot Task Completion Speedup",
            subtitle=f"Measured (T1={t1:.1f}s, T2={t2:.1f}s, T3={t3:.1f}s) vs Amdahl (f=0.75)",
            x_labels=["1 Robot", "2 Robots", "3 Robots"],
            series=[
                ("Measured Speedup", measured, (215, 110, 35)),
                ("Amdahl Limit (f=0.75)", amdahl, (110, 120, 135)),
            ],
            y_label="Speedup (x)",
        )
        print(f"Saved: {spd_chart}")

    print("=== LOG ANALYSIS SUMMARY ===")
    print(json.dumps(summary, indent=2, ensure_ascii=False))
    print(f"Saved: {json_path}")


if __name__ == "__main__":
    main()
