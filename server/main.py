import argparse
from concurrent.futures import ThreadPoolExecutor
import json
import math
from pathlib import Path
import sys
import time

BASE_DIR = Path(__file__).resolve().parent
for folder in ('config', 'vision', 'planner', 'control', 'comms'):
    sys.path.insert(0, str(BASE_DIR / folder))

import cv2 as cv
import constants
from cv_main import CV
from cv_visualize import CVVisualizer
from planner_service import PlannerService
from controller_main import (
    ControllerMain,
    STATE_BACKING_OFF,
    STATE_DONE,
    STATE_DRIVING_TO_GOAL,
    STATE_DRIVING_TO_PALLET,
    STATE_FAILED,
    STATE_IDLE,
    STATE_INSERTING_PALLET,
    STATE_RETREATING_GOAL,
    STATE_WAITING_LIFT_DOWN,
    STATE_WAITING_LIFT_UP,
)
from robot_network import RobotNetwork
from task_registry import TaskRegistry
from api_server import WarehouseApiHub, WarehouseApiServer
from sim_harness import SimulatedCV, SimulatedNetwork


def _fid_to_hw(fid):
    mapping = dict(zip(constants.ROBOT_FIDUCIALS, constants.ROBOT_HARDWARE_NUMBERS))
    return mapping[fid]


def _hw_to_fid(hw):
    mapping = dict(zip(constants.ROBOT_HARDWARE_NUMBERS, constants.ROBOT_FIDUCIALS))
    return mapping[hw]


def _angle_diff(a, b):
    return math.atan2(math.sin(a - b), math.cos(a - b))


def _get_pallet_dock_pose(pallet_pose, approach_theta_override=None):
    px, py, p_theta = pallet_pose
    offset = getattr(constants, 'CV_PALLET_OFFSET', 0.0)
    if approach_theta_override is not None:
        approach_theta = float(approach_theta_override) % (2 * math.pi)
    else:
        angle_offset = getattr(constants, 'CV_PALLET_APPROACH_ANGLE_OFFSET', 0.0)
        approach_theta = (p_theta + angle_offset) % (2 * math.pi)
    dock_x = px - offset * math.cos(approach_theta)
    dock_y = py + offset * math.sin(approach_theta)
    return [dock_x, dock_y, approach_theta]


def _choose_pallet_dock_pose(pallet_pose, robot_pose, width, height, obstacles=None, goal_pose=None):
    if not getattr(constants, 'PALLET_OMNI_APPROACH', True) or robot_pose is None:
        return _get_pallet_dock_pose(pallet_pose)

    px, py, p_theta = pallet_pose
    rx, ry, r_theta = robot_pose
    offset = float(getattr(constants, 'CV_PALLET_OFFSET', 95.0))
    angle_offset = float(getattr(constants, 'CV_PALLET_APPROACH_ANGLE_OFFSET', 0.0))
    base_th = (p_theta + angle_offset) % (2 * math.pi)
    direct_in = math.atan2(-(py - ry), px - rx)
    direct_out = math.atan2(-(goal_pose[1] - py), goal_pose[0] - px) if goal_pose is not None else None
    obstacles = obstacles or []

    def _is_clear(dx, dy, run_x, run_y, dock_margin, run_margin):
        if not (dock_margin <= dx <= width - dock_margin and dock_margin <= dy <= height - dock_margin):
            return False
        if not (run_margin <= run_x <= width - run_margin and run_margin <= run_y <= height - run_margin):
            return False
        for obs in obstacles:
            ox, oy = obs[0], obs[1]
            if math.hypot(ox - px, oy - py) <= 30.0:
                continue
            if math.hypot(dx - ox, dy - oy) < 135.0 or math.hypot(run_x - ox, run_y - oy) < 135.0:
                return False
        return True

    # Pick among the 4 true perpendicular pallet faces so forks enter cleanly without hitting corners
    candidates = []
    for k in range(4):
        th = (base_th + k * (math.pi / 2.0)) % (2 * math.pi)
        dx = px - offset * math.cos(th)
        dy = py + offset * math.sin(th)
        run_x = px - (offset + 120.0) * math.cos(th)
        run_y = py + (offset + 120.0) * math.sin(th)
        out_cost = 2.0 * abs(_angle_diff(th, direct_out)) if direct_out is not None else 0.0
        in_cost = 0.6 * abs(_angle_diff(th, direct_in)) + 0.15 * abs(_angle_diff(th, r_theta))
        cost = out_cost + in_cost
        candidates.append((cost, th, dx, dy, run_x, run_y))
    candidates.sort(key=lambda item: item[0])

    for dock_margin, run_margin in ((130.0, 100.0), (70.0, 60.0)):
        for _, th, dx, dy, run_x, run_y in candidates:
            if _is_clear(dx, dy, run_x, run_y, dock_margin, run_margin):
                return [dx, dy, th]

    for _, th, dx, dy, _, _ in candidates:
        if 15.0 <= dx < width - 15.0 and 15.0 <= dy < height - 15.0:
            return [dx, dy, th]

    return _get_pallet_dock_pose(pallet_pose, approach_theta_override=direct_in)


def _get_goal_dock_pose(goal_pose):
    gx, gy, g_theta = goal_pose
    offset = getattr(constants, 'CV_GOAL_OFFSET', 0.0)
    angle_offset = getattr(constants, 'CV_GOAL_APPROACH_ANGLE_OFFSET', 0.0)
    approach_theta = (g_theta + angle_offset) % (2 * math.pi)
    dock_x = gx - offset * math.cos(approach_theta)
    dock_y = gy + offset * math.sin(approach_theta)
    return [dock_x, dock_y, approach_theta]


def _sync_visualizer_paths(visualizer, controller):
    active_by_fid = controller.get_active_paths_by_fid()
    fids = sorted(active_by_fid.keys())
    paths = [active_by_fid[fid] for fid in fids]
    visualizer.set_paths(paths, fids)


def _handle_manual_command(hw, payload, network, controller, hub):
    if hw not in constants.ROBOT_HARDWARE_NUMBERS:
        raise ValueError(f"Unknown robot hw_id {hw}")
    if "enabled" in payload:
        enabled = bool(payload["enabled"])
        controller.set_manual_override(hw, enabled)
        hub.add_event(
            f"R{hw}: {'Bật lái tay (Manual)' if enabled else 'Trả về tự động (Auto)'}",
            "warn" if enabled else "info",
        )
        if not enabled:
            network.stop_robot(hw)

    if any(k in payload for k in ("v", "w", "action")):
        controller.set_manual_override(hw, True)
        v = float(payload.get("v", 0.0))
        w = float(payload.get("w", 0.0))
        action = int(payload.get("action", 0))
        if hasattr(network, "send_velocity"):
            ok = network.send_velocity(hw, v, w, pallet_action=action)
        else:
            ok = network.send_command(hw, 90, 90, pallet_action=action)
        if not ok:
            raise RuntimeError(f"Failed sending manual command to R{hw}")
        return {"hw_id": hw, "v": v, "w": w, "action": action}

    if "l" in payload or "r" in payload:
        controller.set_manual_override(hw, True)
        l_pwm = int(payload.get("l", 90))
        r_pwm = int(payload.get("r", 90))
        action = int(payload.get("action", 0))
        if not network.send_command(hw, l_pwm, r_pwm, pallet_action=action):
            raise RuntimeError(f"Failed sending manual PWM to R{hw}")
        return {"hw_id": hw, "l": l_pwm, "r": r_pwm, "action": action}

    return {"hw_id": hw, "manual": controller.is_manual_override(hw)}


def _build_api_snapshot(
    mode_label,
    dispatch_running,
    estopped,
    auto_dispatch,
    fps,
    vis_lat_ms,
    width,
    height,
    markers,
    controller,
    network,
    registry,
    disabled_hw_ids,
    assigned_tasks,
    vision,
    ctrl_lat_ms=None,
):
    net_stats = network.get_stats()
    ctrl_statuses = controller.get_status()
    ctrl_by_hw = {s["hw_id"]: s for s in ctrl_statuses.values()}
    active_paths = controller.get_active_paths_by_fid()

    robots_out = []
    for fid, hw in zip(constants.ROBOT_FIDUCIALS, constants.ROBOT_HARDWARE_NUMBERS):
        pose = markers.get(fid)
        st = ctrl_by_hw.get(hw, {})
        ns = net_stats.get(hw, {})
        robots_out.append({
            "hw_id": hw,
            "fid_id": fid,
            "visible": pose is not None,
            "pose": [round(float(v), 2) for v in pose] if pose is not None else None,
            "state": st.get("state", "MANUAL" if controller.is_manual_override(hw) else STATE_IDLE),
            "wp_idx": int(st.get("wp_idx", 0)),
            "total_wp": int(st.get("total_wp", 0)),
            "busy": controller.is_robot_busy(hw),
            "disabled": hw in disabled_hw_ids,
            "manual": controller.is_manual_override(hw),
            "paused_marker": bool(st.get("paused_marker", False)),
            "yield_collision": bool(st.get("yield_collision", False)),
            "cross_track_mm": st.get("cross_track_mm"),
            "latency_ms": st.get("latency_ms"),
            "dock_attempts": int(st.get("dock_attempts", 0)),
            "deadlock_backoffs": int(st.get("deadlock_backoffs", 0)),
            "yield_count": int(st.get("yield_count", 0)),
            "cmd_vw": [round(float(v), 1) for v in st.get("cmd_vw", (0.0, 0.0))],
            "rtt_ms": ns.get("rtt_ms"),
            "imu_yaw": ns.get("imu_yaw"),
            "imu_gz": ns.get("imu_gz"),
            "reconnecting": bool(ns.get("reconnecting", False)),
            "assigned_pallet": assigned_tasks[hw]["pallet_id"] if hw in assigned_tasks else None,
            "assigned_goal": assigned_tasks[hw]["goal_id"] if hw in assigned_tasks else None,
            "path": active_paths.get(fid, []),
        })

    reg_snap = registry.get_snapshot()
    tasks_by_pallet = {t["pallet_id"]: t for t in reg_snap["tasks"]}
    used_goals = {
        t["goal_id"] for t in reg_snap["tasks"]
        if t["goal_id"] is not None and (t["state"] != "PENDING" or t.get("manual"))
    }

    pallets_out = []
    for pid in constants.PALLET_FIDUCIALS:
        if pid not in markers:
            continue
        p = markers[pid]
        t_info = tasks_by_pallet.get(pid, {})
        pallets_out.append({
            "id": pid,
            "pose": [round(float(v), 2) for v in p],
            "dock_pose": [round(float(v), 2) for v in _get_pallet_dock_pose(p)],
            "state": t_info.get("state", "PENDING"),
            "goal_id": t_info.get("goal_id"),
            "robot_id": t_info.get("robot_id"),
        })

    goals_out = []
    for gid in constants.GOAL_FIDUCIALS:
        if gid not in markers:
            continue
        goals_out.append({
            "id": gid,
            "pose": [round(float(v), 2) for v in markers[gid]],
            "dock_pose": [round(float(v), 2) for v in _get_goal_dock_pose(markers[gid])],
            "occupied": gid in used_goals,
        })

    if estopped:
        server_state = "ESTOP"
    elif controller.is_paused():
        server_state = "PAUSED"
    elif not dispatch_running:
        server_state = "WAITING_APP"
    elif registry.all_delivered() and not assigned_tasks:
        server_state = "COMPLETED"
    else:
        server_state = "RUNNING"

    corners_px = vision.cv_GetCornerPositions() if hasattr(vision, "cv_GetCornerPositions") else []
    corners_out = [[round(float(c[0]), 1), round(float(c[1]), 1)] for c in corners_px]

    return {
        "mode": mode_label,
        "server_state": server_state,
        "auto_dispatch": bool(auto_dispatch),
        "paused": bool(controller.is_paused()),
        "fps": round(fps, 1),
        "vision_latency_ms": vis_lat_ms,
        "control_latency_ms": ctrl_lat_ms,
        "sandbox": {
            "width_mm": int(width),
            "height_mm": int(height),
            "buffer_percent": float(constants.CV_SANDBOX_IMAGE_BUFFER_PERCENT),
        },
        "robots": robots_out,
        "pallets": pallets_out,
        "goals": goals_out,
        "corners": corners_out,
        "orders": reg_snap,
    }


def main(argv=None):
    parser = argparse.ArgumentParser(description="PARROT Multi-Robot Warehouse Server")
    parser.add_argument("--wait-app", action="store_true", help="Wait for Start or order from App instead of auto-starting immediately")
    parser.add_argument("--sim", action="store_true", help="Run hardware-free simulator instead of physical camera & ESP32")
    parser.add_argument("--sim-robots", type=int, default=2, choices=[1, 2, 3], help="Number of simulated robots (1..3)")
    parser.add_argument("--no-viz", action="store_true", help="Disable OpenCV GUI window")
    parser.add_argument("--api-port", type=int, default=8000, help="REST API port (0 to disable)")
    parser.add_argument("--max-runtime-s", type=float, default=0.0, help="Optional max runtime in seconds (0 = unlimited)")
    parser.add_argument("--robots", type=str, default=None, help="Comma-separated robot hardware IDs to control (e.g. 1 or 1,3)")
    args = parser.parse_args(argv)

    registry = TaskRegistry(None, constants.PALLET_FIDUCIALS, constants.GOAL_FIDUCIALS)
    if args.sim:
        network = SimulatedNetwork(constants.ROBOT_HARDWARE_NUMBERS)
        vision = SimulatedCV(network, num_robots=args.sim_robots, tick_sleep=0.03)
        mode_label = "sim"
    else:
        network = RobotNetwork(debug=False, reconnect_grace_s=getattr(constants, 'NET_RECONNECT_GRACE_S', 6.0))
        vision = CV()
        mode_label = "real"

    controller = ControllerMain(network)
    visualizer = CVVisualizer()

    auto_dispatch = not args.wait_app
    dispatch_running = not args.wait_app
    estopped = False
    disabled_hw_ids = set()
    assigned_tasks = {}  # hw_id -> task dict
    known_robots = set()
    last_reconnects = {}
    run_start_at = time.monotonic()
    next_plan_try_at = run_start_at + (0.0 if args.sim else 2.0)
    last_wait_message = 0.0
    last_snapshot_at = 0.0
    last_cam_update_at = 0.0
    last_viz_at = 0.0
    last_log_flush_at = time.monotonic()
    fps_ema = 30.0
    last_loop_at = time.monotonic()
    plan_executor = ThreadPoolExecutor(max_workers=1)
    plan_future = None
    plan_meta = None

    hub = WarehouseApiHub(initial_auto_dispatch=auto_dispatch, mode_label=mode_label)
    hub.add_event(
        f"Server khởi động ({'Mô phỏng' if args.sim else 'Thực tế'})"
        + (" — đang chờ lệnh từ App" if args.wait_app else " — tự động chạy"),
        "info",
    )
    api_server = WarehouseApiServer(hub, port=args.api_port) if args.api_port > 0 else None

    log_file = None
    try:
        planner = PlannerService(num_robots=len(constants.ROBOT_HARDWARE_NUMBERS))
        if not planner.is_available:
            raise RuntimeError('Build planner_core before starting')

        vision.start_camera(constants.WEBCAM_ID)
        vision.cv_InitComputerVision()
        if args.sim:
            allowed_hw_ids = set(constants.ROBOT_HARDWARE_NUMBERS)
        elif args.robots:
            parsed_hw = {int(tok.strip()) for tok in args.robots.split(",") if tok.strip()}
            allowed_hw_ids = {hw for hw in parsed_hw if hw in constants.ROBOT_HARDWARE_NUMBERS}
            if not allowed_hw_ids:
                raise ValueError(f"Invalid --robots value: {args.robots}")
        else:
            with ThreadPoolExecutor(max_workers=max(1, len(constants.ROBOT_HARDWARE_NUMBERS))) as probe_pool:
                probe_results = dict(zip(
                    constants.ROBOT_HARDWARE_NUMBERS,
                    probe_pool.map(
                        lambda hw: network.ping(hw, timeout=0.8) or network.ping(hw, timeout=0.8),
                        constants.ROBOT_HARDWARE_NUMBERS,
                    ),
                ))
            online_hw = {hw for hw, ok in probe_results.items() if ok}
            if online_hw:
                allowed_hw_ids = online_hw
            else:
                print("[NET WARN] Không robot nào phản hồi ping lúc khởi động — dùng toàn đội xe.")
                allowed_hw_ids = set(constants.ROBOT_HARDWARE_NUMBERS)
        print(f"[NET] Active robots: {sorted(allowed_hw_ids)}")
        if api_server is not None:
            api_server.start()

        runtime = BASE_DIR / 'runtime'
        runtime.mkdir(exist_ok=True)
        log_file = (runtime / f'run-{time.time_ns()}.jsonl').open('w', encoding='utf-8')
        print('q/ESC: stop; e: stop.')

        while True:
            if args.max_runtime_s > 0.0 and (time.monotonic() - run_start_at) >= args.max_runtime_s:
                print("[SERVER] Reached max_runtime_s; stopping cleanly.")
                break

            # 1. Process App API commands cleanly on main loop thread
            for cmd in hub.pop_commands():
                ctype = cmd["type"]
                payload = cmd["payload"]
                try:
                    if ctype == "start":
                        estopped = False
                        dispatch_running = True
                        controller.resume_all()
                        if "auto_dispatch" in payload:
                            auto_dispatch = bool(payload["auto_dispatch"])
                        hub.add_event("App: Bắt đầu vận hành kho", "info")
                        cmd["result"] = {"dispatch_running": True}
                    elif ctype == "pause":
                        controller.pause_all()
                        hub.add_event("App: Tạm dừng toàn đội xe", "warn")
                        cmd["result"] = {"paused": True}
                    elif ctype == "resume":
                        estopped = False
                        controller.resume_all()
                        hub.add_event("App: Tiếp tục chạy", "info")
                        cmd["result"] = {"paused": False}
                    elif ctype == "estop":
                        estopped = True
                        dispatch_running = False
                        if plan_meta is not None:
                            plan_meta["cancelled"] = True
                        controller.pause_all()
                        for hw in constants.ROBOT_HARDWARE_NUMBERS:
                            network.stop_robot(hw)
                            if hw in assigned_tasks:
                                registry.fail_robot_task(hw)
                                assigned_tasks.pop(hw, None)
                            controller.clear_robot(hw)
                        _sync_visualizer_paths(visualizer, controller)
                        hub.add_event("E-STOP: Dừng khẩn cấp toàn bộ robot!", "error")
                        cmd["result"] = {"estopped": True}
                    elif ctype == "mode":
                        if "auto_dispatch" in payload:
                            auto_dispatch = bool(payload["auto_dispatch"])
                            hub.add_event(
                                f"Chế độ phân công: {'Tự động toàn kho' if auto_dispatch else 'Theo đơn App'}",
                                "info",
                            )
                        cmd["result"] = {"auto_dispatch": auto_dispatch}
                    elif ctype == "create_order":
                        order = registry.create_manual_order(
                            int(payload["pallet_id"]), int(payload["goal_id"])
                        )
                        estopped = False
                        dispatch_running = True
                        controller.resume_all()
                        hub.add_event(
                            f"Tạo đơn mới: Pallet P{order['pallet_id']} -> G{order['goal_id']}",
                            "info",
                        )
                        cmd["result"] = order
                    elif ctype == "cancel_order":
                        ok = registry.cancel_order(int(payload["pallet_id"]))
                        if not ok:
                            raise ValueError("Chỉ hủy được đơn đang chờ (PENDING)")
                        hub.add_event(f"Đã hủy đơn Pallet P{payload['pallet_id']}", "warn")
                        cmd["result"] = {"cancelled": True}
                    elif ctype == "disable_robot":
                        hw = int(payload["hw_id"])
                        disabled = bool(payload.get("disabled", False))
                        if disabled:
                            disabled_hw_ids.add(hw)
                            network.stop_robot(hw)
                            hub.add_event(f"R{hw}: Đưa vào bảo trì (tạm ngừng giao việc)", "warn")
                        else:
                            disabled_hw_ids.discard(hw)
                            hub.add_event(f"R{hw}: Sẵn sàng nhận việc trở lại", "info")
                        cmd["result"] = {"hw_id": hw, "disabled": disabled}
                    elif ctype == "manual_robot":
                        cmd["result"] = _handle_manual_command(
                            int(payload["hw_id"]), payload, network, controller, hub
                        )
                    else:
                        raise ValueError(f"Unknown command type: {ctype}")
                except Exception as exc:
                    cmd["ok"] = False
                    cmd["error"] = str(exc)
                finally:
                    if cmd["event"] is not None:
                        cmd["event"].set()

            fresh_frame = vision.cv_runLocalizer()
            if not fresh_frame:
                if not args.no_viz:
                    key = cv.waitKey(1) & 0xff
                    if key in (ord('q'), ord('e'), 27):
                        break
                if assigned_tasks and vision.frame_age() > constants.CV_STALE_PAUSE_S:
                    controller.hold_stale()
                time.sleep(0.002)
                continue

            now = time.monotonic()
            dt_loop = now - last_loop_at
            last_loop_at = now
            if dt_loop > 1e-4:
                fps_ema = 0.85 * fps_ema + 0.15 * min(1.0 / dt_loop, 60.0)

            cap_at = vision.last_captured_at()
            vis_lat_ms = round(max(0.0, now - cap_at) * 1000.0, 1) if cap_at is not None else None
            vision.assert_fresh()
            network.check_health()
            net_stats = network.get_stats() if hasattr(network, "get_stats") else {}
            for hw_stat, sdata in net_stats.items():
                cur_rec = int(sdata.get("reconnects", 0))
                prev_rec = last_reconnects.get(hw_stat, 0)
                if cur_rec > prev_rec:
                    last_reconnects[hw_stat] = cur_rec
                    if controller.get_robot_state(hw_stat) in (STATE_DRIVING_TO_GOAL, STATE_WAITING_LIFT_DOWN):
                        network.lift_pallet(hw_stat)
                        hub.add_event(f"R{hw_stat}: Mất rồi nối lại WiFi khi đang chở hàng — tự gửi lại lệnh giữ càng", "warn")
                        print(f"[RECOVERY] R{hw_stat} reconnected while carrying -> re-sent PALLET_ACTION_LIFT_UP")
            markers = vision.cv_GetMarkerPositionsMM()
            if args.sim:
                robots = [fid for fid in constants.ROBOT_FIDUCIALS if fid in markers]
            else:
                robots = [
                    fid for fid in constants.ROBOT_FIDUCIALS
                    if fid in markers
                    and _fid_to_hw(fid) in allowed_hw_ids
                    and vision.is_marker_fresh(fid, max_missed_frames=5, max_age_s=1.0, now=now)
                ]
            if known_robots:
                vision.assert_fresh(known_robots)
            known_robots.update(robots)

            # 2. Retire completed / failed robots immediately so they can accept the next task
            finished_any = False
            for hw in list(assigned_tasks.keys()):
                if not controller.is_robot_busy(hw):
                    st = controller.get_robot_state(hw)
                    if st == STATE_DONE:
                        done_task = registry.complete_robot_task(hw)
                        if done_task:
                            hub.add_event(
                                f"R{hw} hoàn thành giao P{done_task['pallet_id']} -> G{done_task['goal_id']}",
                                "success",
                            )
                            print(f"[DONE] R{hw}: P{done_task['pallet_id']} -> G{done_task['goal_id']}")
                    elif st == STATE_FAILED:
                        blocked_replan = controller.is_replan_blocked(hw)
                        fail_task, requeued = registry.requeue_robot_task(
                            hw, max_requeues=10 if blocked_replan else 2
                        )
                        controller.clear_robot(hw)
                        if fail_task:
                            if requeued:
                                if blocked_replan:
                                    next_plan_try_at = now
                                    hub.add_event(
                                        f"R{hw} bị chặn trên đường tới P{fail_task['pallet_id']} — lập lại đường đi vòng qua",
                                        "warn",
                                    )
                                else:
                                    next_plan_try_at = max(next_plan_try_at, now + 0.8)
                                    hub.add_event(
                                        f"R{hw} gắp P{fail_task['pallet_id']} lệch — lập lại đường đi (lần {fail_task['requeues']})",
                                        "warn",
                                    )
                            else:
                                hub.add_event(
                                    f"R{hw} gắp/trả P{fail_task['pallet_id']} thất bại",
                                    "error",
                                )
                    assigned_tasks.pop(hw, None)
                    finished_any = True

            if finished_any:
                _sync_visualizer_paths(visualizer, controller)
                visualizer.reset_trails()

            width, height = vision.cv_GetSandboxSize()

            # 3. Dynamic Per-Robot Dispatch: async C++ replanning so main control loop never blocks
            if plan_future is not None and plan_future.done():
                meta = plan_meta
                fut = plan_future
                plan_future = None
                plan_meta = None
                try:
                    paths, assignments = fut.result()
                    if not meta["cancelled"] and not estopped and not controller.is_paused():
                        dispatched_now = 0
                        for fid, path, t_idx in zip(meta["idle_fids"], paths, assignments):
                            if t_idx < 0 or not path:
                                continue
                            hw = _fid_to_hw(fid)
                            task = meta["pending_tasks"][t_idx]
                            if (
                                hw in assigned_tasks
                                or hw in disabled_hw_ids
                                or controller.is_manual_override(hw)
                                or controller.is_robot_busy(hw)
                                or task.get("state") != "PENDING"
                            ):
                                continue
                            g_pose = markers.get(task['goal_id'], meta["goal_markers"][t_idx])
                            task['approach_theta'] = meta["pallet_docks"][t_idx][2]
                            controller.assign_robot_path(hw, path, start_time=time.monotonic())
                            registry.assign_single(task, hw, delivery_pose=g_pose)
                            assigned_tasks[hw] = task
                            dispatched_now += 1
                            hub.add_event(f"Giao R{hw}: Pallet P{task['pallet_id']} -> G{task['goal_id']}", "info")
                            print(f"[ASSIGN] R{hw} (fid={fid}): P{task['pallet_id']} -> G{task['goal_id']}")
                        if dispatched_now > 0:
                            _sync_visualizer_paths(visualizer, controller)
                except RuntimeError as plan_err:
                    next_plan_try_at = now + 1.5
                    hub.add_event(f"Chờ tìm đường: {plan_err}", "warn")
                    print(f"[PLAN WARN] {plan_err}")

            if dispatch_running and not controller.is_paused() and plan_future is None and now >= next_plan_try_at:
                pending_tasks = registry.pending_dispatchable(markers, auto_mode=auto_dispatch)
                idle_fids = [
                    fid for fid in robots
                    if _fid_to_hw(fid) not in assigned_tasks
                    and _fid_to_hw(fid) not in disabled_hw_ids
                    and not controller.is_manual_override(_fid_to_hw(fid))
                    and not controller.is_robot_busy(_fid_to_hw(fid))
                ]

                if pending_tasks and idle_fids:
                    vision.assert_fresh(idle_fids)
                    dispatch_fids = list(idle_fids)
                    if len(idle_fids) > len(pending_tasks):
                        cand_fids = list(idle_fids)
                        dispatch_fids = []
                        for t in pending_tasks:
                            p_marker = markers[t['pallet_id']]
                            best_f = min(
                                cand_fids,
                                key=lambda f: math.hypot(markers[f][0] - p_marker[0], markers[f][1] - p_marker[1]),
                            )
                            cand_fids.remove(best_f)
                            dispatch_fids.append(best_f)
                    poses = [list(markers[fid]) for fid in dispatch_fids]
                    goals = [_get_goal_dock_pose(markers[t['goal_id']]) for t in pending_tasks]
                    goal_markers = [list(markers[t['goal_id']]) for t in pending_tasks]

                    busy_or_pending_pallets = {t['pallet_id'] for t in pending_tasks} | {
                        t['pallet_id'] for t in assigned_tasks.values()
                    }
                    unpicked_states = {
                        STATE_DRIVING_TO_PALLET,
                        STATE_INSERTING_PALLET,
                        STATE_BACKING_OFF,
                        STATE_WAITING_LIFT_UP,
                    }
                    obstacles = [
                        list(markers[fid]) for fid in constants.PALLET_FIDUCIALS
                        if fid in markers and fid not in busy_or_pending_pallets
                    ]
                    for ahw, atask in assigned_tasks.items():
                        if atask['pallet_id'] in markers and controller.get_robot_state(ahw) in unpicked_states:
                            obstacles.append(list(markers[atask['pallet_id']]))
                    for delivered in registry.tasks.values():
                        if delivered['state'] == 'DELIVERED':
                            if 'delivery_pose' in delivered:
                                obstacles.append(list(delivered['delivery_pose']))
                            elif delivered['pallet_id'] in markers:
                                obstacles.append(list(markers[delivered['pallet_id']]))
                    dispatch_set = set(dispatch_fids)
                    for parked_fid in robots:
                        phw = _fid_to_hw(parked_fid)
                        if parked_fid not in dispatch_set and (
                            not controller.is_robot_busy(phw) or controller.is_robot_yielding(phw)
                        ):
                            obstacles.append(list(markers[parked_fid]))

                    pallets = []
                    available_match_fids = list(dispatch_fids)
                    for t in pending_tasks:
                        p_marker = markers[t['pallet_id']]
                        best_fid = None
                        if available_match_fids:
                            best_fid = min(
                                available_match_fids,
                                key=lambda f: math.hypot(markers[f][0] - p_marker[0], markers[f][1] - p_marker[1]),
                            )
                            available_match_fids.remove(best_fid)
                        else:
                            best_fid = min(
                                dispatch_fids,
                                key=lambda f: math.hypot(markers[f][0] - p_marker[0], markers[f][1] - p_marker[1]),
                            )
                        task_obs = obstacles + [
                            list(markers[other['pallet_id']])
                            for other in pending_tasks
                            if other['pallet_id'] != t['pallet_id'] and other['pallet_id'] in markers
                        ]
                        pallets.append(_choose_pallet_dock_pose(
                            p_marker, markers[best_fid], width, height, task_obs, goal_pose=markers[t['goal_id']]
                        ))

                    try:
                        for pose in poses + pallets + goals:
                            if not (0 <= pose[0] < width and 0 <= pose[1] < height):
                                raise RuntimeError(f'Pose outside calibrated field (kiem tra huong mui ten pallet/goal): {pose}')
                        reserved_snapshot = controller.get_remaining_paths_for_planner(now)
                        map_snapshot = [int(width), int(height)]

                        def _run_plan_job(m_size=map_snapshot, p_poses=poses, p_pal=pallets, p_goal=goals, p_obs=obstacles, p_res=reserved_snapshot):
                            res_paths = planner.plan_trajectories(
                                m_size,
                                p_poses,
                                p_pal,
                                p_goal,
                                obstacle_poses=p_obs,
                                reserved_paths=p_res,
                            )
                            return res_paths, list(planner.last_assignments)

                        plan_meta = {
                            "idle_fids": list(dispatch_fids),
                            "pending_tasks": list(pending_tasks),
                            "pallet_docks": [list(p) for p in pallets],
                            "goal_markers": goal_markers,
                            "cancelled": False,
                        }
                        plan_future = plan_executor.submit(_run_plan_job)
                    except RuntimeError as plan_err:
                        next_plan_try_at = now + 1.5
                        hub.add_event(f"Chờ tìm đường: {plan_err}", "warn")
                        print(f"[PLAN WARN] {plan_err}")
                elif (not pending_tasks or not idle_fids) and not assigned_tasks:
                    if now - last_wait_message >= 2.5:
                        visible_pallets = [fid for fid in constants.PALLET_FIDUCIALS if fid in markers]
                        visible_goals = [fid for fid in constants.GOAL_FIDUCIALS if fid in markers]
                        print(
                            f"[WAIT] robots={robots} pallets={visible_pallets} goals={visible_goals} "
                            f"pending={len(pending_tasks)} auto={auto_dispatch}"
                        )
                        last_wait_message = now

            # 4. Run closed-loop outer controller & idle heartbeats
            live_pallet_poses = {
                hw: _get_pallet_dock_pose(markers[t['pallet_id']], approach_theta_override=t.get("approach_theta"))
                for hw, t in assigned_tasks.items()
                if t['pallet_id'] in markers
            }
            carrying_states = {STATE_DRIVING_TO_GOAL, STATE_WAITING_LIFT_DOWN, STATE_RETREATING_GOAL}
            carried_pallet_ids = {
                atask['pallet_id']
                for ahw, atask in assigned_tasks.items()
                if controller.get_robot_state(ahw) in carrying_states
            }
            other_pallet_poses = {
                hw: [
                    markers[pid] for pid in constants.PALLET_FIDUCIALS
                    if pid in markers and pid != t['pallet_id'] and pid not in carried_pallet_ids
                ]
                for hw, t in assigned_tasks.items()
            }
            controller.run_one_tick(
                vision, live_pallet_poses=live_pallet_poses, other_pallet_poses=other_pallet_poses
            )
            visualizer.set_wheel_speeds(controller.get_wheel_speeds())
            visualizer.set_wp_progress(controller.get_progress_by_fid())

            for fid in robots:
                hw = _fid_to_hw(fid)
                if (
                    hw in allowed_hw_ids
                    and hw not in assigned_tasks
                    and not controller.is_manual_override(hw)
                    and not controller.is_robot_busy(hw)
                ):
                    network.stop_robot(hw)

            ctrl_lat_ms = round(max(0.0, time.monotonic() - cap_at) * 1000.0, 1) if cap_at is not None else None

            # 5. Visualization & App telemetry (10 Hz JSON snapshot, <= 14 Hz GUI viz, <= 4 Hz JPEG only if viewer connected)
            if not args.no_viz:
                if now - last_viz_at >= 0.07:
                    frame = visualizer.visualize(vision)
                    last_viz_at = now
                    if frame is not None and (now - last_cam_update_at >= 0.25):
                        hub.update_camera_frame(frame)
                        last_cam_update_at = now
                    key = cv.waitKey(1) & 0xff
                    if key in (ord('q'), ord('e'), 27):
                        break
            elif hub.should_capture_camera_frame() and (now - last_cam_update_at >= 0.25):
                frame = visualizer.render(vision)
                if frame is not None:
                    hub.update_camera_frame(frame)
                    last_cam_update_at = now

            if now - last_snapshot_at >= 0.10:
                hub.update_snapshot(_build_api_snapshot(
                    mode_label=mode_label,
                    dispatch_running=dispatch_running,
                    estopped=estopped,
                    auto_dispatch=auto_dispatch,
                    fps=fps_ema,
                    vis_lat_ms=vis_lat_ms,
                    width=width,
                    height=height,
                    markers=markers,
                    controller=controller,
                    network=network,
                    registry=registry,
                    disabled_hw_ids=disabled_hw_ids,
                    assigned_tasks=assigned_tasks,
                    vision=vision,
                    ctrl_lat_ms=ctrl_lat_ms,
                ))
                last_snapshot_at = now

            log_file.write(json.dumps(dict(
                at=time.monotonic(),
                frame_id=getattr(vision, '_localized_frame_id', -1),
                state='RUNNING' if assigned_tasks else 'IDLE',
                vision_latency_ms=vis_lat_ms,
                control_latency_ms=ctrl_lat_ms,
                markers=markers,
                controllers=controller.get_status(),
                network=network.get_stats(),
            )) + '\n')
            if now - last_log_flush_at >= 1.5:
                log_file.flush()
                last_log_flush_at = now

            # Preserve standalone batch termination when not in --wait-app mode
            if not args.wait_app and auto_dispatch and not assigned_tasks and plan_future is None and registry.all_delivered():
                print('All tasks observed in this run completed by controller; finished.')
                break
    except KeyboardInterrupt:
        print('Stopped by operator')
    except Exception as exc:
        print(f'[FAULT] {exc}')
        raise
    finally:
        plan_executor.shutdown(wait=False, cancel_futures=True)
        if api_server is not None:
            api_server.stop()
        network.stop_all(blocking=True)
        network.close()
        vision.stop_camera()
        if not args.no_viz:
            cv.destroyAllWindows()
        if log_file:
            log_file.close()


if __name__ == '__main__':
    main()
