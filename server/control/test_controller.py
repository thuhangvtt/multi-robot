
import sys
import os
import math
import time

if sys.stdout and hasattr(sys.stdout, 'reconfigure'):
    try:
        sys.stdout.reconfigure(encoding='utf-8', errors='replace')
    except Exception:
        pass
if sys.stderr and hasattr(sys.stderr, 'reconfigure'):
    try:
        sys.stderr.reconfigure(encoding='utf-8', errors='replace')
    except Exception:
        pass


BASE_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(BASE_DIR, 'config'))
sys.path.insert(0, os.path.join(BASE_DIR, 'control'))
sys.path.insert(0, os.path.join(BASE_DIR, 'comms'))

import constants
from controller_main import ControllerMain, _normalize_angle



class MockRobotNetwork:
    def __init__(self, verbose=False):
        self.verbose = verbose
        self.last_cmd = {}
        self.cmd_history = []
        self.cmd_count = 0

    def check_health(self):
        pass

    def get_rtt(self, hw):
        return 0.02

    def send_velocity(self, robot_hw_id, linear_mm_s, angular_deg_s, pallet_action=0, blocking=False):
        cmd = ("vw", float(linear_mm_s), float(angular_deg_s), int(pallet_action))
        self.last_cmd[robot_hw_id] = cmd
        self.cmd_history.append((robot_hw_id, cmd))
        self.cmd_count += 1
        if self.verbose:
            print(f"  [Net] R{robot_hw_id} VW=({linear_mm_s:.1f},{angular_deg_s:.1f}) action={pallet_action}")
        return True

    def send_command(self, robot_hw_id, left_pwm, right_pwm,
                     electromagnet=0, blocking=False):
        cmd = ("pwm", int(left_pwm), int(right_pwm), int(electromagnet))
        self.last_cmd[robot_hw_id] = cmd
        self.cmd_history.append((robot_hw_id, cmd))
        self.cmd_count += 1
        if self.verbose:
            print(f"  [Net] R{robot_hw_id} PWM=({left_pwm},{right_pwm}) action={electromagnet}")
        return True

    def stop_robot(self, robot_hw_id, blocking=False):
        return self.send_command(robot_hw_id, 90, 90)

    def stop_all(self, blocking=True):
        pass



class MockCV:
   
    STEP_MM        = 15.0   # mm mỗi tick
    STEP_THETA_RAD = 0.08   # rad mỗi tick

    def __init__(self, initial_poses, fid_map):
       
        self._poses   = {fid: list(p) for fid, p in initial_poses.items()}
        self._fid_map = fid_map
        self._targets = {}
        self._fresh_map = {fid: True for fid in initial_poses}
        self._missed_map = {fid: 0 for fid in initial_poses}

    def set_targets(self, targets):
        self._targets = targets

    def set_marker_fresh(self, fid, fresh):
        self._fresh_map[fid] = bool(fresh)

    def set_missed_frames(self, fid, missed):
        self._missed_map[fid] = int(missed)

    def marker_missed_frames(self, fid):
        return self._missed_map.get(fid, 0)

    def is_marker_fresh(self, fid, max_missed_frames=2, max_age_s=None, now=None):
        return self._fresh_map.get(fid, True)

    def last_captured_at(self):
        return time.monotonic()

    def assert_fresh(self, fid_ids=()):
        pass

    def cv_GetRobotPositionsMM(self):

        for fid, pose in self._poses.items():
            if fid in self._targets:
                tx, ty, ttheta = self._targets[fid]
                dx = tx - pose[0]
                dy = ty - pose[1]
                dist = math.sqrt(dx*dx + dy*dy)
                if dist > self.STEP_MM:
                    pose[0] += dx / dist * self.STEP_MM
                    pose[1] += dy / dist * self.STEP_MM
                else:
                    pose[0] = tx
                    pose[1] = ty
       
                dtheta = _normalize_angle(ttheta - pose[2])
                if abs(dtheta) > self.STEP_THETA_RAD:
                    pose[2] += math.copysign(self.STEP_THETA_RAD, dtheta)
                else:
                    pose[2] = ttheta

        poses   = list(self._poses.values())
        fid_ids = list(self._poses.keys())
        return poses, fid_ids



ROBOT_HW_IDS = [1, 2]

PATH_ROBOT_0 = [
    [300.0, 300.0, 0.0,    0.0,  0],
    [500.0, 350.0, 0.0,    1.0,  0],
    [700.0, 450.0, 0.0,    2.0,  0],
    [800.0, 500.0, 0.0,    3.0,  1],  
    [1000.0, 500.0, 0.0,   4.0,  0],
    [1200.0, 500.0, 0.0,   5.0,  0],
    [1500.0, 500.0, 0.0,   6.0,  2],   
]

PATH_ROBOT_1 = [
    [300.0,  1200.0, 0.0,  0.0,  0],
    [500.0,  1100.0, 0.0,  1.0,  0],
    [700.0,  1050.0, 0.0,  2.0,  0],
    [800.0,  1000.0, 0.0,  3.0,  1],   
    [1000.0, 1000.0, 0.0,  4.0,  0],
    [1300.0, 1000.0, 0.0,  5.0,  0],
    [1500.0, 1000.0, 0.0,  6.0,  2],   
]


def test_full_mission():
    print("\n[Test 1] Mô phỏng toàn bộ nhiệm vụ...")

    net  = MockRobotNetwork(verbose=False)
    ctrl = ControllerMain(net)

    paths = [PATH_ROBOT_0, PATH_ROBOT_1]
    ctrl.load_paths(paths, ROBOT_HW_IDS)

    initial_poses = {
        0: [300.0, 300.0, 0.0],
        3: [300.0, 1200.0, 0.0],
    }
    cv_mock = MockCV(initial_poses, fid_map={0: 0, 3: 3})

    MAX_TICKS = 2000
    tick = 0
    while not ctrl.all_done() and tick < MAX_TICKS:
        targets = {}
        for idx, robot_ctrl in ctrl._controllers.items():
            wp = robot_ctrl.current_waypoint
            if wp:
                hw_id = ctrl._hw_id_map[idx]
                fid = constants.ROBOT_FIDUCIALS[constants.ROBOT_HARDWARE_NUMBERS.index(hw_id)]
                targets[fid] = [wp[0], wp[1], wp[2]]
        cv_mock.set_targets(targets)

        ctrl.run_one_tick(cv_mock)
        time.sleep(0.005)
        tick += 1

    status = ctrl.get_status()
    all_done = ctrl.all_done()

    print(f"  Ticks: {tick}/{MAX_TICKS}")
    print(f"  Lệnh mạng đã gửi: {net.cmd_count}")
    for idx, s in status.items():
        ok = "DONE" if s["done"] else "NOT DONE"
        print(f"  Robot idx={idx} hw={s['hw_id']}: {ok}  "
              f"state={s['state']}  wp={s['wp_idx']}/{s['total_wp']}")

    if all_done:
        print("  OK: Tất cả robot hoàn thành nhiệm vụ!")
    else:
        print("  FAIL: Một số robot chưa hoàn thành trong giới hạn tick!")

    return all_done



def test_emergency_stop():
    print("\n[Test 2] Kiểm tra emergency stop...")

    net  = MockRobotNetwork(verbose=False)
    ctrl = ControllerMain(net)
    ctrl.load_paths([PATH_ROBOT_0], [1])

    # Chạy 5 tick rồi dừng khẩn cấp
    cv_mock = MockCV({0: [300.0, 300.0, 0.0]}, {})
    for _ in range(5):
        ctrl.run_one_tick(cv_mock)

    ctrl.emergency_stop()
    passed = ctrl.all_done()

    if passed:
        print("  OK: Emergency stop hoạt động đúng!")
    else:
        print("  FAIL: Emergency stop không đặt trạng thái DONE!")

    return passed


def test_empty_path():
    print("\n[Test 3] Kiểm tra path rỗng...")

    net  = MockRobotNetwork()
    ctrl = ControllerMain(net)
    ctrl.load_paths([[], []], [3, 1])

    done = ctrl.all_done()
    if done:
        print("  OK: Path rỗng -> all_done() = True ngay lập tức.")
    else:
        print("  FAIL: Path rỗng nhưng all_done() = False!")

    return done


def test_stale_marker_pauses_robot():
    print("\n[Test 4] Kiểm tra dừng ngay khi mất marker...")

    net = MockRobotNetwork()
    ctrl = ControllerMain(net)
    ctrl.load_paths([PATH_ROBOT_0], [1])
    cv_mock = MockCV({0: [300.0, 300.0, 0.0]}, {0: 0})

    # Normal tick sends velocity command
    ctrl.run_one_tick(cv_mock)
    first_cmd = net.last_cmd.get(1)
    assert first_cmd is not None and first_cmd[0] == "vw" and first_cmd[1] > 0.0

    # Lose marker -> must immediately send stop and mark paused_marker
    cv_mock.set_marker_fresh(0, False)
    ctrl.run_one_tick(cv_mock)
    paused_cmd = net.last_cmd.get(1)
    status = ctrl.get_status()[0]
    passed_pause = (paused_cmd == ("pwm", 90, 90, 0) and status["paused_marker"] is True)

    # Reacquire marker -> must resume velocity commands
    cv_mock.set_marker_fresh(0, True)
    ctrl.run_one_tick(cv_mock)
    resumed_cmd = net.last_cmd.get(1)
    status_resumed = ctrl.get_status()[0]
    passed_resume = (resumed_cmd[0] == "vw" and resumed_cmd[1] > 0.0 and status_resumed["paused_marker"] is False)

    ok = passed_pause and passed_resume
    print(f"  {'OK' if ok else 'FAIL'}: paused_cmd={paused_cmd}, resumed_cmd={resumed_cmd}")
    return ok


def test_curve_braking_profile():
    print("\n[Test 5] Kiểm tra giảm tốc trước khúc cua gấp...")

    sharp_bend_path = [
        [200.0, 300.0, 0.0, 0.0, 0],
        [450.0, 300.0, 0.0, 3.0, 0],
        [520.0, 260.0, math.pi / 2.0, 4.5, 0],
        [520.0, 100.0, math.pi / 2.0, 7.0, 2],
    ]
    net = MockRobotNetwork()
    ctrl = ControllerMain(net)
    ctrl.load_paths([sharp_bend_path], [1])
    robot_ctrl = ctrl._controllers[0]

    # Far on straight segment: should cruise faster than near the bend
    v_straight, _, _ = robot_ctrl.tick([220.0, 300.0, 0.0], now=1.0)
    # 35 mm before the apex of the 90-deg turn: must slow down significantly
    v_near_bend, w_near_bend, _ = robot_ctrl.tick([425.0, 300.0, 0.0], now=1.1)

    ok = (v_straight >= 60.0) and (v_near_bend < v_straight) and (v_near_bend <= 48.0) and (w_near_bend > 0.0)
    print(f"  {'OK' if ok else 'FAIL'}: v_straight={v_straight:.1f}mm/s, v_near_bend={v_near_bend:.1f}mm/s, w={w_near_bend:.1f}deg/s")
    return ok


def test_anti_stall_boost_and_release():
    print("\n[Test 6] Kiểm tra vòng kín chống kẹt v_real -> v_boost...")

    straight_path = [
        [200.0, 300.0, 0.0, 0.0, 0],
        [700.0, 300.0, 0.0, 8.0, 2],
    ]
    net = MockRobotNetwork()
    ctrl = ControllerMain(net)
    ctrl.load_paths([straight_path], [1])
    robot_ctrl = ctrl._controllers[0]

    # Simulate robot stalled at (220, 300) for 0.8s -> boost must ramp up safely (<= target + 65)
    t = 0.0
    v_stalled_cmds = []
    for _ in range(16):
        t += 0.05
        v_cmd, _, _ = robot_ctrl.tick([220.0, 300.0, 0.0], now=t)
        v_stalled_cmds.append(v_cmd)

    ramped_up = v_stalled_cmds[-1] > v_stalled_cmds[0] + 10.0 and v_stalled_cmds[-1] <= 65.0 + 65.0 + 1e-6

    # Simulate robot now rolling fast above target (e.g. 120 mm/s) -> boost must discharge rapidly
    x = 220.0
    v_after_move = []
    for _ in range(12):
        t += 0.05
        x += 6.0  # 120 mm/s
        v_cmd, _, _ = robot_ctrl.tick([x, 300.0, 0.0], now=t)
        v_after_move.append(v_cmd)

    discharged = v_after_move[-1] < v_stalled_cmds[-1] - 10.0
    ok = ramped_up and discharged
    print(f"  {'OK' if ok else 'FAIL'}: initial={v_stalled_cmds[0]:.1f}, stalled_peak={v_stalled_cmds[-1]:.1f}, after_rolling={v_after_move[-1]:.1f}")
    return ok


def test_direct_deeper_pallet_pickup():
    print("\n[Test 7] Kiểm tra vào thẳng pallet sâu 2cm, bỏ quay chỉnh & không lùi khi chạm pallet...")

    from controller_main import STATE_DRIVING_TO_PALLET, STATE_INSERTING_PALLET, STATE_WAITING_LIFT_UP
    path = [
        [200.0, 500.0, 0.0, 0.0, 0],
        [600.0, 500.0, 0.0, 6.0, 0],
        [750.0, 500.0, 0.0, 8.5, 0],
        [800.0, 500.0, 0.0, 9.5, 1],
        [1100.0, 500.0, 0.0, 14.0, 2],
    ]
    net = MockRobotNetwork()
    ctrl = ControllerMain(net)
    ctrl.load_paths([path], [1])
    r = ctrl._controllers[0]

    # Advance near pre-dock zone along runway
    r.tick([730.0, 500.0, 0.05], now=1.0)
    assert r.state == STATE_DRIVING_TO_PALLET
    # Within 45 mm pre-dock with aligned <=10-deg angle: must jump directly to INSERTING_PALLET (no ALIGNING)
    r.tick([765.0, 500.0, 0.15], now=1.1)
    direct_insert = (r.state == STATE_INSERTING_PALLET)

    # Shifted live pallet (e.g. bumped 25mm / 25deg during insertion) must NOT abort/back off
    shifted_pallet = [825.0, 505.0, 0.45]
    v_ins, _, action_mid = r.tick([815.0, 500.0, 0.05], now=1.2, live_pallet_pose=shifted_pallet)
    still_inserting = (r.state == STATE_INSERTING_PALLET and v_ins > 0.0 and action_mid == 0)

    # At rem_forward == -20mm (earlier threshold -10mm): must STILL keep inserting deeper!
    r.tick([820.0, 500.0, 0.02], now=1.3, live_pallet_pose=shifted_pallet)
    not_yet_lifted = (r.state == STATE_INSERTING_PALLET)

    # At rem_forward == -31mm (past -30mm deeper threshold): must lift immediately!
    v_lift, w_lift, action_lift = r.tick([831.0, 500.0, 0.02], now=1.4, live_pallet_pose=shifted_pallet)
    lifted = (r.state == STATE_WAITING_LIFT_UP and v_lift == 0.0 and w_lift == 0.0 and action_lift == constants.PALLET_ACTION_LIFT_UP)

    ok = direct_insert and still_inserting and not_yet_lifted and lifted
    print(f"  {'OK' if ok else 'FAIL'}: direct={direct_insert}, no_abort={still_inserting}, deeper={not_yet_lifted}, lifted={lifted}")
    return ok


def test_lift_action_not_spammed_or_rejected():
    print("\n[Test 8] Kiểm tra không spam action=1/2 và gộp trùng trong RobotNetwork...")

    from collections import deque
    import threading
    from controller_main import STATE_INSERTING_PALLET, STATE_WAITING_LIFT_UP, STATE_WAITING_LIFT_DOWN, STATE_DONE
    from robot_network import RobotNetwork

    path = [
        [200.0, 500.0, 0.0, 0.0, 0],
        [750.0, 500.0, 0.0, 8.5, 0],
        [800.0, 500.0, 0.0, 9.5, 1],
        [1100.0, 500.0, 0.0, 14.0, 2],
    ]
    net = MockRobotNetwork()
    ctrl = ControllerMain(net)
    ctrl.load_paths([path], [1])
    r = ctrl._controllers[0]
    r.state = STATE_INSERTING_PALLET
    r._stage_enter_time = 1.0

    # Transition tick sends action=1 once
    _, _, act_enter = r.tick([831.0, 500.0, 0.0], now=1.2)
    # Subsequent hold ticks during 2.5s must send action=0
    hold_actions = [r.tick([831.0, 500.0, 0.0], now=1.2 + 0.05 * k)[2] for k in range(1, 20)]
    no_lift_spam = (r.state == STATE_WAITING_LIFT_UP and act_enter == 1 and all(a == 0 for a in hold_actions))

    # Same check for WAITING_LIFT_DOWN
    r.state = STATE_WAITING_LIFT_DOWN
    r._lift_time = 5.0
    lower_hold = [r.tick([1100.0, 500.0, 0.0], now=5.0 + 0.1 * k)[2] for k in range(1, 10)]
    no_lower_spam = all(a == 0 for a in lower_hold)

    # RobotNetwork must coalesce repeated identical actions without hitting len >= 8 overflow
    real_net = RobotNetwork(robot_ip_map={}, debug=False)
    real_net._states[1] = dict(
        motion=None, actions=deque(), failed=False,
        reconnecting=False, down_since=None,
        consecutive_failures=0, rtt_s=0.04,
        imu_yaw=None, imu_gz=None, last_error=None,
        engaged=False, io_lock=threading.Lock(),
        stats=dict(sent=0, failed=0, dropped=0, reconnects=0),
    )
    results = [real_net.send_velocity(1, 0.0, 0.0, pallet_action=1) for _ in range(20)]
    coalesced_ok = all(results) and len(real_net._states[1]['actions']) == 1 and real_net._states[1]['stats']['dropped'] == 19
    real_net.close()

    ok = no_lift_spam and no_lower_spam and coalesced_ok
    print(f"  {'OK' if ok else 'FAIL'}: no_lift_spam={no_lift_spam}, no_lower_spam={no_lower_spam}, coalesced={coalesced_ok}")
    return ok


def test_goal_retreat_15cm():
    print("\n[Test 9] Kiểm tra lùi 15cm sau khi hạ pallet ở đích...")

    from controller_main import STATE_WAITING_LIFT_DOWN, STATE_RETREATING_GOAL, STATE_DONE, GOAL_RETREAT_DIST_MM
    path = [
        [200.0, 500.0, 0.0, 0.0, 0],
        [600.0, 500.0, 0.0, 6.0, 1],
        [900.0, 500.0, 0.0, 10.0, 2],
    ]
    net = MockRobotNetwork()
    ctrl = ControllerMain(net)
    ctrl.load_paths([path], [1])
    r = ctrl._controllers[0]
    r.state = STATE_WAITING_LIFT_DOWN
    r._lift_time = 10.0

    # Wait full hold duration -> enters RETREATING_GOAL
    r.tick([900.0, 500.0, 0.0], now=13.0)
    entered_retreat = (r.state == STATE_RETREATING_GOAL)

    # At 80 mm retreated -> must still back off straight (v < 0, w == 0)
    v_mid, w_mid, _ = r.tick([820.0, 500.0, 0.0], now=14.0)
    backing_mid = (r.state == STATE_RETREATING_GOAL and v_mid < 0.0 and abs(w_mid) < 1e-6)

    # At 155 mm retreated (>= 150 mm) -> transitions cleanly to DONE and stops
    v_done, w_done, _ = r.tick([900.0 - (GOAL_RETREAT_DIST_MM + 5.0), 500.0, 0.0], now=15.0)
    done_ok = (r.state == STATE_DONE and v_done == 0.0 and w_done == 0.0)

    ok = entered_retreat and backing_mid and done_ok
    print(f"  {'OK' if ok else 'FAIL'}: entered={entered_retreat}, backing={backing_mid}, done={done_ok}")
    return ok


def test_standstill_lift_timer_not_frozen_on_occlusion():
    print("\n[Test 10] Kiểm tra không đóng băng đồng hồ nâng khi pallet che marker...")

    from controller_main import STATE_WAITING_LIFT_UP, STATE_DRIVING_TO_GOAL, LIFT_HOLD_TIME_S
    path = [
        [200.0, 500.0, 0.0, 0.0, 0],
        [800.0, 500.0, 0.0, 6.0, 1],
        [1100.0, 500.0, 0.0, 10.0, 2],
    ]
    net = MockRobotNetwork()
    ctrl = ControllerMain(net)
    ctrl.load_paths([path], [1])
    r = ctrl._controllers[0]
    r.state = STATE_WAITING_LIFT_UP
    r._lift_time = time.monotonic() - (LIFT_HOLD_TIME_S - 0.05)

    cv_mock = MockCV({0: [825.0, 500.0, 0.0]}, {0: 0})
    ctrl.run_one_tick(cv_mock)
    # Marker becomes occluded during lift
    cv_mock.set_marker_fresh(0, False)
    time.sleep(0.08)
    ctrl.run_one_tick(cv_mock)

    status = ctrl.get_status()[0]
    ok = (r.state == STATE_DRIVING_TO_GOAL and status["paused_marker"] is False)
    print(f"  {'OK' if ok else 'FAIL'}: state={r.state}, paused_marker={status['paused_marker']}")
    return ok


def test_runtime_collision_guard_priority_and_hysteresis():
    print("\n[Test 11] Kiểm tra nhường đường tránh va chạm thời gian thực (<220mm)...")

    from controller_main import STATE_DRIVING_TO_PALLET, STATE_DRIVING_TO_GOAL, STATE_DONE, STATE_FAILED
    path_r1 = [
        [200.0, 500.0, 0.0, 0.0, 0],
        [700.0, 500.0, 0.0, 6.0, 1],
        [1000.0, 500.0, 0.0, 10.0, 2],
    ]
    path_r2 = [
        [400.0, 500.0, math.pi, 0.0, 0],
        [100.0, 500.0, math.pi, 6.0, 1],
        [900.0, 500.0, 0.0, 12.0, 2],
    ]
    net = MockRobotNetwork()
    ctrl = ControllerMain(net)
    ctrl.load_paths([path_r1, path_r2], [1, 2])
    r1 = ctrl._controllers[0]
    r2 = ctrl._controllers[1]
    # R1 carrying pallet (higher priority), R2 driving empty toward R1 at 190mm distance
    r1.state = STATE_DRIVING_TO_GOAL
    r2.state = STATE_DRIVING_TO_PALLET

    cv_mock = MockCV({0: [600.0, 500.0, 0.0], 3: [790.0, 500.0, math.pi]}, {0: 0, 3: 3})
    ctrl.run_one_tick(cv_mock)
    st = ctrl.get_status()
    r1_moves = (not st[0]["yield_collision"] and net.last_cmd[1][0] == "vw" and net.last_cmd[1][1] > 0)
    r2_yields = (st[1]["yield_collision"] and net.last_cmd[2] == ("pwm", 90, 90, 0))

    # Hysteresis: at 235 mm (< 250 mm resume threshold), R2 must STILL yield
    cv_mock._poses[3] = [835.0, 500.0, math.pi]
    ctrl.run_one_tick(cv_mock)
    hysteresis_hold = ctrl.get_status()[1]["yield_collision"] is True

    # At 270 mm (>= 250 mm), R2 must resume
    cv_mock._poses[3] = [870.0, 500.0, math.pi]
    ctrl.run_one_tick(cv_mock)
    resumed_ok = (ctrl.get_status()[1]["yield_collision"] is False and net.last_cmd[2][0] == "vw")

    ok = r1_moves and r2_yields and hysteresis_hold and resumed_ok
    print(f"  {'OK' if ok else 'FAIL'}: r1_moves={r1_moves}, r2_yields={r2_yields}, hyst={hysteresis_hold}, resumed={resumed_ok}")
    return ok


def test_dynamic_per_robot_dispatch():
    print("\n[Test 12] Kiểm tra phân công động cho từng xe rảnh...")

    path1 = [
        [200.0, 400.0, 0.0, 0.0, 0],
        [700.0, 400.0, 0.0, 6.0, 1],
        [1000.0, 400.0, 0.0, 10.0, 2],
    ]
    path2 = [
        [200.0, 900.0, 0.0, 0.0, 0],
        [700.0, 900.0, 0.0, 6.0, 1],
        [1200.0, 900.0, 0.0, 11.0, 2],
    ]
    path1_next = [
        [1000.0, 400.0, 0.0, 0.0, 0],
        [1400.0, 400.0, 0.0, 5.0, 1],
        [1600.0, 400.0, 0.0, 9.0, 2],
    ]
    net = MockRobotNetwork()
    ctrl = ControllerMain(net)
    ctrl.assign_robot_path(1, path1, start_time=1.0)
    ctrl.assign_robot_path(2, path2, start_time=1.0)

    # Mark R1 DONE while R2 is still busy
    from controller_main import STATE_DONE
    ctrl._controllers[0].state = STATE_DONE
    assert not ctrl.is_robot_busy(1) and ctrl.is_robot_busy(2)

    # Re-assign R1 dynamically without affecting R2
    ctrl.assign_robot_path(1, path1_next, start_time=2.0)
    ok = ctrl.is_robot_busy(1) and ctrl.is_robot_busy(2) and len(ctrl._controllers[1].waypoints) == len(path2)
    print(f"  {'OK' if ok else 'FAIL'}: r1_busy={ctrl.is_robot_busy(1)}, r2_busy={ctrl.is_robot_busy(2)}")
    return ok


def test_collision_guard_parked_robot_corridor():
    print("\n[Test 13] Kiểm tra đi qua xe đã đỗ (DONE) khi đủ hành lang ngang...")

    from controller_main import STATE_DRIVING_TO_PALLET, STATE_DONE
    path_r1 = [
        [521.0, 740.0, math.pi, 0.0, 0],
        [521.0, 740.0, math.pi, 2.0, 2],
    ]
    path_r2 = [
        [370.0, 950.0, math.pi / 2, 0.0, 0],
        [370.0, 500.0, math.pi / 2, 6.0, 1],
        [250.0, 500.0, math.pi, 10.0, 2],
    ]
    net = MockRobotNetwork()
    ctrl = ControllerMain(net)
    ctrl.load_paths([path_r1, path_r2], [1, 2])
    r1 = ctrl._controllers[0]
    r2 = ctrl._controllers[1]
    r1.state = STATE_DONE
    r2.state = STATE_DRIVING_TO_PALLET

    cv_mock = MockCV({0: [521.0, 740.0, math.pi], 3: [370.0, 880.0, math.pi / 2]}, {0: 0, 3: 3})
    ctrl.run_one_tick(cv_mock)
    pass_ok = (ctrl.get_status()[1]["yield_collision"] is False and net.last_cmd[2][0] == "vw")

    cv_mock._poses[0] = [370.0, 670.0, math.pi]
    ctrl.run_one_tick(cv_mock)
    stop_ok = (ctrl.get_status()[1]["yield_collision"] is True and net.last_cmd[2] == ("pwm", 90, 90, 0))

    # Nose pointed at parked robot 165 mm ahead, but _last_target turns down away -> NOT blocked
    path_turn = [
        [370.0, 880.0, math.pi / 2, 0.0, 0],
        [520.0, 960.0, -0.4, 5.0, 1],
        [700.0, 960.0, 0.0, 9.0, 2],
    ]
    ctrl.assign_robot_path(2, path_turn, start_time=1.0)
    cv_mock._poses = {0: [370.0, 715.0, math.pi], 3: [370.0, 880.0, math.pi / 2]}
    ctrl.run_one_tick(cv_mock)
    turn_away_ok = (ctrl.get_status()[1]["yield_collision"] is False and net.last_cmd[2][0] == "vw")

    ok = pass_ok and stop_ok and turn_away_ok
    print(f"  {'OK' if ok else 'FAIL'}: pass_ok={pass_ok}, stop_ok={stop_ok}, turn_away={turn_away_ok}")
    return ok


def test_brief_marker_blip_smooth_coast():
    print("\n[Test 14] Kiểm tra nháy mất marker thoáng qua giảm tốc êm thay vì phanh chết...")

    path = [
        [200.0, 500.0, 0.0, 0.0, 0],
        [900.0, 500.0, 0.0, 8.0, 2],
    ]
    net = MockRobotNetwork()
    ctrl = ControllerMain(net)
    ctrl.load_paths([path], [1])
    ctrl._controllers[0].state = "DRIVING_TO_GOAL"
    cv_mock = MockCV({0: [350.0, 500.0, 0.0]}, {0: 0})

    # Establish smooth moving command (v > 0)
    for _ in range(4):
        time.sleep(0.03)
        ctrl.run_one_tick(cv_mock)
    prev_cmd = net.last_cmd[1]
    prev_v = prev_cmd[1]

    # Brief blip (missed_frames = 2, still fresh <= 6) -> must coast smoothly (not hard stop!)
    cv_mock.set_missed_frames(0, 2)
    ctrl.run_one_tick(cv_mock)
    coast_cmd = net.last_cmd[1]
    coasted = (
        coast_cmd[0] == "vw"
        and 22.0 <= coast_cmd[1] < prev_v
        and ctrl.get_status()[0]["paused_marker"] is False
    )

    # Prolonged loss -> hard stop
    cv_mock.set_marker_fresh(0, False)
    ctrl.run_one_tick(cv_mock)
    stopped = (net.last_cmd[1] == ("pwm", 90, 90, 0) and ctrl.get_status()[0]["paused_marker"] is True)

    ok = coasted and stopped
    print(f"  {'OK' if ok else 'FAIL'}: prev_v={prev_v:.1f}, coast={coast_cmd}, stopped={stopped}")
    return ok


def test_carrying_smooth_ramp_and_goal_taper():
    print("\n[Test 15] Kiểm tra làm mượt tăng tốc và hãm dần khi chở pallet tới đích...")

    from controller_main import RobotController, STATE_DRIVING_TO_GOAL, CARRY_MAX_STRAIGHT_SPEED_MM_S
    path = [
        [200.0, 500.0, 0.0, 0.0, 0],
        [400.0, 500.0, 0.0, 4.0, 1],
        [1000.0, 500.0, 0.0, 14.0, 2],
    ]
    net = MockRobotNetwork()
    ctrl = ControllerMain(net)
    ctrl.load_paths([path], [1])
    r = ctrl._controllers[0]
    r.state = STATE_DRIVING_TO_GOAL

    # Initial tick from standstill must start softly rather than full 65 mm/s
    v0, _, _ = r.tick([420.0, 500.0, 0.0], now=1.0)
    soft_start = (20.0 <= v0 <= 32.0)

    # Ramp up over 0.6s -> must never exceed carrying straight cap
    speeds = []
    t = 1.0
    x = 420.0
    for _ in range(12):
        t += 0.05
        x += 2.0
        vi, _, _ = r.tick([x, 500.0, 0.0], now=t)
        speeds.append(vi)
    capped_ok = max(speeds) <= CARRY_MAX_STRAIGHT_SPEED_MM_S + 20.0 + 1e-6 and min(speeds) >= 24.0 - 1e-6 and speeds[-1] > v0

    # Near goal (60 mm away < 115 mm taper distance) without teleporting v_real -> speed tapers gently
    v_prev = speeds[-1]
    r.reset_tracking()
    r._smooth_v = v_prev
    r._last_smooth_t = t
    for k in range(10):
        t += 0.05
        v_near, _, _ = r.tick([940.0 + k * 1.3, 500.0, 0.0], now=t)
    tapered = (v_near < v_prev and v_near >= 20.0 and v_near <= 34.0)

    # Stalled while carrying (v_real == 0.0) -> allowed to break stiction up to 68.0 mm/s
    r_stall = RobotController(2, path, is_pickup_mode=True)
    r_stall.state = STATE_DRIVING_TO_GOAL
    stall_speeds = []
    for k in range(25):
        vs, _, _ = r_stall.tick([420.0, 500.0, 0.0], now=2.0 + k * 0.05)
        stall_speeds.append(vs)
    stall_breakaway_ok = (max(stall_speeds) > 58.0 and max(stall_speeds) <= CARRY_MAX_STRAIGHT_SPEED_MM_S + 20.0 + 1e-6)

    ok = soft_start and capped_ok and tapered and stall_breakaway_ok
    print(f"  {'OK' if ok else 'FAIL'}: v0={v0:.1f}, peak={max(speeds):.1f}, v_near={v_near:.1f}, stall_peak={max(stall_speeds):.1f}")
    return ok


def test_symmetric_pwm_retreat_and_clamped_insertion():
    print("\n[Test 16] Kiểm tra lùi PWM đối xứng tránh kẹt IMU & kẹp ga đút càng...")

    from controller_main import (
        STATE_INSERTING_PALLET,
        STATE_RETREATING_GOAL,
        GOAL_RETREAT_LEGACY_PWM,
        INSERT_MIN_SPEED_MM_S,
        INSERT_MAX_SPEED_MM_S,
    )
    path = [
        [200.0, 500.0, 0.0, 0.0, 0],
        [700.0, 500.0, 0.0, 6.0, 1],
        [1000.0, 500.0, 0.0, 10.0, 2],
    ]
    net = MockRobotNetwork()
    ctrl = ControllerMain(net)
    ctrl.load_paths([path], [1])
    r = ctrl._controllers[0]

    # Stall during INSERTING_PALLET for 1s -> speed must stay clamped in [32, 48] mm/s
    r.state = STATE_INSERTING_PALLET
    r._stage_enter_time = 0.0
    ins_speeds = []
    for k in range(15):
        vi, _, _ = r.tick([690.0, 500.0, 0.0], now=0.1 + k * 0.05)
        ins_speeds.append(vi)
    ins_clamped = all(INSERT_MIN_SPEED_MM_S - 1e-6 <= v <= INSERT_MAX_SPEED_MM_S + 1e-6 for v in ins_speeds)

    # During RETREATING_GOAL -> ControllerMain dispatches symmetric legacy PWM
    r.state = STATE_RETREATING_GOAL
    r._retreat_start_pose = (1000.0, 500.0)
    r._retreat_heading = 0.0
    r._stage_enter_time = time.monotonic()
    cv_mock = MockCV({0: [980.0, 500.0, 0.0]}, {0: 0})
    ctrl.run_one_tick(cv_mock)
    retreat_pwm_ok = (net.last_cmd[1] == ("pwm", GOAL_RETREAT_LEGACY_PWM, GOAL_RETREAT_LEGACY_PWM, 0))

    ok = ins_clamped and retreat_pwm_ok
    print(f"  {'OK' if ok else 'FAIL'}: ins_range=({min(ins_speeds):.1f},{max(ins_speeds):.1f}), retreat_cmd={net.last_cmd[1]}")
    return ok


def test_near_pallet_boost_cap_and_straight_retreat():
    print("\n[Test 17] Kiểm tra khóa anti-stall sát pallet & lùi bù góc camera chặn biên...")

    from controller_main import (
        STATE_DRIVING_TO_PALLET,
        STATE_RETREATING_GOAL,
        STATE_DONE,
        NEAR_PALLET_MAX_BOOST_SPEED_MM_S,
        NEAR_PALLET_STALL_BREAKAWAY_MM_S,
        GOAL_RETREAT_MIN_WALL_MM,
    )
    path = [
        [200.0, 500.0, 0.0, 0.0, 0],
        [750.0, 500.0, 0.0, 8.0, 1],
        [1000.0, 500.0, 0.0, 12.0, 2],
    ]
    net = MockRobotNetwork()
    ctrl = ControllerMain(net)
    ctrl.load_paths([path], [1])
    r = ctrl._controllers[0]
    r.state = STATE_DRIVING_TO_PALLET

    # Stall at 105 mm before pallet (< 155 mm) for 1.2s -> breakaway capped <= 62 mm/s (never spike to 85 mm/s)
    boosted_cmds = []
    for k in range(24):
        v_cmd, _, _ = r.tick([645.0, 500.0, 0.0], now=0.1 + k * 0.05)
        boosted_cmds.append(v_cmd)
    cap_ok = max(boosted_cmds) <= NEAR_PALLET_STALL_BREAKAWAY_MM_S + 1e-6

    # During RETREATING_GOAL, heading drifted -20 deg CW -> l_pwm < r_pwm inside [70, 82]
    r.state = STATE_RETREATING_GOAL
    r._retreat_start_pose = (500.0, 500.0)
    r._retreat_heading = 0.0
    r._stage_enter_time = time.monotonic()
    cv_mock = MockCV({0: [480.0, 500.0, -math.radians(20.0)]}, {0: 0})
    ctrl.run_one_tick(cv_mock)
    cmd = net.last_cmd[1]
    steer_ok = (cmd[0] == "pwm" and 70 <= cmd[1] < cmd[2] <= 82)

    # Near left wall (rx = 105 mm <= 110 mm, backing -x) -> stops immediately to DONE
    cv_mock._poses[0] = [GOAL_RETREAT_MIN_WALL_MM - 5.0, 500.0, 0.0]
    ctrl.run_one_tick(cv_mock)
    wall_ok = (r.state == STATE_DONE and net.last_cmd[1] in (("vw", 0.0, 0.0, 0), ("pwm", 90, 90, 0)))

    ok = cap_ok and steer_ok and wall_ok
    print(f"  {'OK' if ok else 'FAIL'}: max_near_v={max(boosted_cmds):.1f}, steer_cmd={cmd}, wall_state={r.state}")
    return ok


def test_imu_guard_insert_abort_and_pivot_boost():
    print("\n[Test 18] Kiểm tra tự tắt stabilizer khi IMU lỗi, hủy đút càng lệch & bù xoay tại chỗ...")

    from controller_main import (
        RobotController,
        STATE_BACKING_OFF,
        STATE_DRIVING_TO_GOAL,
        STATE_INSERTING_PALLET,
    )

    class ImuMockNet(MockRobotNetwork):
        def __init__(self):
            super().__init__()
            self.last_stabilizer = {}

        def get_imu(self, hw):
            return (0.0, 53.8)

        def send_velocity(self, robot_hw_id, linear_mm_s, angular_deg_s, pallet_action=0, blocking=False, stabilizer=None):
            self.last_stabilizer[robot_hw_id] = stabilizer
            return super().send_velocity(robot_hw_id, linear_mm_s, angular_deg_s, pallet_action=pallet_action, blocking=blocking)

    path = [
        [200.0, 500.0, 0.0, 0.0, 0],
        [750.0, 500.0, 0.0, 8.0, 1],
        [750.0, 200.0, math.pi / 2.0, 14.0, 2],
    ]
    net = ImuMockNet()
    ctrl = ControllerMain(net)
    ctrl.load_paths([path], [1])
    cv_mock = MockCV({0: [200.0, 500.0, 0.0]}, {0: 0})
    for _ in range(7):
        ctrl.run_one_tick(cv_mock)
        time.sleep(0.16)
    imu_guard_ok = (ctrl._controllers[0]._imu_stabilizer_disabled and net.last_stabilizer.get(1) is False)

    # Misaligned insertion -> immediate backoff
    r = ctrl._controllers[0]
    r.state = STATE_INSERTING_PALLET
    r._stage_enter_time = 10.0
    r.tick([690.0, 500.0, math.radians(35.0)], now=10.5)
    abort_ok = (r.state == STATE_BACKING_OFF)

    # Stalled in-place carrying pivot -> angular command climbs above 0.85 rad/s (~48.7 deg/s)
    r2 = RobotController(1, path, is_pickup_mode=True)
    r2.state = STATE_DRIVING_TO_GOAL
    r2._curve_progress_idx = 0
    pivots = []
    for k in range(16):
        v_p, w_p, _ = r2.tick([750.0, 500.0, -math.pi], now=1.0 + k * 0.1)
        pivots.append((v_p, abs(w_p)))
    pivot_ok = pivots[-1][0] == 0.0 and pivots[-1][1] > 55.0

    ok = imu_guard_ok and abort_ok and pivot_ok
    print(f"  {'OK' if ok else 'FAIL'}: imu_guard={imu_guard_ok}, insert_abort={abort_ok}, pivot_max_w={pivots[-1][1]:.1f}")
    return ok


def test_remaining_paths_and_v0_collision_yield():
    print("\n[Test 19] Kiểm tra xuất quỹ đạo còn lại cho 4D A* & nhường đường khi v=0...")

    from controller_main import STATE_DRIVING_TO_GOAL, STATE_DRIVING_TO_PALLET, STATE_IDLE

    path1 = [
        [200.0, 500.0, 0.0, 0.0, 0],
        [500.0, 500.0, 0.0, 4.0, 1],
        [900.0, 500.0, 0.0, 8.0, 2],
    ]
    path2 = [
        [620.0, 500.0, math.pi / 2.0, 0.0, 0],
        [620.0, 800.0, math.pi / 2.0, 5.0, 1],
        [900.0, 800.0, 0.0, 9.0, 2],
    ]
    net = MockRobotNetwork()
    ctrl = ControllerMain(net)
    ctrl.load_paths([path1, path2], [1, 2], start_time=10.0)
    ctrl._controllers[0].wp_idx = 1
    rem = ctrl.get_remaining_paths_for_planner(now=12.0)
    rem_ok = len(rem) == 2 and len(rem[0]) == 2 and abs(rem[0][0][3] - 2.0) < 1e-6

    r1, r2 = ctrl._controllers[0], ctrl._controllers[1]
    r1.state = STATE_DRIVING_TO_GOAL
    r2.state = STATE_DRIVING_TO_PALLET
    pose_by_fid = {0: [500.0, 500.0, 0.0], 3: [620.0, 500.0, math.pi / 2.0]}
    busy_by_fid = {0: (1, r1.state, True), 3: (2, r2.state, True)}
    r2_yields_v0 = ctrl._should_yield_collision(r2, 2, 3, pose_by_fid[3], 0.0, pose_by_fid, busy_by_fid)
    r1_moves_v0 = not ctrl._should_yield_collision(r1, 1, 0, pose_by_fid[0], 0.0, pose_by_fid, busy_by_fid)

    ok = rem_ok and r2_yields_v0 and r1_moves_v0
    print(f"  {'OK' if ok else 'FAIL'}: rem_ok={rem_ok}, r2_yields_v0={r2_yields_v0}, r1_moves_v0={r1_moves_v0}")
    return ok


def test_adaptive_velocity_scaling_and_gentle_retreat():
    print("\n[Test 20] Adaptive velocity scaling (R5 overspeed) & gentle retreat PWM ---")
    from controller_main import (
        RobotController,
        STATE_DRIVING_TO_PALLET,
        STATE_INSERTING_PALLET,
        INSERT_MIN_SPEED_MM_S,
    )
    path = [
        [200.0, 200.0, 0.0, 0.0, 0],
        [450.0, 200.0, 0.0, 8.0, 0],
        [600.0, 200.0, 0.0, 13.0, 1],
    ]
    r = RobotController(5, path, is_pickup_mode=True)
    r._trajectory_start = 100.0
    r.state = STATE_DRIVING_TO_PALLET

    t = 100.5
    rx = 210.0
    v_cmds = []
    for _ in range(18):
        prev_cmd = abs(r.last_velocity_cmd[0]) if abs(r.last_velocity_cmd[0]) > 1.0 else 25.0
        # Simulate Robot 3 running 2.4x faster than commanded
        rx += (prev_cmd * 2.4) * 0.08
        t += 0.08
        v_cmd, _, _ = r.tick((rx, 200.0, 0.0), t)
        v_cmds.append(v_cmd)

    scale_adapted = r._vel_scale < 0.70
    v_slow = r._apply_speed_feedback(28.0, t + 0.08, rx + 5.0, 200.0)
    cmd_below_20 = v_slow < 20.0

    r.state = STATE_INSERTING_PALLET
    r._stage_enter_time = t
    r._insert_pallet_wp = (rx + 150.0, 200.0, 0.0, 13.0, 1)
    t += 0.08
    rx += abs(r.last_velocity_cmd[0]) * 2.4 * 0.08
    v_ins, _, _ = r.tick((rx, 200.0, 0.0), t, live_pallet_pose=(rx + 140.0, 200.0, 0.0))
    ins_protected = v_ins >= INSERT_MIN_SPEED_MM_S

    # Brief decel / coasting spike (v_real=45 < 55 mm/s and < 4 streak) must NOT drop R0 _vel_scale
    r_decel = RobotController(1, path, is_pickup_mode=True)
    r_decel.last_velocity_cmd = (20.0, 0.0)
    r_decel._apply_speed_feedback(20.0, 1.00, 200.0, 200.0)
    r_decel._apply_speed_feedback(20.0, 1.15, 206.75, 200.0)
    r_decel._apply_speed_feedback(20.0, 1.30, 213.5, 200.0)
    decel_safe = abs(r_decel._vel_scale - 1.0) < 1e-6

    net = MockRobotNetwork()
    cm = ControllerMain(net)
    cm._hw_vel_scale[5] = r._vel_scale
    cm._dispatch_command(5, -20.0, 0.0, 0, use_legacy_pwm=True, vel_scale=r._vel_scale)
    last_pwm = net.last_cmd[5]
    l_pwm, r_pwm = last_pwm[1], last_pwm[2]
    retreat_soft = (76 < l_pwm <= 86) and (76 < r_pwm <= 86)

    ok = scale_adapted and cmd_below_20 and ins_protected and decel_safe and retreat_soft
    print(
        f"  {'OK' if ok else 'FAIL'}: vel_scale={r._vel_scale:.2f}, v_slow={v_slow:.1f}, "
        f"v_ins={v_ins:.1f}, decel_safe={decel_safe}, retreat_pwm=({l_pwm},{r_pwm})"
    )
    return ok


def test_strict_pallet_dock_entry_and_no_fake_lift_timeout():
    print("\n[Test 21] Kiểm tra khóa lệch ngang/góc trước đút & cấm nâng khống khi hết giờ...")
    from controller_main import (
        RobotController,
        STATE_DRIVING_TO_PALLET,
        STATE_INSERTING_PALLET,
        STATE_BACKING_OFF,
        STATE_WAITING_LIFT_UP,
        INSERT_MAX_TIME_S,
    )
    path = [
        [200.0, 500.0, 0.0, 0.0, 0],
        [650.0, 500.0, 0.0, 6.0, 0],
        [800.0, 500.0, 0.0, 9.0, 1],
        [1200.0, 500.0, 0.0, 15.0, 2],
    ]

    # Case A: 22 deg heading error at rem_forward = 10 mm -> backoff (do not enter INSERTING)
    r1 = RobotController(1, path, is_pickup_mode=True)
    r1._trajectory_start = 10.0
    r1.state = STATE_DRIVING_TO_PALLET
    r1.tick([730.0, 500.0, 0.0], now=10.1)
    r1.tick([790.0, 500.0, math.radians(22.0)], now=10.2)
    head_rejected = (r1.state == STATE_BACKING_OFF)

    # Case B: 18 mm lateral error at rem_forward = 10 mm -> backoff (do not enter INSERTING)
    r2 = RobotController(1, path, is_pickup_mode=True)
    r2._trajectory_start = 10.0
    r2.state = STATE_DRIVING_TO_PALLET
    r2.tick([730.0, 500.0, 0.0], now=10.1)
    r2.tick([790.0, 518.0, 0.0], now=10.2)
    lat_rejected = (r2.state == STATE_BACKING_OFF)

    # Case C: INSERTING times out at rem_forward = +10 mm -> must BACK_OFF (never FAKE LIFT)
    r3 = RobotController(1, path, is_pickup_mode=True)
    r3._trajectory_start = 10.0
    r3.state = STATE_INSERTING_PALLET
    r3._stage_enter_time = 20.0
    r3._insert_pallet_wp = [800.0, 500.0, 0.0, 9.0, 1]
    _, _, act_to = r3.tick([790.0, 500.0, 0.0], now=20.0 + INSERT_MAX_TIME_S + 0.1)
    no_fake_lift = (r3.state == STATE_BACKING_OFF and act_to == 0 and r3.state != STATE_WAITING_LIFT_UP)

    # Case D: Severe 50 deg live pallet spin during INSERTING -> immediate BACK_OFF
    r4 = RobotController(1, path, is_pickup_mode=True)
    r4._trajectory_start = 10.0
    r4.state = STATE_INSERTING_PALLET
    r4._stage_enter_time = 30.0
    r4._insert_pallet_wp = [800.0, 500.0, 0.0, 9.0, 1]
    r4.tick([790.0, 500.0, 0.0], now=30.5, live_pallet_pose=[805.0, 502.0, math.radians(50.0)])
    spin_aborted = (r4.state == STATE_BACKING_OFF)

    ok = head_rejected and lat_rejected and no_fake_lift and spin_aborted
    print(
        f"  {'OK' if ok else 'FAIL'}: head_rej={head_rejected}, lat_rej={lat_rejected}, "
        f"no_fake_lift={no_fake_lift}, spin_abort={spin_aborted}"
    )
    return ok


def test_near_pallet_antitwitch_latency_lead_and_requeue():
    print("\n[Test 22] Kiểm tra chống giật sát pallet, lọc live pallet, giữ boost & lập lại đường...")
    from controller_main import RobotController, STATE_DRIVING_TO_PALLET
    from task_registry import TaskRegistry

    path = [
        [200.0, 500.0, 0.0, 0.0, 0],
        [650.0, 500.0, 0.0, 6.0, 0],
        [800.0, 500.0, 0.0, 9.0, 1],
        [1200.0, 500.0, 0.0, 15.0, 2],
    ]
    r = RobotController(1, path, is_pickup_mode=True)
    r._trajectory_start = 10.0
    r.state = STATE_DRIVING_TO_PALLET
    r.tick([690.0, 500.0, 0.0], now=10.1, latency_s=0.12, live_pallet_pose=[800.0, 500.0, 0.0])

    ws = []
    for k in range(6):
        noisy_th = math.radians(7.0 if k % 2 == 0 else -7.0)
        # Single-frame 12 mm / 6 deg live pallet jitter on frame 1
        lp = [800.0, 512.0, math.radians(6.0)] if k == 1 else [800.0, 500.0, 0.0]
        _, w_deg, _ = r.tick([740.0, 500.0, noisy_th], now=10.2 + k * 0.05, latency_s=0.12, live_pallet_pose=lp)
        ws.append(abs(w_deg))
        if k == 1:
            filt_shift_mm = math.hypot(r._filt_pallet_pose[0] - 800.0, r._filt_pallet_pose[1] - 500.0)
    antitwitch_ok = max(ws) < 18.0
    pallet_ema_ok = filt_shift_mm < 5.0

    # Brief marker pause must retain positive _v_boost (not wipe to 0)
    r._v_boost = 20.0
    r.pause_for_marker_loss()
    boost_kept = r._v_boost > 0.0

    # Failed pickup re-queues twice as PENDING before marking FAILED on 3rd failure
    reg = TaskRegistry(None, [2], [9])
    t = reg.create_manual_order(2, 9)
    reg.assign_single(t, 1)
    _, req1 = reg.requeue_robot_task(1, max_requeues=2)
    st1 = reg.tasks['2']['state']
    reg.assign_single(reg.tasks['2'], 1)
    _, req2 = reg.requeue_robot_task(1, max_requeues=2)
    st2 = reg.tasks['2']['state']
    reg.assign_single(reg.tasks['2'], 1)
    _, req3 = reg.requeue_robot_task(1, max_requeues=2)
    st3 = reg.tasks['2']['state']
    requeue_ok = (req1 and st1 == 'PENDING' and req2 and st2 == 'PENDING' and (not req3) and st3 == 'FAILED')

    ok = antitwitch_ok and pallet_ema_ok and boost_kept and requeue_ok
    print(
        f"  {'OK' if ok else 'FAIL'}: max_w={max(ws):.1f}, filt_shift={filt_shift_mm:.1f}mm, "
        f"boost_kept={boost_kept}, requeue_ok={requeue_ok}"
    )
    return ok


def test_insertion_straight_lock_and_deadband():
    print("\n[Test 23] Kiểm tra khóa lái thẳng & vùng chết 3 độ khi đút càng pallet...")
    from controller_main import RobotController, STATE_INSERTING_PALLET

    path = [
        [200.0, 500.0, 0.0, 0.0, 0],
        [750.0, 500.0, 0.0, 7.0, 0],
        [800.0, 500.0, 0.0, 9.0, 1],
        [1200.0, 500.0, 0.0, 15.0, 2],
    ]
    r = RobotController(1, path, is_pickup_mode=True)
    r.state = STATE_INSERTING_PALLET
    r._stage_enter_time = 10.0
    r._insert_pallet_wp = [800.0, 500.0, 0.0, 9.0, 1]

    # Small 2-deg heading error at rem_forward = 35 mm (< 3 deg deadband) -> omega == 0.0
    _, w_deadband, _ = r.tick([765.0, 500.0, math.radians(2.0)], now=10.1)
    deadband_ok = (w_deadband == 0.0)

    # Larger 10-deg heading error far from forks (rem_forward = 35 mm > 15 mm) -> gentle steering
    _, w_far, _ = r.tick([765.0, 500.0, math.radians(-10.0)], now=10.2)
    gentle_ok = (0.0 < abs(w_far) <= 17.5)

    # Once forks are inside pallet slot (rem_forward = 12 mm <= 15 mm), even 10-deg error locks straight
    _, w_locked, _ = r.tick([788.0, 500.0, math.radians(-10.0)], now=10.3)
    lock_ok = (w_locked == 0.0)

    ok = deadband_ok and gentle_ok and lock_ok
    print(
        f"  {'OK' if ok else 'FAIL'}: w_deadband={w_deadband:.2f}, "
        f"w_far={w_far:.2f}, w_locked={w_locked:.2f}"
    )
    return ok


def test_low_v_turn_w_boost_and_shifted_pallet_replan():
    print("\n[Test 24] Kiểm tra bù lực xoay khi cua chậm (v nhỏ) & replan khi pallet dịch xa...")
    from controller_main import (
        RobotController,
        STATE_DRIVING_TO_GOAL,
        STATE_DRIVING_TO_PALLET,
        STATE_FAILED,
        CARRY_MAX_ANGULAR_SPEED_RAD_S,
    )

    # Part A: Low-v carrying turn where rotation stalls -> _w_boost activates even when v > 0
    path = [
        [200.0, 500.0, 0.0, 0.0, 0],
        [400.0, 500.0, 0.0, 4.0, 1],
        [532.0, 476.0, 0.55, 9.0, 2],
    ]
    r = RobotController(2, path, is_pickup_mode=True)
    r.state = STATE_DRIVING_TO_GOAL
    r._trajectory_start = 0.0
    ws = []
    vs = []
    rx_a = 465.0
    for k in range(14):
        rx_a += 1.50  # crawls forward slowly (~25 mm/s) while rotation stalls -> _w_boost engages
        v_cmd, w_deg, _ = r.tick([rx_a, 500.0, 0.0], now=1.0 + k * 0.06)
        vs.append(v_cmd)
        ws.append(abs(w_deg))
    max_cap_deg = math.degrees(CARRY_MAX_ANGULAR_SPEED_RAD_S)
    low_v_boost_ok = (0.0 < vs[-1] < 32.0) and (ws[-1] > max_cap_deg + 5.0)

    # Part B: Shifted live pallet (> 110 mm shift near pallet) fails stale path so main loop triggers async replan
    path_p = [
        [200.0, 500.0, 0.0, 0.0, 0],
        [750.0, 500.0, 0.0, 7.0, 0],
        [800.0, 500.0, 0.0, 8.5, 1],
        [1100.0, 500.0, 0.0, 13.0, 2],
    ]
    r_p = RobotController(1, path_p, is_pickup_mode=True)
    r_p.state = STATE_DRIVING_TO_PALLET
    r_p._trajectory_start = 0.0
    r_p.tick([720.0, 500.0, 0.0], now=1.0, live_pallet_pose=[920.0, 520.0, 0.0])
    replan_triggered = (r_p.state == STATE_FAILED)

    ok = low_v_boost_ok and replan_triggered
    print(f"  {'OK' if ok else 'FAIL'}: w_boost_deg={ws[-1]:.1f} (cap={max_cap_deg:.1f}), replan={replan_triggered}")
    return ok


def test_single_pre_align_and_commit_to_lift():
    print("\n[Test 25] Kiểm tra căn thẳng 1 lần ở 7-10cm, đút chạm nhấc luôn & hướng ngắn 360°...")
    from controller_main import (
        RobotController,
        STATE_DRIVING_TO_PALLET,
        STATE_INSERTING_PALLET,
        STATE_WAITING_LIFT_UP,
    )
    sys.path.insert(0, BASE_DIR)
    import main as server_main

    path = [
        [200.0, 500.0, 0.0, 0.0, 0],
        [720.0, 500.0, 0.0, 7.0, 0],
        [800.0, 500.0, 0.0, 8.5, 1],
        [1100.0, 500.0, 0.0, 13.0, 2],
    ]
    r = RobotController(1, path, is_pickup_mode=True)
    r.state = STATE_DRIVING_TO_PALLET
    r._trajectory_start = 0.0

    # At 80 mm before pallet dock with -15 deg heading error -> steers smoothly while driving forward (no stop-pivot)
    v_steer, w_steer, _ = r.tick([720.0, 500.0, math.radians(-15.0)], now=1.0)
    pivot_ok = (v_steer > 0.0 and w_steer > 0.0)

    # Once aligned within 4.0 deg and lat=0, drives straight with w=0 (IMU straight-hold)
    r.tick([720.0, 500.0, math.radians(4.0)], now=1.1)
    v_go, w_go, _ = r.tick([720.0, 500.0, math.radians(4.0)], now=1.25)
    drive_ok = (v_go > 0.0 and w_go == 0.0)

    # Robot starting/replanned right in front of pallet dock (wp_idx=0 < half_curve_idx) enters INSERTING_PALLET immediately
    r_close = RobotController(1, path, is_pickup_mode=True)
    r_close.state = STATE_DRIVING_TO_PALLET
    r_close.tick([775.0, 500.0, 0.05], now=1.0)
    close_insert_ok = (r_close.state == STATE_INSERTING_PALLET)

    # During INSERTING_PALLET with rem_forward <= 0.0 (forks inside pallet), a big pallet shift commits to LIFT_UP
    r.state = STATE_INSERTING_PALLET
    r._stage_enter_time = 2.0
    r._insert_pallet_wp = [800.0, 500.0, 0.0, 8.5, 1]
    _, _, act_commit = r.tick([805.0, 500.0, 0.0], now=2.4, live_pallet_pose=[805.0, 502.0, math.radians(50.0)])
    commit_ok = (r.state == STATE_WAITING_LIFT_UP and act_commit == constants.PALLET_ACTION_LIFT_UP)

    # Omni 360-deg dock selection: picks dock offset from pallet along preferred direction
    dock = server_main._choose_pallet_dock_pose(
        pallet_pose=[1000.0, 800.0, math.pi],
        robot_pose=[1000.0, 400.0, -math.pi / 2.0],
        width=2000.0,
        height=1500.0,
        obstacles=[],
    )
    dock_dist = math.hypot(dock[0] - 1000.0, dock[1] - 800.0)
    omni_ok = (
        abs(dock_dist - constants.CV_PALLET_OFFSET) < 1.0
        and dock[1] < 800.0
        and 130.0 <= dock[0] <= 1870.0
        and 130.0 <= dock[1] <= 1370.0
    )

    ok = pivot_ok and drive_ok and close_insert_ok and commit_ok and omni_ok
    print(f"  {'OK' if ok else 'FAIL'}: steer={pivot_ok}, drive={drive_ok}, close_ins={close_insert_ok}, commit={commit_ok}, omni={omni_ok} (dist={dock_dist:.1f})")
    return ok


def test_both_carrying_emergency_stop_and_deadlock_backoff():
    print("\n[Test 26] Kiểm tra phanh khẩn cấp 2 xe cùng chở pallet & lùi mở đường khi deadlock...")
    from controller_main import STATE_DRIVING_TO_GOAL, DEADLOCK_YIELD_TRIGGER_S

    path_r1 = [
        [200.0, 500.0, 0.0, 0.0, 0],
        [400.0, 500.0, 0.0, 3.0, 1],
        [1000.0, 500.0, 0.0, 10.0, 2],
    ]
    path_r2 = [
        [1000.0, 500.0, math.pi, 0.0, 0],
        [800.0, 500.0, math.pi, 3.0, 1],
        [200.0, 500.0, math.pi, 10.0, 2],
    ]
    net = MockRobotNetwork()
    ctrl = ControllerMain(net)
    ctrl.load_paths([path_r1, path_r2], [1, 2])
    r1 = ctrl._controllers[0]
    r2 = ctrl._controllers[1]
    r1.state = STATE_DRIVING_TO_GOAL
    r2.state = STATE_DRIVING_TO_GOAL

    # Both carrying head-on at 210 mm (< 235 mm): BOTH must yield so pallets never collide
    cv_mock = MockCV({0: [500.0, 500.0, 0.0], 3: [710.0, 500.0, math.pi]}, {0: 0, 3: 3})
    ctrl.run_one_tick(cv_mock)
    st = ctrl.get_status()
    both_yield = (
        st[0]["yield_collision"] is True
        and st[1]["yield_collision"] is True
        and net.last_cmd[1] == ("pwm", 90, 90, 0)
        and net.last_cmd[2] == ("pwm", 90, 90, 0)
    )

    # Priority r1 is actively driving past (not yielding/stopped) -> lower-priority r2 must wait, NOT back off!
    r1._yield_collision = False
    r1.last_velocity_cmd = (44.0, 0.0)
    r2._yield_since = time.monotonic() - (DEADLOCK_YIELD_TRIGGER_S + 0.1)
    r2._yield_collision = True
    ctrl.run_one_tick(cv_mock)
    no_false_backoff = (net.last_cmd[2] == ("pwm", 90, 90, 0) and r2._deadlock_backoff_until is None)

    # Simulate true mutual deadlock lasting > DEADLOCK_YIELD_TRIGGER_S (2.5s): lower-priority R2 backs off cleanly
    r1._yield_collision = True
    r1.last_velocity_cmd = (0.0, 0.0)
    r1._yield_since = time.monotonic() - (DEADLOCK_YIELD_TRIGGER_S + 0.1)
    r2._yield_since = time.monotonic() - (DEADLOCK_YIELD_TRIGGER_S + 0.1)
    ctrl.run_one_tick(cv_mock)
    r1_stays_stopped = (net.last_cmd[1] == ("pwm", 90, 90, 0))
    r2_backs_off = (net.last_cmd[2][0] == "vw" and net.last_cmd[2][1] < -20.0)

    # Second deadlock while DRIVING_TO_PALLET against still-stuck R1 triggers replan around R1
    from controller_main import STATE_DRIVING_TO_PALLET, STATE_FAILED
    ctrl.assign_robot_path(2, [[1000.0, 500.0, math.pi, 0.0, 0], [200.0, 500.0, math.pi, 10.0, 1]], start_time=time.monotonic() - 3.0)
    r2_new = ctrl._controllers[1]
    r2_new.state = STATE_DRIVING_TO_PALLET
    r2_new._deadlock_backoff_count = 1
    r2_new._yield_collision = True
    r2_new._yield_since = time.monotonic() - (DEADLOCK_YIELD_TRIGGER_S + 0.1)
    cv_mock._poses[3] = [680.0, 500.0, math.pi]
    ctrl.run_one_tick(cv_mock)
    stuck_replan_ok = (r2_new.state == STATE_FAILED and ctrl.is_replan_blocked(2))

    ok = both_yield and no_false_backoff and r1_stays_stopped and r2_backs_off and stuck_replan_ok
    print(f"  {'OK' if ok else 'FAIL'}: both_yield={both_yield}, no_false={no_false_backoff}, r1_stop={r1_stays_stopped}, r2_backoff={net.last_cmd[2]}, stuck_replan={stuck_replan_ok}")
    return ok


def test_predictive_slowdown_other_pallet_and_8dir_dock():
    print("\n[Test 27] Kiểm tra dự đoán va chạm 2.5s giảm tốc, tránh pallet khác & chọn hướng 8 chiều...")
    from controller_main import STATE_DRIVING_TO_PALLET, STATE_DRIVING_TO_GOAL, STATE_DONE, STATE_FAILED
    import main as server_main

    # Part A: Predictive 2.5s intersection slowdown (priority R1 vs lower-prio R2 at ~360 mm)
    path_r1 = [
        [200.0, 500.0, 0.0, 0.0, 0],
        [400.0, 500.0, 0.0, 3.0, 1],
        [900.0, 500.0, 0.0, 10.0, 2],
    ]
    path_r2 = [
        [520.0, 260.0, -math.pi / 2.0, 0.0, 0],
        [520.0, 620.0, -math.pi / 2.0, 6.0, 1],
        [520.0, 900.0, -math.pi / 2.0, 10.0, 2],
    ]
    net = MockRobotNetwork()
    ctrl = ControllerMain(net)
    ctrl.load_paths([path_r1, path_r2], [1, 2])
    r1 = ctrl._controllers[0]
    r2 = ctrl._controllers[1]
    r1.state = STATE_DRIVING_TO_GOAL
    r2.state = STATE_DRIVING_TO_PALLET
    cv_mock = MockCV({0: [440.0, 500.0, 0.0], 3: [520.0, 150.0, -math.pi / 2.0]}, {0: 0, 3: 3})
    ctrl.run_one_tick(cv_mock)
    r2_slowed = (net.last_cmd[2][0] == "vw" and 25.0 <= net.last_cmd[2][1] <= 34.0)

    # Part B: Late-appearing other floor pallet right ahead (150 mm) -> stops cleanly
    ctrl.run_one_tick(cv_mock, other_pallet_poses={2: [[520.0, 300.0, 0.0]]})
    blocked_other_pal = (net.last_cmd[2] == ("pwm", 90, 90, 0))

    # Part C: 4-face perpendicular pallet dock selection aligned with actual pallet orientation
    dock = server_main._choose_pallet_dock_pose(
        pallet_pose=[1000.0, 800.0, 0.42],
        robot_pose=[1000.0, 1200.0, math.pi / 2.0],
        width=2000.0,
        height=1500.0,
        obstacles=[],
        goal_pose=[1000.0, 200.0, math.pi / 2.0],
    )
    base_face = (0.42 + float(getattr(constants, 'CV_PALLET_APPROACH_ANGLE_OFFSET', 0.0))) % (2 * math.pi)
    true_faces = [(base_face + k * (math.pi / 2.0)) % (2 * math.pi) for k in range(4)]
    face_err = min(abs(_normalize_angle(dock[2] - f)) for f in true_faces)
    dir_ok = face_err < 1e-6 and abs(_normalize_angle(dock[2] - base_face)) < 1e-6

    # Part D: Parked (DONE) blocker for >= 1.8s in STATE_DRIVING_TO_PALLET triggers STATE_FAILED + is_replan_blocked
    r2._yield_since = None
    r2._yield_collision = False
    r2.state = STATE_DRIVING_TO_PALLET
    r1.state = STATE_DONE
    cv_parked = MockCV({0: [520.0, 310.0, 0.0], 3: [520.0, 150.0, -math.pi / 2.0]}, {0: 0, 3: 3})
    ctrl.run_one_tick(cv_parked)
    parked_yield_first = (r2.state == STATE_DRIVING_TO_PALLET and not ctrl.is_replan_blocked(2))
    r2._yield_since = time.monotonic() - 1.9
    ctrl.run_one_tick(cv_parked)
    parked_replan_ok = (r2.state == STATE_FAILED and ctrl.is_replan_blocked(2))

    # Part E: Other-pallet blocker for >= 1.8s backs off cleanly first, then triggers STATE_FAILED + is_replan_blocked
    ctrl2 = ControllerMain(MockRobotNetwork())
    ctrl2.load_paths([path_r2], [2])
    r2b = ctrl2._controllers[0]
    r2b.state = STATE_DRIVING_TO_PALLET
    cv_pal_only = MockCV({3: [520.0, 150.0, -math.pi / 2.0]}, {3: 3})
    ctrl2.run_one_tick(cv_pal_only, other_pallet_poses={2: [[520.0, 300.0, 0.0]]})
    r2b._yield_since = time.monotonic() - 1.9
    ctrl2.run_one_tick(cv_pal_only, other_pallet_poses={2: [[520.0, 300.0, 0.0]]})
    pallet_backoff_started = (r2b._pallet_backoff_until is not None and ctrl2._network.last_cmd[2][1] < -20.0)
    r2b._pallet_backoff_until = time.monotonic() - 0.05
    ctrl2.run_one_tick(cv_pal_only, other_pallet_poses={2: [[520.0, 300.0, 0.0]]})
    pallet_replan_ok = (pallet_backoff_started and r2b.state == STATE_FAILED and ctrl2.is_replan_blocked(2))

    # Part F: Dock selection prioritizes loaded Leg 2 (Pallet -> Goal) over empty Leg 1 (Robot -> Pallet)
    # Robot approaches from bottom (heading +pi/2), Goal is to the right (heading 0)
    dock_loaded = server_main._choose_pallet_dock_pose(
        pallet_pose=[1000.0, 800.0, 0.0],
        robot_pose=[1000.0, 1200.0, math.pi / 2.0],
        width=2000.0,
        height=1500.0,
        obstacles=[],
        goal_pose=[1600.0, 800.0, 0.0],
    )
    leg2_prio_ok = abs(_normalize_angle(dock_loaded[2] - 0.0)) < 1e-6

    # Part G: RobotNetwork Muc 1 skips candidate IP scan after sent > 0 on single timeout & stop_all skips sent == 0
    import requests
    from robot_network import RobotNetwork
    requested_urls = []
    class FakeResp:
        status_code = 200
        text = "{}"
        def raise_for_status(self): pass
        def json(self): return {}
    class FakeSession:
        headers = {}
        def mount(self, *a, **kw): pass
        def close(self): pass
        def post(self, url, **kw):
            requested_urls.append(url)
            if len(requested_urls) == 2:
                raise requests.Timeout("simulated brief hiccup")
            return FakeResp()
    rn = RobotNetwork(robot_ip_map={1: "192.168.100.101", 2: "192.168.100.102"}, session_factory=FakeSession, reconnect_grace_s=2.0)
    assert rn.send_velocity(1, 30.0, 0.0, blocking=True)
    assert rn.send_velocity(1, 30.0, 0.0, blocking=True)
    only_locked_ip = all(u == "http://192.168.100.101/cmd" for u in requested_urls)
    rn._states[2]['engaged'] = True  # sent == 0, should be skipped by stop_all
    orig_get = requests.get
    stop_urls = []
    def fake_get(url, **kw):
        stop_urls.append(url)
        return FakeResp()
    requests.get = fake_get
    try:
        rn.stop_all(blocking=True)
    finally:
        requests.get = orig_get
        rn._closed = True
        with rn._cv:
            rn._cv.notify_all()
    stop_skip_ok = ("http://192.168.100.101/stop" in stop_urls) and ("http://192.168.100.102/stop" not in stop_urls)

    # Part H: Turning left toward goal target is NOT blocked by a pallet 150 mm ahead of nose
    r_turn = ctrl._controllers[0]
    r_turn.state = STATE_DRIVING_TO_GOAL
    r_turn._last_target = [200.0, 979.0, math.pi, 10.0, 2]
    turn_away_clear = not ctrl._is_blocked_by_other_pallet(
        r_turn, [317.0, 979.0, math.pi / 2.0], 40.0, [[348.0, 832.0, 0.0]]
    )

    ok = (
        r2_slowed and blocked_other_pal and dir_ok
        and parked_yield_first and parked_replan_ok and pallet_replan_ok
        and leg2_prio_ok and only_locked_ip and stop_skip_ok and turn_away_clear
    )
    print(f"  {'OK' if ok else 'FAIL'}: r2_slowed={r2_slowed} ({net.last_cmd[2]}), other_pal_stop={blocked_other_pal}, dir8={dir_ok}, parked_replan={parked_yield_first and parked_replan_ok}, pallet_replan={pallet_replan_ok}, leg2_prio={leg2_prio_ok}, ip_lock={only_locked_ip}, stop_skip={stop_skip_ok}, turn_clear={turn_away_clear}")
    return ok


def main():
    print("=" * 60)
    print("  Controller Module — Standalone Simulation Test")
    print("=" * 60)

    results = {
        "Mô phỏng toàn bộ nhiệm vụ": test_full_mission(),
        "Emergency stop":            test_emergency_stop(),
        "Path rỗng":                 test_empty_path(),
        "Dừng khi mất marker":       test_stale_marker_pauses_robot(),
        "Giảm tốc trước khúc cua":   test_curve_braking_profile(),
        "Chống kẹt vận tốc v_real":  test_anti_stall_boost_and_release(),
        "Gắp pallet sâu 2cm thẳng":  test_direct_deeper_pallet_pickup(),
        "Không tràn hàng đợi action": test_lift_action_not_spammed_or_rejected(),
        "Lùi 15cm sau hạ pallet":    test_goal_retreat_15cm(),
        "Không đóng băng chờ nâng":  test_standstill_lift_timer_not_frozen_on_occlusion(),
        "Nhường đường va chạm":      test_runtime_collision_guard_priority_and_hysteresis(),
        "Phân công động từng xe":    test_dynamic_per_robot_dispatch(),
        "Tránh xe đỗ đúng hành lang": test_collision_guard_parked_robot_corridor(),
        "Nháy marker giảm tốc êm":   test_brief_marker_blip_smooth_coast(),
        "Làm mượt chở & hãm đích":   test_carrying_smooth_ramp_and_goal_taper(),
        "Lùi đối xứng & ga đút càng": test_symmetric_pwm_retreat_and_clamped_insertion(),
        "Khóa ga gần pallet & lùi thẳng": test_near_pallet_boost_cap_and_straight_retreat(),
        "Khóa IMU lỗi, hủy đút lệch & bù xoay": test_imu_guard_insert_abort_and_pivot_boost(),
        "Quỹ đạo còn lại 4D & nhường khi v=0": test_remaining_paths_and_v0_collision_yield(),
        "Tự cân tốc độ R5 & lùi nhẹ PWM": test_adaptive_velocity_scaling_and_gentle_retreat(),
        "Khóa lệch đút càng & cấm nâng khống": test_strict_pallet_dock_entry_and_no_fake_lift_timeout(),
        "Chống giật sát pallet & lập lại đường": test_near_pallet_antitwitch_latency_lead_and_requeue(),
        "Khóa lái thẳng & vùng chết đút càng": test_insertion_straight_lock_and_deadband(),
        "Bù xoay khi cua chậm & replan pallet lệch": test_low_v_turn_w_boost_and_shifted_pallet_replan(),
        "Căn 1 lần 7-10cm, nhấc dứt khoát & tiếp cận 360°": test_single_pre_align_and_commit_to_lift(),
        "Phanh khẩn cấp 2 xe chở hàng & gỡ deadlock": test_both_carrying_emergency_stop_and_deadlock_backoff(),
        "Dự đoán giảm tốc, tránh pallet khác & chọn hướng 8 chiều": test_predictive_slowdown_other_pallet_and_8dir_dock(),
    }

    print("\n" + "=" * 60)
    print("  KẾT QUẢ")
    print("=" * 60)
    all_passed = True
    for name, passed in results.items():
        icon = "PASS" if passed else "FAIL"
        print(f"  [{icon}]  {name}")
        if not passed:
            all_passed = False

    print("=" * 60)
    if all_passed:
        print("  Tất cả kiểm thử DAT — Controller san sang!")
    else:
        print("  Mot so kiem thu THAT BAI — xem chi tiet.")
    print("=" * 60)

    sys.exit(0 if all_passed else 1)


if __name__ == "__main__":
    main()
