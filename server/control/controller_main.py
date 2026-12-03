from collections import deque
import math
import time
import sys
import os
import traceback

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'config'))
import constants

PWM_NEUTRAL   = 90
PWM_MAX_DELTA = constants.CONTROLS_MAX_PWM_OFFSET
PWM_MAX       = constants.CONTROLS_MAX_PWM
PWM_MIN       = constants.CONTROLS_MIN_PWM

WAYPOINT_XY_THRESH_MM     = 40.0
WAYPOINT_THETA_THRESH     = 0.4
PALLET_XY_THRESH_MM       = 45.0
PALLET_PRE_DOCK_DIST_MM   = 45.0
PALLET_INSERT_DONE_MM     = -30.0
PALLET_ALIGN_THETA_THRESH = 0.065
ALIGN_SETTLE_TIME_S       = 0.20
ALIGN_MAX_TIME_S          = 4.0
INSERT_MAX_TIME_S         = 3.5
PALLET_ENTRY_HEADING_MAX  = 0.34
PALLET_ENTRY_LATERAL_MAX_MM = 12.5
PALLET_INSERT_ABORT_SHIFT_MM = 55.0
PALLET_INSERT_ABORT_ROT_RAD = 0.65
PALLET_LIFT_ALIGN_MAX     = 0.15
PALLET_LIFT_LATERAL_MAX_MM = 22.0
PALLET_OVERSHOOT_DIST_MM  = 85.0
PALLET_OVERSHOOT_ALPHA    = 1.2
BACKOFF_SPEED_MM_S        = 48.0
BACKOFF_CLEAR_DIST_MM     = 105.0
BACKOFF_MAX_TIME_S        = 2.2
MAX_DOCK_RETRIES          = 2
NEAR_PALLET_DIST_MM       = 260.0
NEAR_PALLET_MAX_SPEED_MM_S = 36.0
NEAR_PALLET_MAX_BOOST_SPEED_MM_S = 50.0
NEAR_PALLET_STALL_BREAKAWAY_MM_S = 62.0
IN_PLACE_RECOVERY_ALPHA   = 1.20
GOAL_RETREAT_DIST_MM      = 150.0
GOAL_RETREAT_SPEED_MM_S   = 80.0
GOAL_RETREAT_LEGACY_PWM   = 76
GOAL_RETREAT_MAX_TIME_S   = 4.5
GOAL_RETREAT_MIN_WALL_MM  = 110.0
INSERT_BASE_SPEED_MM_S    = 40.0
INSERT_MIN_SPEED_MM_S     = 30.0
INSERT_MAX_SPEED_MM_S     = 60.0
INSERT_HEADING_DEADBAND_RAD = 0.065
INSERT_STRAIGHT_LOCK_REM_MM = 30.0
CARRY_MAX_STRAIGHT_SPEED_MM_S  = 48.0
CARRY_MAX_ANGULAR_SPEED_RAD_S  = 0.72
CARRY_MAX_ACCEL_MM_S2          = 60.0
CARRY_MAX_DECEL_MM_S2          = 110.0
CARRY_MAX_ANG_ACCEL_RAD_S2     = 1.10
CARRY_GOAL_TAPER_DIST_MM       = 115.0
CARRY_GOAL_MIN_SPEED_MM_S      = 26.0
DRIVE_MAX_ACCEL_MM_S2          = 160.0
DRIVE_MAX_DECEL_MM_S2          = 220.0
DRIVE_MAX_ANG_ACCEL_RAD_S2     = 3.5
MARKER_COAST_MIN_SPEED_MM_S    = 22.0
COLLISION_STOP_DIST_MM    = 220.0
COLLISION_RESUME_DIST_MM  = 250.0
COLLISION_EMERGENCY_DIST_MM = 155.0
COLLISION_PARKED_LATERAL_MM = 135.0
COLLISION_PARKED_STOP_MM    = 230.0
COLLISION_SINGLE_CARRY_EMERGENCY_MM = 185.0
COLLISION_BOTH_CARRY_EMERGENCY_MM   = 235.0
COLLISION_BOTH_CARRY_STOP_MM        = 285.0
COLLISION_BOTH_CARRY_RESUME_MM      = 315.0
DEADLOCK_YIELD_TRIGGER_S    = 2.5
DEADLOCK_BACKOFF_DURATION_S = 2.0
DEADLOCK_BACKOFF_SPEED_MM_S = 48.0
LIFT_HOLD_TIME_S          = constants.CONTROLS_PALLET_ACTION_TIME_THRESHOLD

STATE_IDLE              = "IDLE"
STATE_DRIVING_TO_PALLET = "DRIVING_TO_PALLET"
STATE_ALIGNING_PALLET   = "ALIGNING_PALLET"
STATE_INSERTING_PALLET  = "INSERTING_PALLET"
STATE_BACKING_OFF       = "BACKING_OFF"
STATE_FAILED            = "FAILED"
STATE_WAITING_LIFT_UP   = "WAITING_LIFT_UP"
STATE_DRIVING_TO_GOAL   = "DRIVING_TO_GOAL"
STATE_WAITING_LIFT_DOWN = "WAITING_LIFT_DOWN"
STATE_RETREATING_GOAL   = "RETREATING_GOAL"
STATE_DONE              = "DONE"

LIFT_STANDSTILL_STATES = (STATE_WAITING_LIFT_UP, STATE_WAITING_LIFT_DOWN)
CARRYING_STATES = (
    STATE_INSERTING_PALLET,
    STATE_WAITING_LIFT_UP,
    STATE_DRIVING_TO_GOAL,
    STATE_WAITING_LIFT_DOWN,
)

TAG_DRIVE  = 0
TAG_PALLET = 1
TAG_GOAL   = 2


class RobotController:
    """Outer-loop Pure Pursuit + curvature speed profiler outputting (v_mm_s, w_deg_s, action)."""

    def __init__(self, hw_id, waypoints, is_pickup_mode=False):
        self.hw_id     = hw_id
        self.waypoints = waypoints
        self.wp_idx    = 0
        self.state     = STATE_IDLE if waypoints else STATE_DONE
        self._lift_time = None
        self._stage_enter_time = None
        self._last_target = None
        self._trajectory_start = None
        self._last_tick_time = None
        self._paused_marker = False
        self._stage_curve = []
        self._stage_curve_key = None
        self._curve_progress_idx = 0
        self._prev_steering_err = 0.0
        self._pickup_gains = is_pickup_mode
        self._dock_attempts = 0
        self.pallet_fid_id = None
        self.last_latency_ms = 0.0
        self.last_wheel_velocities = (0.0, 0.0)
        self.last_velocity_cmd = (0.0, 0.0)
        self._pose_history = deque(maxlen=30)
        self._v_boost = 0.0
        self._last_boost_t = None
        self._retreat_start_pose = None
        self._retreat_heading = 0.0
        self._yield_collision = False
        self._last_known_pose = None
        self._smooth_v = 0.0
        self._smooth_w_rad = 0.0
        self._last_smooth_t = None
        self._theta_history = deque(maxlen=30)
        self._w_boost = 0.0
        self._last_w_boost_t = None
        self._live_pallet_pose = None
        self._insert_pallet_wp = None
        self._imu_bad_count = 0
        self._imu_stabilizer_disabled = False
        self._prev_cam_imu = None
        self._vel_scale = 1.0
        self._overspeed_streak = 0
        self._filt_pallet_pose = None
        self._filt_theta = None
        self._did_pre_align = False
        self._pre_align_start = None
        self._yield_since = None
        self._deadlock_backoff_until = None
        self._replan_blocked = False
        self._pallet_backoff_until = None
        self._last_v_real = None
        self._deadlock_backoff_count = 0
        self.last_cross_track_mm = None
        self._yield_count = 0
        self._prev_yield_logged = False

        self.pallet_wp_idx = None
        for idx, wp in enumerate(self.waypoints):
            if int(wp[4]) == TAG_PALLET:
                self.pallet_wp_idx = idx

    @property
    def is_done(self):
        return self.state in (STATE_DONE, STATE_FAILED)

    @property
    def current_waypoint(self):
        if self._last_target is not None:
            return self._last_target
        if self.wp_idx < len(self.waypoints):
            return self.waypoints[self.wp_idx]
        return None

    def reset_tracking(self):
        self._prev_steering_err = 0.0
        self._pose_history.clear()
        self._v_boost = 0.0
        self._last_boost_t = None
        self._smooth_v = 0.0
        self._smooth_w_rad = 0.0
        self._last_smooth_t = None
        self._theta_history.clear()
        self._w_boost = 0.0
        self._last_w_boost_t = None
        self._overspeed_streak = 0
        self._filt_theta = None
        self._last_v_real = None

    def pause_for_marker_loss(self):
        self._prev_steering_err = 0.0
        self._pose_history.clear()
        self._theta_history.clear()
        self._last_boost_t = None
        self._last_smooth_t = None
        self._overspeed_streak = 0
        self._filt_theta = None
        self._last_v_real = None
        self._v_boost = max(0.0, self._v_boost * 0.65)
        self._smooth_v = 0.0
        self._smooth_w_rad = 0.0
        self._w_boost = 0.0
        self._last_w_boost_t = None

    def _apply_carrying_ramp(self, v_target, w_rad_target, now):
        if self._last_smooth_t is None:
            self._last_smooth_t = now
            self._smooth_v = min(v_target, max(CARRY_GOAL_MIN_SPEED_MM_S, 30.0)) if v_target > 0.0 else v_target
            self._smooth_w_rad = _clamp(w_rad_target, -0.35, 0.35)
            return self._smooth_v, self._smooth_w_rad

        dt = _clamp(now - self._last_smooth_t, 0.0, 0.15)
        self._last_smooth_t = now
        if dt <= 0.0:
            return self._smooth_v, self._smooth_w_rad

        dv = v_target - self._smooth_v
        max_up = CARRY_MAX_ACCEL_MM_S2 * dt
        max_down = CARRY_MAX_DECEL_MM_S2 * dt
        self._smooth_v += _clamp(dv, -max_down, max_up)

        dw = w_rad_target - self._smooth_w_rad
        max_dw = CARRY_MAX_ANG_ACCEL_RAD_S2 * dt
        self._smooth_w_rad += _clamp(dw, -max_dw, max_dw)
        return self._smooth_v, self._smooth_w_rad

    def _apply_drive_ramp(self, v_target, w_rad_target, now):
        if self._last_smooth_t is None:
            self._last_smooth_t = now
            self._smooth_v = v_target
            self._smooth_w_rad = w_rad_target
            return self._smooth_v, self._smooth_w_rad

        dt = _clamp(now - self._last_smooth_t, 0.0, 0.15)
        self._last_smooth_t = now
        if dt <= 0.0:
            return self._smooth_v, self._smooth_w_rad

        dv = v_target - self._smooth_v
        max_up = DRIVE_MAX_ACCEL_MM_S2 * dt
        max_down = DRIVE_MAX_DECEL_MM_S2 * dt
        self._smooth_v += _clamp(dv, -max_down, max_up)

        dw = w_rad_target - self._smooth_w_rad
        max_dw = DRIVE_MAX_ANG_ACCEL_RAD_S2 * dt
        self._smooth_w_rad += _clamp(dw, -max_dw, max_dw)
        return self._smooth_v, self._smooth_w_rad

    def _estimate_real_speed(self, now, rx, ry):
        self._pose_history.append((now, rx, ry))
        for t0, x0, y0 in reversed(self._pose_history):
            dt = now - t0
            if dt >= 0.20:
                return math.hypot(rx - x0, ry - y0) / dt
        return None

    def _estimate_real_ang_speed(self, now, rtheta):
        self._theta_history.append((now, rtheta))
        for t0, th0 in reversed(self._theta_history):
            dt = now - t0
            if dt >= 0.25:
                return _normalize_angle(rtheta - th0) / dt
        return None

    def _apply_speed_feedback(self, v_target, now, rx, ry, allow_scale=True):
        if abs(v_target) < 10.0:
            self._v_boost = 0.0
            self._last_boost_t = now
            self._overspeed_streak = 0
            return v_target

        dt = 0.0 if self._last_boost_t is None else _clamp(now - self._last_boost_t, 0.0, 0.15)
        self._last_boost_t = now
        v_real = self._estimate_real_speed(now, rx, ry)
        self._last_v_real = v_real
        target_mag = abs(v_target)
        if v_real is None:
            if allow_scale and self._vel_scale < 1.0:
                v_cmd = max(8.0, target_mag * self._vel_scale)
                return math.copysign(v_cmd, v_target)
            return v_target

        last_cmd_mag = abs(self.last_velocity_cmd[0]) if hasattr(self, 'last_velocity_cmd') else 0.0
        ref_cmd_mag = last_cmd_mag + max(0.0, -self._v_boost)
        if allow_scale and ref_cmd_mag >= 15.0 and dt > 0.0 and v_real > 2.0:
            eff_gain = _clamp(v_real / ref_cmd_mag, 0.25, 4.0)
            if eff_gain > 2.00 and v_real > max(target_mag * 1.50, 75.0):
                self._overspeed_streak += 1
                if self._overspeed_streak >= 4:
                    target_scale = _clamp(1.0 / eff_gain, 0.38, 1.0)
                    alpha = _clamp(dt * 2.5, 0.0, 0.25)
                    self._vel_scale = _clamp((1.0 - alpha) * self._vel_scale + alpha * target_scale, 0.38, 1.15)
            else:
                self._overspeed_streak = 0
                if eff_gain < 0.85 and self._vel_scale < 1.0:
                    target_scale = min(1.0, self._vel_scale / max(eff_gain, 0.35))
                    alpha = _clamp(dt * 1.5, 0.0, 0.18)
                    self._vel_scale = _clamp((1.0 - alpha) * self._vel_scale + alpha * target_scale, 0.38, 1.15)

        eff_scale = self._vel_scale if allow_scale else 1.0
        scaled_target = target_mag * eff_scale
        if v_real < 0.45 * target_mag:
            self._v_boost += 38.0 * dt
        elif v_real < 0.85 * target_mag:
            self._v_boost += 15.0 * dt
        elif v_real > 1.35 * target_mag:
            self._v_boost -= 35.0 * dt

        self._v_boost = _clamp(self._v_boost, -6.0, 65.0)
        min_cmd = (max(24.0, 24.0 * eff_scale) if eff_scale >= 0.90 else max(12.0, 20.0 * eff_scale)) if allow_scale else 24.0
        v_cmd = _clamp(scaled_target + self._v_boost, min_cmd, target_mag + 65.0)
        return math.copysign(v_cmd, v_target)

    def reset_pids(self):
        self.reset_tracking()

    def _make_cmd(self, linear_mm_s, angular_rad_s, pallet_action=constants.PALLET_ACTION_DONT_SEND):
        angular_rad_s *= constants.CONTROLS_ANGULAR_COMMAND_SIGN
        half_base = constants.CONTROLS_WHEEL_BASE_MM / 2.0
        v_left = linear_mm_s - half_base * angular_rad_s
        v_right = linear_mm_s + half_base * angular_rad_s
        self.last_wheel_velocities = (v_left, v_right)
        w_deg_s = math.degrees(angular_rad_s)
        self.last_velocity_cmd = (float(linear_mm_s), float(w_deg_s))
        return (float(linear_mm_s), float(w_deg_s), pallet_action)

    def _begin_backoff(self, now, reason):
        self._dock_attempts += 1
        self._insert_pallet_wp = None
        self._did_pre_align = False
        self._pre_align_start = None
        self._yield_since = None
        self._deadlock_backoff_until = None
        self._replan_blocked = False
        self._pallet_backoff_until = None
        self._last_v_real = None
        self._deadlock_backoff_count = 0
        self.last_cross_track_mm = None
        self._yield_count = 0
        self._prev_yield_logged = False
        self._pallet_backoff_until = None
        self.reset_tracking()
        if self._dock_attempts > MAX_DOCK_RETRIES:
            print(f"[Controller] R{self.hw_id} DỪNG: gắp pallet thất bại sau {MAX_DOCK_RETRIES} lần thử ({reason}).")
            self.state = STATE_FAILED
            return self._make_cmd(0.0, 0.0)
        print(f"[Controller] R{self.hw_id} lùi ra thử lại lần {self._dock_attempts}/{MAX_DOCK_RETRIES}: {reason}")
        self.state = STATE_BACKING_OFF
        self._stage_enter_time = now
        return self._make_cmd(0.0, 0.0)

    def _finish_backoff(self, rx, ry):
        n = len(self._stage_curve)
        start = max(0, n // 2 - 1)
        best_i, best_d = start, float('inf')
        for i in range(start, n):
            d = math.hypot(self._stage_curve[i][0] - rx, self._stage_curve[i][1] - ry)
            if d < best_d:
                best_d, best_i = d, i
        self._curve_progress_idx = best_i
        self._did_pre_align = False
        self._pre_align_start = None
        self._yield_since = None
        self._deadlock_backoff_until = None
        self._replan_blocked = False
        self._pallet_backoff_until = None
        self._last_v_real = None
        self._deadlock_backoff_count = 0
        self.last_cross_track_mm = None
        self._yield_count = 0
        self._prev_yield_logged = False
        self.reset_tracking()
        self.state = STATE_DRIVING_TO_PALLET

    def _pallet_lateral_error(self, rx, ry, pallet_wp):
        return -(pallet_wp[0] - rx) * math.sin(pallet_wp[2]) - (pallet_wp[1] - ry) * math.cos(pallet_wp[2])

    def _pallet_aim_error(self, rx, ry, rtheta, pallet_wp):
        offset = getattr(constants, 'CV_PALLET_OFFSET', 95.0)
        px = pallet_wp[0] + offset * math.cos(pallet_wp[2])
        py = pallet_wp[1] - offset * math.sin(pallet_wp[2])
        aim_theta = _interpolate_angle(pallet_wp[2], math.atan2(-(py - ry), px - rx), 0.40)
        align_err = _normalize_angle(aim_theta - rtheta)
        rem_forward = (pallet_wp[0] - rx) * math.cos(pallet_wp[2]) - (pallet_wp[1] - ry) * math.sin(pallet_wp[2])
        pallet_dist = math.hypot(pallet_wp[0] - rx, pallet_wp[1] - ry)
        return align_err, rem_forward, pallet_dist

    def _tick_trajectory(self, robot_pose, now, latency_s=0.0):
        if self._trajectory_start is None:
            self._trajectory_start = now

        if self.state == STATE_DRIVING_TO_PALLET and self.pallet_wp_idx is not None:
            stage_start_idx = 0
            stage_end_idx = self.pallet_wp_idx
        else:
            stage_start_idx = self.pallet_wp_idx if self.pallet_wp_idx is not None else 0
            stage_end_idx = len(self.waypoints) - 1

        stage_key = (stage_start_idx, stage_end_idx)
        if self._stage_curve_key != stage_key:
            self._stage_curve = _build_stage_curve(self.waypoints, stage_start_idx, stage_end_idx)
            self._stage_curve_key = stage_key
            self._curve_progress_idx = 0
            self._filt_pallet_pose = None

        rx, ry, rtheta = robot_pose
        if self._filt_theta is None or abs(_normalize_angle(rtheta - self._filt_theta)) > 0.30:
            self._filt_theta = rtheta
        else:
            self._filt_theta = _normalize_angle(
                self._filt_theta + 0.45 * _normalize_angle(rtheta - self._filt_theta)
            )
        rtheta_filt = self._filt_theta
        win_end = min(len(self._stage_curve), self._curve_progress_idx + 40)
        closest_idx = self._curve_progress_idx
        best_dist = float('inf')
        for i in range(self._curve_progress_idx, win_end):
            sx, sy = self._stage_curve[i][0], self._stage_curve[i][1]
            d = math.hypot(sx - rx, sy - ry)
            if d < best_dist:
                best_dist = d
                closest_idx = i
        self._curve_progress_idx = closest_idx
        self.wp_idx = self._stage_curve[closest_idx][3]
        self.last_cross_track_mm = round(best_dist, 1) if best_dist < float('inf') else None

        half_curve_idx = max(1, len(self._stage_curve) // 2) if len(self._stage_curve) >= 2 else 0
        if self.state == STATE_DRIVING_TO_PALLET and self.pallet_wp_idx is not None:
            planned_wp = self.waypoints[self.pallet_wp_idx]
            pallet_wp = planned_wp
            if self._live_pallet_pose is not None:
                lx_p, ly_p, lth_p = self._live_pallet_pose
                live_shift = math.hypot(lx_p - planned_wp[0], ly_p - planned_wp[1])
                live_rot = abs(_normalize_angle(lth_p - planned_wp[2]))
                rot_ok = getattr(constants, 'PALLET_OMNI_APPROACH', False) or live_rot <= 0.6
                if live_shift <= 110.0 and rot_ok:
                    if self._filt_pallet_pose is None:
                        self._filt_pallet_pose = [float(lx_p), float(ly_p), float(lth_p)]
                    else:
                        beta = 0.25
                        fx, fy, fth = self._filt_pallet_pose
                        self._filt_pallet_pose = [
                            fx + beta * (lx_p - fx),
                            fy + beta * (ly_p - fy),
                            _normalize_angle(fth + beta * _normalize_angle(lth_p - fth)),
                        ]
                    pallet_wp = [
                        self._filt_pallet_pose[0],
                        self._filt_pallet_pose[1],
                        self._filt_pallet_pose[2],
                        planned_wp[3],
                        planned_wp[4],
                    ]
                elif math.hypot(planned_wp[0] - rx, planned_wp[1] - ry) < NEAR_PALLET_DIST_MM:
                    print(
                        f"[Controller] R{self.hw_id} pallet lệch khỏi đường gốc "
                        f"({live_shift:.0f}mm, {math.degrees(live_rot):.0f}°) -> lập lại đường!"
                    )
                    self.state = STATE_FAILED
                    return self._make_cmd(0.0, 0.0)
            pallet_dist = math.hypot(pallet_wp[0] - rx, pallet_wp[1] - ry)
            if pallet_dist <= PALLET_PRE_DOCK_DIST_MM:
                heading_err = _normalize_angle(pallet_wp[2] - rtheta)
                lateral_err = self._pallet_lateral_error(rx, ry, pallet_wp)
                rem_forward = (pallet_wp[0] - rx) * math.cos(pallet_wp[2]) - (pallet_wp[1] - ry) * math.sin(pallet_wp[2])
                aligned_for_insert = (
                    abs(heading_err) <= PALLET_ENTRY_HEADING_MAX
                    and abs(lateral_err) <= PALLET_ENTRY_LATERAL_MAX_MM
                )
                near_aligned = aligned_for_insert and (-10.0 <= rem_forward <= PALLET_PRE_DOCK_DIST_MM)
                if aligned_for_insert and (self._curve_progress_idx >= half_curve_idx or near_aligned):
                    self.state = STATE_INSERTING_PALLET
                    self._stage_enter_time = now
                    self._insert_pallet_wp = list(pallet_wp)
                    self.reset_tracking()
                    self._last_target = [
                        pallet_wp[0] + abs(PALLET_INSERT_DONE_MM) * math.cos(pallet_wp[2]),
                        pallet_wp[1] - abs(PALLET_INSERT_DONE_MM) * math.sin(pallet_wp[2]),
                        pallet_wp[2],
                        pallet_wp[3],
                        pallet_wp[4],
                    ]
                    return self._make_cmd(INSERT_BASE_SPEED_MM_S, 0.0)
                if self._curve_progress_idx >= half_curve_idx and (rem_forward <= 15.0 or pallet_dist <= 22.0):
                    return self._begin_backoff(now, f"vào pallet lệch góc {math.degrees(heading_err):.0f}° / ngang {lateral_err:.0f}mm")
        else:
            goal_wp = self.waypoints[stage_end_idx]
            goal_dist = math.hypot(goal_wp[0] - rx, goal_wp[1] - ry)
            if goal_dist <= WAYPOINT_XY_THRESH_MM and self._curve_progress_idx >= half_curve_idx:
                self.state = STATE_WAITING_LIFT_DOWN
                self._lift_time = now
                self.reset_tracking()
                return self._make_cmd(0.0, 0.0, constants.PALLET_ACTION_LIFT_DOWN)

        base_lookahead = getattr(constants, 'CONTROLS_LOOKAHEAD_DIST_MM', 55.0)
        if self.state == STATE_DRIVING_TO_PALLET and self.pallet_wp_idx is not None:
            lookahead_dist = _clamp(0.55 * pallet_dist, 46.0, base_lookahead) if pallet_dist < NEAR_PALLET_DIST_MM else base_lookahead
        else:
            lookahead_dist = base_lookahead

        s_now = self._stage_curve[closest_idx][4]
        look_idx = len(self._stage_curve) - 1
        brake_idx = len(self._stage_curve) - 1
        curv_idx = len(self._stage_curve) - 1
        found_look = False
        found_brake = False
        found_curv = False
        for i in range(closest_idx, len(self._stage_curve)):
            s_i = self._stage_curve[i][4]
            if not found_look and s_i >= s_now + lookahead_dist:
                look_idx = i
                found_look = True
            if not found_brake and s_i >= s_now + 50.0:
                brake_idx = i
                found_brake = True
            if not found_curv and s_i >= s_now + 85.0:
                curv_idx = i
                found_curv = True
            if found_look and found_brake and found_curv:
                break

        lx, ly, ltheta, _, _, _ = self._stage_curve[look_idx]
        v_prof_cap = min(self._stage_curve[i][5] for i in range(closest_idx, brake_idx + 1))
        end_wp = self.waypoints[stage_end_idx]
        self._last_target = [lx, ly, ltheta, end_wp[3], end_wp[4]]

        if latency_s > 0.005:
            lead_t = _clamp(latency_s, 0.0, 0.14) * 0.65
            v_last, w_deg_last = self.last_velocity_cmd
            rx_s = rx + v_last * math.cos(rtheta_filt) * lead_t
            ry_s = ry - v_last * math.sin(rtheta_filt) * lead_t
            rtheta_s = _normalize_angle(rtheta_filt + math.radians(w_deg_last) * lead_t)
        else:
            rx_s, ry_s, rtheta_s = rx, ry, rtheta_filt

        dx = lx - rx_s
        dy_cart = -(ly - ry_s)
        dist_to_look = max(math.hypot(dx, dy_cart), 1.0)
        alpha = _normalize_angle(math.atan2(dy_cart, dx) - rtheta_s)
        tangent_err = _normalize_angle(ltheta - rtheta_s)
        if self.state == STATE_DRIVING_TO_PALLET and dist_to_look < 50.0:
            w_pursuit = _clamp((dist_to_look - 25.0) / 35.0, 0.1, 0.85)
        else:
            w_pursuit = _clamp((dist_to_look - 15.0) / 30.0, 0.2, 0.85)
        steering_err = _interpolate_angle(tangent_err, alpha, w_pursuit)
        d_steering = _clamp(_normalize_angle(steering_err - self._prev_steering_err), -0.08, 0.08)
        self._prev_steering_err = steering_err

        near_pallet = (
            self.state == STATE_DRIVING_TO_PALLET
            and self.pallet_wp_idx is not None
            and pallet_dist < NEAR_PALLET_DIST_MM
        )
        if near_pallet and pallet_dist < PALLET_OVERSHOOT_DIST_MM and abs(alpha) > PALLET_OVERSHOOT_ALPHA:
            return self._begin_backoff(now, f"lố điểm pallet (alpha={math.degrees(alpha):.0f}°)")

        upcoming_turn = max(
            abs(_normalize_angle(self._stage_curve[curv_idx][2] - self._stage_curve[closest_idx][2])),
            abs(_normalize_angle(ltheta - self._stage_curve[closest_idx][2])),
        )
        is_curve_segment = upcoming_turn > 0.15 or abs(steering_err) > 0.15 or abs(alpha) > 0.18
        slowdown = (
            1.0 + getattr(constants, 'CONTROLS_CURVATURE_SLOWDOWN_K', 0.85)
            * (abs(steering_err) + 0.85 * upcoming_turn + 0.5 * abs(alpha))
            if is_curve_segment else 1.0
        )

        carrying = (self.state == STATE_DRIVING_TO_GOAL)
        straight_cap = CARRY_MAX_STRAIGHT_SPEED_MM_S if carrying else constants.CONTROLS_MAX_STRAIGHT_SPEED_MM_S
        speed_ceiling = (
            constants.CONTROLS_MAX_LINEAR_SPEED_MM_S
            if is_curve_segment else straight_cap
        )
        min_moving_speed = getattr(constants, 'CONTROLS_MIN_MOVING_SPEED_MM_S', 38.0)
        speed_ceiling = min(speed_ceiling, max(min_moving_speed, v_prof_cap))

        if abs(alpha) > 0.85:
            linear_velocity = 0.0
        elif abs(alpha) > 0.55 or abs(steering_err) > 0.45:
            linear_velocity = max(26.0, min_moving_speed * max(0.68, math.cos(alpha)))
        else:
            linear_velocity = _clamp(speed_ceiling / slowdown, min_moving_speed, speed_ceiling)

        if near_pallet:
            linear_velocity = min(linear_velocity, NEAR_PALLET_MAX_SPEED_MM_S)

        if carrying and goal_dist < CARRY_GOAL_TAPER_DIST_MM:
            taper_span = max(CARRY_GOAL_TAPER_DIST_MM - WAYPOINT_XY_THRESH_MM, 1.0)
            frac = _clamp((goal_dist - WAYPOINT_XY_THRESH_MM) / taper_span, 0.0, 1.0)
            taper_cap = CARRY_GOAL_MIN_SPEED_MM_S + frac * (linear_velocity - CARRY_GOAL_MIN_SPEED_MM_S)
            linear_velocity = min(linear_velocity, taper_cap)

        if near_pallet and abs(steering_err) < 0.35 and abs(alpha) < 0.45:
            pp_gain = 0.90
            kd_eff = 0.0
            max_omega = 0.20 if pallet_dist < 130.0 else 0.35
        else:
            pp_gain = 1.55
            kd_eff = getattr(constants, 'CONTROLS_PURE_PURSUIT_KD_THETA', 0.18)
            max_omega = CARRY_MAX_ANGULAR_SPEED_RAD_S if carrying else constants.CONTROLS_MAX_ANGULAR_SPEED_RAD_S

        omega_pp = pp_gain * max(linear_velocity, min_moving_speed) * math.sin(alpha) / max(dist_to_look, 42.0)
        kp_th = getattr(constants, 'CONTROLS_PURE_PURSUIT_KP_THETA', 0.90)
        omega_pd = kp_th * steering_err + kd_eff * d_steering
        angular_velocity = _clamp(omega_pp + omega_pd, -max_omega, max_omega)
        if (
            self.state == STATE_DRIVING_TO_PALLET
            and self.pallet_wp_idx is not None
            and pallet_dist < 160.0
            and self._curve_progress_idx >= half_curve_idx
        ):
            h_err = _normalize_angle(pallet_wp[2] - rtheta)
            lat_err = self._pallet_lateral_error(rx, ry, pallet_wp)
            if abs(h_err) <= 0.072 and abs(lat_err) <= 5.0 and abs(alpha) <= 0.08:
                angular_velocity = 0.0
        elif not is_curve_segment and abs(angular_velocity) < math.radians(2.5) and abs(alpha) < 0.06:
            angular_velocity = 0.0
        if linear_velocity > 0.0:
            linear_velocity = self._apply_speed_feedback(linear_velocity, now, rx, ry)
            stalled = (self._last_v_real is not None and self._last_v_real < 12.0)
            if near_pallet:
                near_cap = NEAR_PALLET_STALL_BREAKAWAY_MM_S if stalled else NEAR_PALLET_MAX_BOOST_SPEED_MM_S
                linear_velocity = min(linear_velocity, near_cap)
            if carrying:
                carry_cap = (CARRY_MAX_STRAIGHT_SPEED_MM_S + 20.0) if stalled else (CARRY_MAX_STRAIGHT_SPEED_MM_S + 10.0)
                linear_velocity = min(linear_velocity, carry_cap)
        if carrying:
            linear_velocity, angular_velocity = self._apply_carrying_ramp(linear_velocity, angular_velocity, now)
        else:
            linear_velocity, angular_velocity = self._apply_drive_ramp(linear_velocity, angular_velocity, now)
        if abs(linear_velocity) < 32.0 and abs(angular_velocity) > 0.15:
            dt_w = 0.0 if self._last_w_boost_t is None else _clamp(now - self._last_w_boost_t, 0.0, 0.15)
            self._last_w_boost_t = now
            w_real = self._estimate_real_ang_speed(now, rtheta)
            if w_real is not None:
                if abs(w_real) < 0.14:
                    self._w_boost = min(0.75, self._w_boost + 0.65 * dt_w)
                else:
                    self._w_boost = max(0.0, self._w_boost - 2.0 * dt_w)
            w_cap = 1.55 if abs(linear_velocity) < 1e-6 else 1.20
            angular_velocity = math.copysign(min(w_cap, abs(angular_velocity) + self._w_boost), angular_velocity)
        else:
            self._w_boost = 0.0
            self._last_w_boost_t = now
        return self._make_cmd(linear_velocity, angular_velocity)

    def tick(self, robot_pose, now, latency_s=0.0, live_pallet_pose=None):
        try:
            if self.is_done or not self.waypoints:
                return None

            self.last_latency_ms = round(latency_s * 1000.0, 1)
            self._last_known_pose = list(robot_pose)
            self._live_pallet_pose = live_pallet_pose

            if self.state == STATE_IDLE:
                self.state = STATE_DRIVING_TO_PALLET
                self.wp_idx = 0
                self.reset_tracking()

            if self.state == STATE_INSERTING_PALLET:
                pallet_wp = self._insert_pallet_wp or self.waypoints[self.pallet_wp_idx]
                insert_depth = abs(PALLET_INSERT_DONE_MM)
                self._last_target = [
                    pallet_wp[0] + insert_depth * math.cos(pallet_wp[2]),
                    pallet_wp[1] - insert_depth * math.sin(pallet_wp[2]),
                    pallet_wp[2],
                    pallet_wp[3],
                    pallet_wp[4],
                ]
                rx, ry, rtheta = robot_pose
                align_err, rem_forward, _ = self._pallet_aim_error(rx, ry, rtheta, pallet_wp)
                lateral_err = self._pallet_lateral_error(rx, ry, pallet_wp)
                pal_shift, pal_rot = 0.0, 0.0
                if self._live_pallet_pose is not None:
                    lx_p, ly_p, lth_p = self._live_pallet_pose
                    pal_shift = math.hypot(lx_p - pallet_wp[0], ly_p - pallet_wp[1])
                    pal_rot = abs(_normalize_angle(lth_p - pallet_wp[2]))
                    if pal_rot > PALLET_INSERT_ABORT_ROT_RAD or pal_shift > PALLET_INSERT_ABORT_SHIFT_MM:
                        if rem_forward <= 0.0:
                            self.state = STATE_WAITING_LIFT_UP
                            self._lift_time = now
                            self._insert_pallet_wp = None
                            self.reset_tracking()
                            return self._make_cmd(0.0, 0.0, constants.PALLET_ACTION_LIFT_UP)
                        return self._begin_backoff(now, f"pallet bị đẩy lệch ({pal_shift:.0f}mm, {math.degrees(pal_rot):.0f}°)")
                if abs(align_err) > 0.48:
                    if rem_forward <= 0.0:
                        self.state = STATE_WAITING_LIFT_UP
                        self._lift_time = now
                        self._insert_pallet_wp = None
                        self.reset_tracking()
                        return self._make_cmd(0.0, 0.0, constants.PALLET_ACTION_LIFT_UP)
                    return self._begin_backoff(now, f"lệch hướng khi đút càng {math.degrees(align_err):.0f}°")
                reached = rem_forward <= PALLET_INSERT_DONE_MM
                timed_out = now - self._stage_enter_time >= INSERT_MAX_TIME_S
                if reached:
                    self.state = STATE_WAITING_LIFT_UP
                    self._lift_time = now
                    self._insert_pallet_wp = None
                    self.reset_tracking()
                    return self._make_cmd(0.0, 0.0, constants.PALLET_ACTION_LIFT_UP)
                if timed_out:
                    pallet_stable = self._live_pallet_pose is None or (pal_rot <= 0.45 and pal_shift <= 40.0)
                    if rem_forward <= 0.0 or (
                        rem_forward <= PALLET_INSERT_DONE_MM + 12.0
                        and abs(align_err) <= 0.25
                        and abs(lateral_err) <= 15.0
                        and pallet_stable
                    ):
                        self.state = STATE_WAITING_LIFT_UP
                        self._lift_time = now
                        self._insert_pallet_wp = None
                        self.reset_tracking()
                        return self._make_cmd(0.0, 0.0, constants.PALLET_ACTION_LIFT_UP)
                    return self._begin_backoff(now, "hết giờ đút càng nhưng chưa vào đủ sâu")
                v_ins = _clamp(
                    self._apply_speed_feedback(INSERT_BASE_SPEED_MM_S, now, rx, ry, allow_scale=True),
                    INSERT_MIN_SPEED_MM_S,
                    INSERT_MAX_SPEED_MM_S,
                )
                if rem_forward <= INSERT_STRAIGHT_LOCK_REM_MM or (
                    abs(align_err) <= INSERT_HEADING_DEADBAND_RAD and abs(lateral_err) <= 5.0
                ):
                    omega = 0.0
                else:
                    eff_err = align_err + _clamp(0.012 * lateral_err, -0.22, 0.22)
                    omega = _clamp(0.35 * eff_err, -0.18, 0.18)
                return self._make_cmd(v_ins, omega)

            if self.state == STATE_BACKING_OFF:
                pallet_wp = self.waypoints[self.pallet_wp_idx]
                rx, ry, _ = robot_pose
                pallet_dist = math.hypot(pallet_wp[0] - rx, pallet_wp[1] - ry)
                if pallet_dist >= BACKOFF_CLEAR_DIST_MM or now - self._stage_enter_time >= BACKOFF_MAX_TIME_S:
                    self._finish_backoff(rx, ry)
                    return self._make_cmd(0.0, 0.0)
                v_back = self._apply_speed_feedback(-BACKOFF_SPEED_MM_S, now, rx, ry, allow_scale=False)
                return self._make_cmd(v_back, 0.0)

            if self.state == STATE_WAITING_LIFT_UP:
                if now - self._lift_time >= LIFT_HOLD_TIME_S:
                    self.state = STATE_DRIVING_TO_GOAL
                    if self.pallet_wp_idx is not None:
                        self._trajectory_start = now - (self.waypoints[self.pallet_wp_idx][3] + LIFT_HOLD_TIME_S)
                    self.reset_tracking()
                return self._make_cmd(0.0, 0.0, constants.PALLET_ACTION_DONT_SEND)

            if self.state == STATE_WAITING_LIFT_DOWN:
                if now - self._lift_time >= LIFT_HOLD_TIME_S:
                    self.state = STATE_RETREATING_GOAL
                    self._retreat_start_pose = (robot_pose[0], robot_pose[1])
                    self._retreat_heading = robot_pose[2]
                    self._stage_enter_time = now
                    self.reset_tracking()
                    target_dist = GOAL_RETREAT_DIST_MM + 10.0
                    self._last_target = [
                        robot_pose[0] - target_dist * math.cos(robot_pose[2]),
                        robot_pose[1] + target_dist * math.sin(robot_pose[2]),
                        robot_pose[2],
                        self.waypoints[-1][3],
                        TAG_DRIVE,
                    ]
                    return self._make_cmd(0.0, 0.0, constants.PALLET_ACTION_DONT_SEND)
                return self._make_cmd(0.0, 0.0, constants.PALLET_ACTION_DONT_SEND)

            if self.state == STATE_RETREATING_GOAL:
                rx, ry, rtheta = robot_pose
                sx, sy = self._retreat_start_pose
                retreated = math.hypot(rx - sx, ry - sy)
                target_dist = GOAL_RETREAT_DIST_MM + 10.0
                self._last_target = [
                    sx - target_dist * math.cos(self._retreat_heading),
                    sy + target_dist * math.sin(self._retreat_heading),
                    self._retreat_heading,
                    self.waypoints[-1][3],
                    TAG_DRIVE,
                ]
                bx = -math.cos(rtheta)
                by = math.sin(rtheta)
                w_mm = getattr(constants, 'CV_SANDBOX_WIDTH', 2000.0)
                h_mm = getattr(constants, 'CV_SANDBOX_HEIGHT', 1500.0)
                near_wall = (
                    (rx <= GOAL_RETREAT_MIN_WALL_MM and bx < -0.2)
                    or (rx >= w_mm - GOAL_RETREAT_MIN_WALL_MM and bx > 0.2)
                    or (ry <= GOAL_RETREAT_MIN_WALL_MM and by < -0.2)
                    or (ry >= h_mm - GOAL_RETREAT_MIN_WALL_MM and by > 0.2)
                )
                if retreated >= GOAL_RETREAT_DIST_MM or near_wall or now - self._stage_enter_time >= GOAL_RETREAT_MAX_TIME_S:
                    self.state = STATE_DONE
                    self.reset_tracking()
                    return self._make_cmd(0.0, 0.0, constants.PALLET_ACTION_DONT_SEND)
                heading_err = _normalize_angle(self._retreat_heading - rtheta)
                omega_ret = _clamp(heading_err * 1.4, -0.55, 0.55)
                return self._make_cmd(-GOAL_RETREAT_SPEED_MM_S, omega_ret, constants.PALLET_ACTION_DONT_SEND)

            return self._tick_trajectory(robot_pose, now, latency_s=latency_s)
        except Exception as e:
            print(f"[RobotController][ERROR] Lỗi trong tick R{self.hw_id}: {e}\n{traceback.format_exc()}")
            raise


class ControllerMain:

    def __init__(self, network):
        self._network     = network
        self._controllers = {}
        self._hw_id_map   = {}
        self._loaded      = False
        self._paused      = False
        self._manual_hw_ids = set()
        self._last_activity = None
        self._hw_vel_scale = {}

    def load_paths(self, paths, robot_hw_ids, start_time=None):
        try:
            if len(paths) != len(robot_hw_ids) or len(set(robot_hw_ids)) != len(robot_hw_ids):
                raise ValueError('Path/robot IDs must match and be unique')
            start_time = time.monotonic() if start_time is None else start_time
            self._controllers.clear()
            self._hw_id_map.clear()

            for idx, (path, hw_id) in enumerate(zip(paths, robot_hw_ids)):
                if path:
                    has_pallet_tag = any(wp[4] == TAG_PALLET for wp in path)
                    self._controllers[idx] = RobotController(hw_id, path, is_pickup_mode=has_pallet_tag)
                    self._controllers[idx]._trajectory_start = start_time
                    self._hw_id_map[idx] = hw_id
                    print(f"[Controller] Robot idx={idx} hw_id={hw_id}: {len(path)} waypoints nạp thành công.")
                else:
                    print(f"[Controller] Robot idx={idx} hw_id={hw_id}: không có path, bỏ qua.")

            self._loaded = True
            print(f"[Controller] Đã nạp {len(self._controllers)} robot(s).")
        except Exception as e:
            print(f"[ControllerMain][ERROR] Lỗi load_paths: {e}\n{traceback.format_exc()}")
            raise

    def assign_robot_path(self, hw_id, path, start_time=None):
        """Dynamically assign or replace trajectory for a single idle robot without disturbing others."""
        if not path:
            return False
        start_time = time.monotonic() if start_time is None else start_time
        target_idx = None
        for idx, existing_hw in self._hw_id_map.items():
            if existing_hw == hw_id:
                target_idx = idx
                break
        if target_idx is None:
            target_idx = (max(self._hw_id_map.keys()) + 1) if self._hw_id_map else 0
        has_pallet_tag = any(wp[4] == TAG_PALLET for wp in path)
        ctrl = RobotController(hw_id, path, is_pickup_mode=has_pallet_tag)
        ctrl._trajectory_start = start_time
        ctrl._vel_scale = self._hw_vel_scale.get(hw_id, 1.0)
        self._controllers[target_idx] = ctrl
        self._hw_id_map[target_idx] = hw_id
        self._loaded = True
        print(f"[Controller] Dynamic assign R{hw_id} (idx={target_idx}): {len(path)} waypoints.")
        return True

    def is_robot_busy(self, hw_id):
        for idx, existing_hw in self._hw_id_map.items():
            if existing_hw == hw_id and idx in self._controllers:
                return not self._controllers[idx].is_done
        return False

    def get_robot_state(self, hw_id):
        for idx, existing_hw in self._hw_id_map.items():
            if existing_hw == hw_id and idx in self._controllers:
                return self._controllers[idx].state
        return STATE_IDLE

    def is_replan_blocked(self, hw_id):
        for idx, existing_hw in self._hw_id_map.items():
            if existing_hw == hw_id and idx in self._controllers:
                return bool(self._controllers[idx]._replan_blocked)
        return False

    def is_robot_yielding(self, hw_id):
        for idx, existing_hw in self._hw_id_map.items():
            if existing_hw == hw_id and idx in self._controllers:
                return bool(self._controllers[idx]._yield_collision)
        return False

    def clear_robot(self, hw_id):
        for idx, existing_hw in list(self._hw_id_map.items()):
            if existing_hw == hw_id:
                self._controllers.pop(idx, None)
                self._hw_id_map.pop(idx, None)

    def get_active_paths_by_fid(self):
        out = {}
        for idx, ctrl in self._controllers.items():
            if ctrl.is_done or not ctrl.waypoints:
                continue
            hw_id = self._hw_id_map[idx]
            try:
                fid = constants.ROBOT_FIDUCIALS[constants.ROBOT_HARDWARE_NUMBERS.index(hw_id)]
                out[fid] = ctrl.waypoints
            except (ValueError, IndexError):
                pass
        return out

    def get_progress_by_fid(self):
        out = {}
        for idx, ctrl in self._controllers.items():
            if ctrl.is_done or not ctrl.waypoints:
                continue
            hw_id = self._hw_id_map[idx]
            try:
                fid = constants.ROBOT_FIDUCIALS[constants.ROBOT_HARDWARE_NUMBERS.index(hw_id)]
                out[fid] = int(ctrl.wp_idx)
            except (ValueError, IndexError):
                pass
        return out

    def get_remaining_paths_for_planner(self, now=None):
        now = time.monotonic() if now is None else now
        out = []
        for idx, ctrl in self._controllers.items():
            if ctrl.is_done or not ctrl.waypoints:
                continue
            start_i = max(0, min(int(ctrl.wp_idx), len(ctrl.waypoints) - 1))
            elapsed = (
                max(0.0, float(now - ctrl._trajectory_start))
                if ctrl._trajectory_start is not None else 0.0
            )
            rem = [
                [float(wp[0]), float(wp[1]), float(wp[2]), max(0.0, float(wp[3]) - elapsed), float(wp[4])]
                for wp in ctrl.waypoints[start_i:]
            ]
            if rem:
                out.append(rem)
        return out

    def set_manual_override(self, hw_id, enabled):
        if enabled:
            self._manual_hw_ids.add(hw_id)
            if self.is_robot_busy(hw_id):
                self._network.stop_robot(hw_id)
        else:
            self._manual_hw_ids.discard(hw_id)

    def is_manual_override(self, hw_id):
        return hw_id in self._manual_hw_ids

    def pause_all(self):
        self._paused = True
        for idx, ctrl in self._controllers.items():
            hw_id = self._hw_id_map[idx]
            if not ctrl.is_done and hw_id not in self._manual_hw_ids:
                ctrl.reset_tracking()
                ctrl.last_wheel_velocities = (0.0, 0.0)
                ctrl.last_velocity_cmd = (0.0, 0.0)
                self._network.stop_robot(hw_id)

    def resume_all(self):
        self._paused = False
        self._last_activity = time.monotonic()
        for ctrl in self._controllers.values():
            ctrl._last_tick_time = self._last_activity
            ctrl.reset_tracking()

    def is_paused(self):
        return self._paused

    @staticmethod
    def _freeze_controller_clocks(ctrl, dt):
        if dt <= 0.0:
            return
        if ctrl._trajectory_start is not None:
            ctrl._trajectory_start += dt
        if ctrl._lift_time is not None:
            ctrl._lift_time += dt
        if ctrl._stage_enter_time is not None:
            ctrl._stage_enter_time += dt

    def hold_stale(self):
        """Camera frame stale: stop robots and freeze the trajectory clock."""
        if not self._loaded:
            return
        now = time.monotonic()
        dt = 0.0 if self._last_activity is None else max(0.0, now - self._last_activity)
        self._last_activity = now
        for idx, ctrl in self._controllers.items():
            hw_id = self._hw_id_map[idx]
            if ctrl.is_done or hw_id in self._manual_hw_ids:
                continue
            self._freeze_controller_clocks(ctrl, dt)
            ctrl._last_tick_time = now
            ctrl.reset_tracking()
            ctrl.last_wheel_velocities = (0.0, 0.0)
            ctrl.last_velocity_cmd = (0.0, 0.0)
            if not self._network.stop_robot(hw_id):
                raise RuntimeError('Stale-frame stop rejected')

    def _dispatch_command(self, hw_id, linear_mm_s, angular_deg_s, pallet_action, use_legacy_pwm=False, stabilizer=None, vel_scale=1.0):
        if use_legacy_pwm and hasattr(self._network, 'send_command'):
            if linear_mm_s < -1.0:
                diff = int(round(_clamp(math.radians(angular_deg_s) * 10.0, -5.0, 5.0)))
                scale = _clamp(vel_scale, 0.45, 1.0)
                soft_base = 90.0 - (90.0 - GOAL_RETREAT_LEGACY_PWM) * scale
                l_pwm = int(_clamp(round(soft_base - diff), 70, 86))
                r_pwm = int(_clamp(round(soft_base + diff), 70, 86))
                return self._network.send_command(hw_id, l_pwm, r_pwm, pallet_action)
            left_pwm, right_pwm = _velocity_to_legacy_pwms(linear_mm_s, math.radians(angular_deg_s))
            return self._network.send_command(hw_id, left_pwm, right_pwm, pallet_action)
        if hasattr(self._network, 'send_velocity'):
            if stabilizer is not None:
                try:
                    return self._network.send_velocity(hw_id, linear_mm_s, angular_deg_s, pallet_action, stabilizer=stabilizer)
                except TypeError:
                    pass
            return self._network.send_velocity(hw_id, linear_mm_s, angular_deg_s, pallet_action)
        left_pwm, right_pwm = _velocity_to_legacy_pwms(linear_mm_s, math.radians(angular_deg_s))
        return self._network.send_command(hw_id, left_pwm, right_pwm, pallet_action)

    @staticmethod
    def _state_priority(state, hw_id):
        tier = 2 if state in CARRYING_STATES else (1 if state not in (STATE_IDLE, STATE_DONE, STATE_FAILED) else 0)
        return (tier, -int(hw_id))

    def _pair_collision_thresholds(self, ctrl, my_state, other_state):
        both_carry = (my_state in CARRYING_STATES) and (other_state in CARRYING_STATES)
        one_carry = (my_state in CARRYING_STATES) or (other_state in CARRYING_STATES)
        emerg_dist = (
            COLLISION_BOTH_CARRY_EMERGENCY_MM
            if both_carry else (
                COLLISION_SINGLE_CARRY_EMERGENCY_MM if one_carry else COLLISION_EMERGENCY_DIST_MM
            )
        )
        if both_carry:
            stop_dist = COLLISION_BOTH_CARRY_RESUME_MM if ctrl._yield_collision else COLLISION_BOTH_CARRY_STOP_MM
        else:
            stop_dist = COLLISION_RESUME_DIST_MM if ctrl._yield_collision else COLLISION_STOP_DIST_MM
        return emerg_dist, stop_dist

    def _should_yield_collision(self, ctrl, hw_id, fid_id, pose, linear_mm_s, pose_by_fid, busy_by_fid):
        if pose is None:
            return False
        x_i, y_i, th_i = pose
        my_prio = self._state_priority(ctrl.state, hw_id)
        if abs(linear_mm_s) < 2.0:
            for fid_j, pose_j in pose_by_fid.items():
                if fid_j == fid_id or pose_j is None:
                    continue
                other_hw, other_state, other_busy = busy_by_fid.get(fid_j, (999, STATE_IDLE, False))
                if not other_busy:
                    continue
                emerg_dist, _ = self._pair_collision_thresholds(ctrl, ctrl.state, other_state)
                if math.hypot(pose_j[0] - x_i, pose_j[1] - y_i) < emerg_dist and my_prio < self._state_priority(other_state, other_hw):
                    return True
            return False
        ux = math.cos(th_i) if linear_mm_s > 0.0 else -math.cos(th_i)
        uy = -math.sin(th_i) if linear_mm_s > 0.0 else math.sin(th_i)
        tx_u = ty_u = None
        if linear_mm_s > 0.0 and ctrl._last_target is not None:
            tdx = ctrl._last_target[0] - x_i
            tdy = ctrl._last_target[1] - y_i
            td = math.hypot(tdx, tdy)
            if td > 1e-3:
                tx_u, ty_u = tdx / td, tdy / td

        for fid_j, pose_j in pose_by_fid.items():
            if fid_j == fid_id or pose_j is None:
                continue
            dx = pose_j[0] - x_i
            dy = pose_j[1] - y_i
            dist = math.hypot(dx, dy)
            other_hw, other_state, other_busy = busy_by_fid.get(fid_j, (999, STATE_IDLE, False))
            emerg_dist, pair_stop_dist = self._pair_collision_thresholds(ctrl, ctrl.state, other_state)
            if dist >= pair_stop_dist:
                continue
            along = dx * ux + dy * uy
            lateral = abs(-dx * uy + dy * ux)
            approach = along / max(dist, 1.0)
            if not other_busy:
                if along > 0.0 and lateral < COLLISION_PARKED_LATERAL_MM and dist < COLLISION_PARKED_STOP_MM:
                    if tx_u is not None and dist >= 155.0:
                        along_t = dx * tx_u + dy * ty_u
                        lat_t = abs(-dx * ty_u + dy * tx_u)
                        if along_t <= 0.0 or lat_t >= COLLISION_PARKED_LATERAL_MM:
                            continue
                    return True
                continue
            if dist < emerg_dist and approach > 0.15:
                return True
            other_prio = self._state_priority(other_state, other_hw)
            if dist < pair_stop_dist and approach > 0.25 and my_prio < other_prio:
                return True
        return False

    def _can_deadlock_backoff(self, ctrl, hw_id, fid_id, pose, pose_by_fid, busy_by_fid, yield_by_fid=None, cmd_by_fid=None, require_other_stopped=False):
        if pose is None or ctrl.state not in (STATE_DRIVING_TO_PALLET, STATE_DRIVING_TO_GOAL):
            return False
        x_i, y_i, th_i = pose
        bx = -math.cos(th_i)
        by = math.sin(th_i)
        w_mm = getattr(constants, 'CV_SANDBOX_WIDTH', 2000.0)
        h_mm = getattr(constants, 'CV_SANDBOX_HEIGHT', 1500.0)
        if (
            (x_i <= GOAL_RETREAT_MIN_WALL_MM and bx < -0.2)
            or (x_i >= w_mm - GOAL_RETREAT_MIN_WALL_MM and bx > 0.2)
            or (y_i <= GOAL_RETREAT_MIN_WALL_MM and by < -0.2)
            or (y_i >= h_mm - GOAL_RETREAT_MIN_WALL_MM and by > 0.2)
        ):
            return False
        my_prio = self._state_priority(ctrl.state, hw_id)
        ux = math.cos(th_i)
        uy = -math.sin(th_i)
        has_higher_blocker = False
        for fid_j, pose_j in pose_by_fid.items():
            if fid_j == fid_id or pose_j is None:
                continue
            dx = pose_j[0] - x_i
            dy = pose_j[1] - y_i
            dist = math.hypot(dx, dy)
            along_back = dx * bx + dy * by
            lat_back = abs(-dx * by + dy * bx)
            if along_back > 0.0 and lat_back < COLLISION_PARKED_LATERAL_MM and dist < 160.0:
                return False
            other_hw, other_state, other_busy = busy_by_fid.get(fid_j, (999, STATE_IDLE, False))
            if other_busy and dist < COLLISION_BOTH_CARRY_RESUME_MM:
                along_fwd = dx * ux + dy * uy
                if along_fwd > 0.0 and my_prio < self._state_priority(other_state, other_hw):
                    if require_other_stopped and yield_by_fid is not None:
                        other_stopped = bool(yield_by_fid.get(fid_j, False)) or (
                            cmd_by_fid is not None and abs(float(cmd_by_fid.get(fid_j, 0.0))) < 5.0
                        )
                        if not other_stopped:
                            continue
                    has_higher_blocker = True
        return has_higher_blocker

    def _has_parked_blocker(self, fid_id, pose, linear_mm_s, pose_by_fid, busy_by_fid, ctrl=None):
        if pose is None or abs(linear_mm_s) < 2.0:
            return False
        x_i, y_i, th_i = pose
        ux = math.cos(th_i) if linear_mm_s > 0.0 else -math.cos(th_i)
        uy = -math.sin(th_i) if linear_mm_s > 0.0 else math.sin(th_i)
        tx_u = ty_u = None
        if linear_mm_s > 0.0 and ctrl is not None and ctrl._last_target is not None:
            tdx = ctrl._last_target[0] - x_i
            tdy = ctrl._last_target[1] - y_i
            td = math.hypot(tdx, tdy)
            if td > 1e-3:
                tx_u, ty_u = tdx / td, tdy / td
        for fid_j, pose_j in pose_by_fid.items():
            if fid_j == fid_id or pose_j is None:
                continue
            _, _, other_busy = busy_by_fid.get(fid_j, (999, STATE_IDLE, False))
            if other_busy:
                continue
            dx = pose_j[0] - x_i
            dy = pose_j[1] - y_i
            dist = math.hypot(dx, dy)
            along = dx * ux + dy * uy
            lateral = abs(-dx * uy + dy * ux)
            if along > 0.0 and lateral < COLLISION_PARKED_LATERAL_MM and dist < COLLISION_PARKED_STOP_MM:
                if tx_u is not None and dist >= 155.0:
                    along_t = dx * tx_u + dy * ty_u
                    lat_t = abs(-dx * ty_u + dy * tx_u)
                    if along_t <= 0.0 or lat_t >= COLLISION_PARKED_LATERAL_MM:
                        continue
                return True
        return False

    def _apply_yield_or_deadlock(self, ctrl, hw_id, fid_id, pose, linear_mm_s, now, dt_tick, pose_by_fid, busy_by_fid, stabilizer_arg, other_pallet_blocked=False, yield_by_fid=None, cmd_by_fid=None):
        if ctrl._deadlock_backoff_until is not None:
            if now < ctrl._deadlock_backoff_until and self._can_deadlock_backoff(
                ctrl, hw_id, fid_id, pose, pose_by_fid, busy_by_fid,
                yield_by_fid=yield_by_fid, cmd_by_fid=cmd_by_fid, require_other_stopped=False,
            ):
                ctrl._yield_collision = True
                self._freeze_controller_clocks(ctrl, dt_tick)
                ctrl.reset_tracking()
                ctrl.last_wheel_velocities = (0.0, 0.0)
                ctrl.last_velocity_cmd = (-DEADLOCK_BACKOFF_SPEED_MM_S, 0.0)
                if not self._dispatch_command(
                    hw_id, -DEADLOCK_BACKOFF_SPEED_MM_S, 0.0, constants.PALLET_ACTION_DONT_SEND,
                    stabilizer=stabilizer_arg, vel_scale=ctrl._vel_scale
                ):
                    raise RuntimeError(f"Deadlock backoff rejected for R{hw_id}")
                return True
            ctrl._deadlock_backoff_until = None

        if self._should_yield_collision(ctrl, hw_id, fid_id, pose, linear_mm_s, pose_by_fid, busy_by_fid):
            if not ctrl._yield_collision:
                print(f"[Controller] R{hw_id} YIELDING (collision guard)")
            if ctrl._yield_since is None:
                ctrl._yield_since = now
            ctrl._yield_collision = True
            if (
                now - ctrl._yield_since >= DEADLOCK_YIELD_TRIGGER_S
                and self._can_deadlock_backoff(
                    ctrl, hw_id, fid_id, pose, pose_by_fid, busy_by_fid,
                    yield_by_fid=yield_by_fid, cmd_by_fid=cmd_by_fid, require_other_stopped=True,
                )
            ):
                ctrl._deadlock_backoff_count += 1
                if ctrl.state == STATE_DRIVING_TO_PALLET and ctrl._deadlock_backoff_count >= 2:
                    print(f"[Controller] R{hw_id} bị xe đứng kẹt chặn sau khi lùi -> lập lại đường vòng qua")
                    ctrl._replan_blocked = True
                    ctrl._deadlock_backoff_count = 0
                    ctrl.state = STATE_FAILED
                    self._freeze_controller_clocks(ctrl, dt_tick)
                    ctrl.reset_tracking()
                    ctrl.last_wheel_velocities = (0.0, 0.0)
                    ctrl.last_velocity_cmd = (0.0, 0.0)
                    if not self._network.stop_robot(hw_id):
                        raise RuntimeError(f"Stuck-blocker stop rejected for R{hw_id}")
                    return True
                print(f"[Controller] R{hw_id} DEADLOCK -> lùi nhường hành lang")
                ctrl._deadlock_backoff_until = now + DEADLOCK_BACKOFF_DURATION_S
                ctrl._yield_since = None
                self._freeze_controller_clocks(ctrl, dt_tick)
                ctrl.reset_tracking()
                ctrl.last_wheel_velocities = (0.0, 0.0)
                ctrl.last_velocity_cmd = (-DEADLOCK_BACKOFF_SPEED_MM_S, 0.0)
                if not self._dispatch_command(
                    hw_id, -DEADLOCK_BACKOFF_SPEED_MM_S, 0.0, constants.PALLET_ACTION_DONT_SEND,
                    stabilizer=stabilizer_arg, vel_scale=ctrl._vel_scale
                ):
                    raise RuntimeError(f"Deadlock backoff rejected for R{hw_id}")
                return True
            if (
                ctrl.state == STATE_DRIVING_TO_PALLET
                and (now - ctrl._yield_since) >= 1.8
                and self._has_parked_blocker(fid_id, pose, linear_mm_s, pose_by_fid, busy_by_fid, ctrl=ctrl)
            ):
                print(f"[Controller] R{hw_id} bị xe đỗ chặn -> lập lại đường vòng qua")
                ctrl._replan_blocked = True
                ctrl.state = STATE_FAILED
                self._freeze_controller_clocks(ctrl, dt_tick)
                ctrl.reset_tracking()
                ctrl.last_wheel_velocities = (0.0, 0.0)
                ctrl.last_velocity_cmd = (0.0, 0.0)
                if not self._network.stop_robot(hw_id):
                    raise RuntimeError(f"Parked-blocker stop rejected for R{hw_id}")
                return True
            if (
                ctrl.state == STATE_DRIVING_TO_PALLET
                and (now - ctrl._yield_since) >= 4.0
                and self._can_deadlock_backoff(
                    ctrl, hw_id, fid_id, pose, pose_by_fid, busy_by_fid,
                    yield_by_fid=yield_by_fid, cmd_by_fid=cmd_by_fid, require_other_stopped=True,
                )
            ):
                print(f"[Controller] R{hw_id} bị xe đứng kẹt chặn quá lâu -> lập lại đường vòng qua")
                ctrl._replan_blocked = True
                ctrl._deadlock_backoff_count = 0
                ctrl.state = STATE_FAILED
                self._freeze_controller_clocks(ctrl, dt_tick)
                ctrl.reset_tracking()
                ctrl.last_wheel_velocities = (0.0, 0.0)
                ctrl.last_velocity_cmd = (0.0, 0.0)
                if not self._network.stop_robot(hw_id):
                    raise RuntimeError(f"Stuck-blocker stop rejected for R{hw_id}")
                return True
            self._freeze_controller_clocks(ctrl, dt_tick)
            ctrl.reset_tracking()
            ctrl.last_wheel_velocities = (0.0, 0.0)
            ctrl.last_velocity_cmd = (0.0, 0.0)
            if not self._network.stop_robot(hw_id):
                raise RuntimeError(f"Collision-yield stop rejected for R{hw_id}")
            return True

        if not other_pallet_blocked:
            ctrl._yield_since = None
            ctrl._deadlock_backoff_count = 0
            if ctrl._yield_collision:
                print(f"[Controller] R{hw_id} RESUMED (path clear)")
                ctrl._yield_collision = False
        return False

    def _can_pallet_backoff(self, fid_id, pose, pose_by_fid):
        if pose is None:
            return False
        x_i, y_i, th_i = pose
        bx = -math.cos(th_i)
        by = math.sin(th_i)
        w_mm = getattr(constants, 'CV_SANDBOX_WIDTH', 2000.0)
        h_mm = getattr(constants, 'CV_SANDBOX_HEIGHT', 1500.0)
        if (
            (x_i <= GOAL_RETREAT_MIN_WALL_MM and bx < -0.2)
            or (x_i >= w_mm - GOAL_RETREAT_MIN_WALL_MM and bx > 0.2)
            or (y_i <= GOAL_RETREAT_MIN_WALL_MM and by < -0.2)
            or (y_i >= h_mm - GOAL_RETREAT_MIN_WALL_MM and by > 0.2)
        ):
            return False
        for fid_j, pose_j in pose_by_fid.items():
            if fid_j == fid_id or pose_j is None:
                continue
            dx = pose_j[0] - x_i
            dy = pose_j[1] - y_i
            dist = math.hypot(dx, dy)
            along_back = dx * bx + dy * by
            lat_back = abs(-dx * by + dy * bx)
            if along_back > 0.0 and lat_back < COLLISION_PARKED_LATERAL_MM and dist < 160.0:
                return False
        return True

    def _is_blocked_by_other_pallet(self, ctrl, pose, linear_mm_s, other_pallets):
        if (
            pose is None
            or linear_mm_s <= 2.0
            or not other_pallets
            or ctrl.state not in (STATE_DRIVING_TO_PALLET, STATE_DRIVING_TO_GOAL)
        ):
            return False
        x_i, y_i, th_i = pose
        ux = math.cos(th_i)
        uy = -math.sin(th_i)
        tx_u = ty_u = None
        if ctrl._last_target is not None:
            tdx = ctrl._last_target[0] - x_i
            tdy = ctrl._last_target[1] - y_i
            td = math.hypot(tdx, tdy)
            if td > 1e-3:
                tx_u, ty_u = tdx / td, tdy / td
        for op in other_pallets:
            dx = op[0] - x_i
            dy = op[1] - y_i
            dist = math.hypot(dx, dy)
            if dist >= 155.0:
                continue
            along = dx * ux + dy * uy
            lateral = abs(-dx * uy + dy * ux)
            if along > 0.0 and lateral < 85.0:
                if tx_u is not None:
                    along_t = dx * tx_u + dy * ty_u
                    lat_t = abs(-dx * ty_u + dy * tx_u)
                    if along_t <= 0.0 or lat_t >= 85.0:
                        continue
                return True
        return False

    def _predict_collision_speed_scale(self, ctrl, hw_id, fid_id, pose, linear_mm_s, pose_by_fid, busy_by_fid, cmd_by_fid):
        if pose is None or linear_mm_s <= 5.0 or ctrl.state not in (STATE_DRIVING_TO_PALLET, STATE_DRIVING_TO_GOAL):
            return 1.0
        x_i, y_i, th_i = pose
        ux_i, uy_i = math.cos(th_i), -math.sin(th_i)
        my_prio = self._state_priority(ctrl.state, hw_id)
        v_i = max(float(linear_mm_s), 35.0)
        for fid_j, pose_j in pose_by_fid.items():
            if fid_j == fid_id or pose_j is None:
                continue
            other_hw, other_state, other_busy = busy_by_fid.get(fid_j, (999, STATE_IDLE, False))
            if not other_busy:
                continue
            if my_prio >= self._state_priority(other_state, other_hw):
                continue
            dist_now = math.hypot(pose_j[0] - x_i, pose_j[1] - y_i)
            _, pair_stop_dist = self._pair_collision_thresholds(ctrl, ctrl.state, other_state)
            if dist_now < pair_stop_dist or dist_now >= 460.0:
                continue
            x_j, y_j, th_j = pose_j
            ux_j, uy_j = math.cos(th_j), -math.sin(th_j)
            v_j = max(float(cmd_by_fid.get(fid_j, 0.0)), 35.0)
            for dt_pred in (0.6, 1.2, 1.8, 2.4):
                px_i = x_i + ux_i * v_i * dt_pred
                py_i = y_i + uy_i * v_i * dt_pred
                px_j = x_j + ux_j * v_j * dt_pred
                py_j = y_j + uy_j * v_j * dt_pred
                if math.hypot(px_j - px_i, py_j - py_i) < 250.0:
                    return 0.50
        return 1.0

    def run_one_tick(self, cv_system, live_pallet_poses=None, other_pallet_poses=None):
        try:
            if not self._loaded:
                return

            now = time.monotonic()
            prev_activity = self._last_activity
            self._last_activity = now
            self._network.check_health()

            if self._paused:
                dt_pause = 0.0 if prev_activity is None else max(0.0, now - prev_activity)
                for idx, ctrl in self._controllers.items():
                    hw_id = self._hw_id_map[idx]
                    if ctrl.is_done or hw_id in self._manual_hw_ids:
                        continue
                    self._freeze_controller_clocks(ctrl, dt_pause)
                    ctrl._last_tick_time = now
                    ctrl.reset_tracking()
                    ctrl.last_wheel_velocities = (0.0, 0.0)
                    ctrl.last_velocity_cmd = (0.0, 0.0)
                    if not self._network.stop_robot(hw_id):
                        raise RuntimeError(f"Pause stop rejected for R{hw_id}")
                return

            fid_ids = [constants.ROBOT_FIDUCIALS[constants.ROBOT_HARDWARE_NUMBERS.index(hw)] for hw in self._hw_id_map.values()]
            cv_system.assert_fresh(fid_ids)
            captured_at = cv_system.last_captured_at() if hasattr(cv_system, 'last_captured_at') else None
            vision_lat = max(0.0, now - captured_at) if captured_at is not None else getattr(constants, 'CONTROLS_DEFAULT_LATENCY_S', 0.04)
            robot_poses_mm, robot_fid_ids = cv_system.cv_GetRobotPositionsMM()

            pose_by_fid = {fid: p for fid, p in zip(robot_fid_ids, robot_poses_mm)}
            busy_by_fid = {}
            cmd_by_fid = {}
            yield_by_fid = {}
            for idx, ctrl in self._controllers.items():
                hw_id = self._hw_id_map[idx]
                try:
                    fid_id = constants.ROBOT_FIDUCIALS[constants.ROBOT_HARDWARE_NUMBERS.index(hw_id)]
                    busy_by_fid[fid_id] = (hw_id, ctrl.state, (not ctrl.is_done) and (hw_id not in self._manual_hw_ids))
                    cmd_by_fid[fid_id] = ctrl.last_velocity_cmd[0]
                    yield_by_fid[fid_id] = bool(ctrl._yield_collision)
                except (ValueError, IndexError):
                    pass

            max_missed = getattr(constants, 'CV_MARKER_MAX_MISSED_FRAMES', 2)
            max_marker_age = getattr(constants, 'CV_MARKER_STALE_PAUSE_S', 0.18)

            for idx, ctrl in self._controllers.items():
                hw_id = self._hw_id_map[idx]
                if hw_id in self._manual_hw_ids:
                    continue
                if ctrl.is_done:
                    ctrl._yield_collision = False
                    if not self._network.stop_robot(hw_id):
                        raise RuntimeError('Completed robot heartbeat rejected')
                    continue

                try:
                    fid_id = constants.ROBOT_FIDUCIALS[
                        constants.ROBOT_HARDWARE_NUMBERS.index(hw_id)
                    ]
                except (ValueError, IndexError) as err:
                    raise RuntimeError(f"Missing fiducial mapping for R{hw_id}: {err}")

                marker_fresh = (
                    cv_system.is_marker_fresh(fid_id, max_missed_frames=max_missed, max_age_s=max_marker_age, now=now)
                    if hasattr(cv_system, 'is_marker_fresh') else True
                )
                missed_frames = (
                    cv_system.marker_missed_frames(fid_id)
                    if hasattr(cv_system, 'marker_missed_frames') else 0
                )
                pose = _find_pose_by_fid(robot_poses_mm, robot_fid_ids, fid_id)

                if not marker_fresh:
                    if ctrl.state in LIFT_STANDSTILL_STATES and (pose is not None or ctrl._last_known_pose is not None):
                        # Standstill lift/lower: pallet may briefly occlude marker — do NOT freeze _lift_time!
                        pose = pose if pose is not None else ctrl._last_known_pose
                    else:
                        dt = 0.0 if ctrl._last_tick_time is None else max(0.0, now - ctrl._last_tick_time)
                        ctrl._last_tick_time = now
                        self._freeze_controller_clocks(ctrl, dt)
                        ctrl.pause_for_marker_loss()
                        ctrl.last_wheel_velocities = (0.0, 0.0)
                        ctrl.last_velocity_cmd = (0.0, 0.0)
                        if not self._network.stop_robot(hw_id):
                            raise RuntimeError(f"Marker-loss stop rejected for R{hw_id}")
                        if not ctrl._paused_marker:
                            print(f"[Controller] R{hw_id} PAUSED (marker {fid_id} lost)")
                            ctrl._paused_marker = True
                        continue

                if ctrl._paused_marker:
                    print(f"[Controller] R{hw_id} RESUMED (marker {fid_id} re-acquired)")
                    ctrl._paused_marker = False
                dt_tick = 0.0 if ctrl._last_tick_time is None else max(0.0, now - ctrl._last_tick_time)
                ctrl._last_tick_time = now

                if pose is None:
                    raise RuntimeError(f"Missing robot pose: {hw_id}")

                if hasattr(self._network, 'get_imu'):
                    _, imu_gz = self._network.get_imu(hw_id)
                    cam_gz_deg_s = None
                    if ctrl._prev_cam_imu is None:
                        ctrl._prev_cam_imu = (now, pose[2])
                    else:
                        dt_cam = now - ctrl._prev_cam_imu[0]
                        if dt_cam >= 0.15:
                            cam_gz_deg_s = math.degrees(_normalize_angle(pose[2] - ctrl._prev_cam_imu[1])) / dt_cam
                            ctrl._prev_cam_imu = (now, pose[2])
                    if imu_gz is not None and cam_gz_deg_s is not None:
                        if abs(cam_gz_deg_s) < 6.0 and abs(imu_gz - cam_gz_deg_s) > 18.0:
                            ctrl._imu_bad_count += 1
                            if ctrl._imu_bad_count >= 5 and not ctrl._imu_stabilizer_disabled:
                                ctrl._imu_stabilizer_disabled = True
                                print(
                                    f"[Controller][WARN] R{hw_id} IMU gyro lệch nghiêm trọng "
                                    f"(imu_gz={imu_gz:.1f}deg/s vs cam={cam_gz_deg_s:.1f}deg/s) -> tắt stabilizer=0!"
                                )
                        elif abs(imu_gz - cam_gz_deg_s) < 8.0:
                            ctrl._imu_bad_count = max(0, ctrl._imu_bad_count - 1)

                stabilizer_arg = False if ctrl._imu_stabilizer_disabled else None

                if missed_frames >= 1 and ctrl.state in (STATE_DRIVING_TO_PALLET, STATE_DRIVING_TO_GOAL):
                    prev_v, prev_w = ctrl.last_velocity_cmd
                    if prev_v > 1.0:
                        v_coast = max(MARKER_COAST_MIN_SPEED_MM_S, prev_v * 0.88)
                        w_coast = prev_w * 0.70
                        ctrl._last_boost_t = now
                        ctrl._last_smooth_t = now
                        ctrl._smooth_v = v_coast
                        ctrl._smooth_w_rad = math.radians(w_coast)
                        if self._apply_yield_or_deadlock(
                            ctrl, hw_id, fid_id, pose, v_coast, now, dt_tick, pose_by_fid, busy_by_fid, stabilizer_arg,
                            yield_by_fid=yield_by_fid, cmd_by_fid=cmd_by_fid,
                        ):
                            continue
                        ctrl.last_velocity_cmd = (float(v_coast), float(w_coast))
                        if not self._dispatch_command(
                            hw_id, v_coast, w_coast, constants.PALLET_ACTION_DONT_SEND, stabilizer=stabilizer_arg, vel_scale=ctrl._vel_scale
                        ):
                            raise RuntimeError(f"Coast command rejected for R{hw_id}")
                        continue

                net_rtt = self._network.get_rtt(hw_id) if hasattr(self._network, 'get_rtt') else 0.04
                total_latency_s = vision_lat + 0.5 * net_rtt
                live_pallet = live_pallet_poses.get(hw_id) if live_pallet_poses else None

                result = ctrl.tick(pose, now, latency_s=total_latency_s, live_pallet_pose=live_pallet)
                self._hw_vel_scale[hw_id] = ctrl._vel_scale
                if result is None:
                    continue

                linear_mm_s, angular_deg_s, pallet_action = result
                if ctrl._pallet_backoff_until is not None:
                    if now < ctrl._pallet_backoff_until and self._can_pallet_backoff(fid_id, pose, pose_by_fid):
                        ctrl._yield_collision = True
                        self._freeze_controller_clocks(ctrl, dt_tick)
                        ctrl.reset_tracking()
                        ctrl.last_wheel_velocities = (0.0, 0.0)
                        ctrl.last_velocity_cmd = (-DEADLOCK_BACKOFF_SPEED_MM_S, 0.0)
                        if not self._dispatch_command(
                            hw_id, -DEADLOCK_BACKOFF_SPEED_MM_S, 0.0, constants.PALLET_ACTION_DONT_SEND,
                            stabilizer=stabilizer_arg, vel_scale=ctrl._vel_scale
                        ):
                            raise RuntimeError(f"Pallet-block backoff rejected for R{hw_id}")
                        continue
                    ctrl._pallet_backoff_until = None
                    print(f"[Controller] R{hw_id} lùi thoát vùng chặn pallet -> lập lại đường vòng qua")
                    ctrl._replan_blocked = True
                    ctrl.state = STATE_FAILED
                    self._freeze_controller_clocks(ctrl, dt_tick)
                    ctrl.reset_tracking()
                    ctrl.last_wheel_velocities = (0.0, 0.0)
                    ctrl.last_velocity_cmd = (0.0, 0.0)
                    if not self._network.stop_robot(hw_id):
                        raise RuntimeError(f"Other-pallet stop rejected for R{hw_id}")
                    continue

                other_pallets = other_pallet_poses.get(hw_id) if other_pallet_poses else None
                other_pallet_blocked = (
                    pallet_action == constants.PALLET_ACTION_DONT_SEND
                    and self._is_blocked_by_other_pallet(ctrl, pose, linear_mm_s, other_pallets)
                )
                if pallet_action == constants.PALLET_ACTION_DONT_SEND and self._apply_yield_or_deadlock(
                    ctrl, hw_id, fid_id, pose, linear_mm_s, now, dt_tick, pose_by_fid, busy_by_fid, stabilizer_arg,
                    other_pallet_blocked=other_pallet_blocked,
                    yield_by_fid=yield_by_fid, cmd_by_fid=cmd_by_fid,
                ):
                    continue
                if other_pallet_blocked:
                    if not ctrl._yield_collision:
                        print(f"[Controller] R{hw_id} DỪNG (tránh pallet khác chắn trước mặt)")
                    if ctrl._yield_since is None:
                        ctrl._yield_since = now
                    ctrl._yield_collision = True
                    self._freeze_controller_clocks(ctrl, dt_tick)
                    ctrl.reset_tracking()
                    ctrl.last_wheel_velocities = (0.0, 0.0)
                    ctrl.last_velocity_cmd = (0.0, 0.0)
                    if ctrl.state == STATE_DRIVING_TO_PALLET and (now - ctrl._yield_since) >= 1.8:
                        if self._can_pallet_backoff(fid_id, pose, pose_by_fid):
                            print(f"[Controller] R{hw_id} bị pallet khác chặn -> lùi 0.9s trước khi lập lại đường")
                            ctrl._pallet_backoff_until = now + 0.9
                            ctrl._yield_since = None
                            ctrl.last_velocity_cmd = (-DEADLOCK_BACKOFF_SPEED_MM_S, 0.0)
                            if not self._dispatch_command(
                                hw_id, -DEADLOCK_BACKOFF_SPEED_MM_S, 0.0, constants.PALLET_ACTION_DONT_SEND,
                                stabilizer=stabilizer_arg, vel_scale=ctrl._vel_scale
                            ):
                                raise RuntimeError(f"Pallet-block backoff rejected for R{hw_id}")
                            continue
                        print(f"[Controller] R{hw_id} bị pallet khác chặn -> lập lại đường vòng qua")
                        ctrl._replan_blocked = True
                        ctrl.state = STATE_FAILED
                    if not self._network.stop_robot(hw_id):
                        raise RuntimeError(f"Other-pallet stop rejected for R{hw_id}")
                    continue

                if pallet_action == constants.PALLET_ACTION_DONT_SEND and linear_mm_s > 28.0:
                    pred_scale = self._predict_collision_speed_scale(
                        ctrl, hw_id, fid_id, pose, linear_mm_s, pose_by_fid, busy_by_fid, cmd_by_fid
                    )
                    if pred_scale < 1.0:
                        linear_mm_s = max(26.0, linear_mm_s * pred_scale)
                        ctrl.last_velocity_cmd = (float(linear_mm_s), float(angular_deg_s))

                use_legacy_retreat = (
                    ctrl.state == STATE_RETREATING_GOAL
                    and linear_mm_s < -1.0
                    and pallet_action == constants.PALLET_ACTION_DONT_SEND
                )
                if not self._dispatch_command(
                    hw_id,
                    linear_mm_s,
                    angular_deg_s,
                    pallet_action,
                    use_legacy_pwm=use_legacy_retreat,
                    stabilizer=stabilizer_arg,
                    vel_scale=ctrl._vel_scale,
                ):
                    raise RuntimeError(f"Command rejected for R{hw_id}")

                if constants.CONTROLS_DEBUG:
                    wp = ctrl.current_waypoint
                    print(f"[Controller] R{hw_id} state={ctrl.state} "
                          f"wp={ctrl.wp_idx}/{len(ctrl.waypoints)} "
                          f"pose=({pose[0]:.0f},{pose[1]:.0f},{math.degrees(pose[2]):.1f}deg) "
                          f"target=({wp[0]:.0f},{wp[1]:.0f}) "
                          f"VW=({linear_mm_s:.0f},{angular_deg_s:.0f}) lat={ctrl.last_latency_ms:.0f}ms action={pallet_action}")
        except Exception as e:
            print(f"[ControllerMain][ERROR] Lỗi trong run_one_tick: {e}\n{traceback.format_exc()}")
            raise

    def get_wheel_speeds(self):
        speeds = {}
        try:
            for idx, ctrl in self._controllers.items():
                hw_id = self._hw_id_map.get(idx)
                if hw_id is not None:
                    try:
                        fid_id = constants.ROBOT_FIDUCIALS[
                            constants.ROBOT_HARDWARE_NUMBERS.index(hw_id)
                        ]
                        speeds[fid_id] = getattr(ctrl, 'last_wheel_velocities', (0.0, 0.0))
                    except (ValueError, IndexError):
                        pass
        except Exception as e:
            print(f"[ControllerMain][ERROR] Lỗi get_wheel_speeds: {e}")
        return speeds

    def all_done(self):
        try:
            return self._loaded and all(ctrl.is_done for ctrl in self._controllers.values())
        except Exception as e:
            print(f"[ControllerMain][ERROR] Lỗi all_done: {e}\n{traceback.format_exc()}")
            return False

    def get_status(self):
        status = {}
        try:
            for idx, ctrl in self._controllers.items():
                if ctrl._yield_collision and not ctrl._prev_yield_logged:
                    ctrl._yield_count += 1
                ctrl._prev_yield_logged = bool(ctrl._yield_collision)
                status[idx] = {
                    "hw_id":    self._hw_id_map[idx],
                    "state":    ctrl.state,
                    "wp_idx":   ctrl.wp_idx,
                    "total_wp": len(ctrl.waypoints),
                    "done":     ctrl.is_done,
                    "latency_ms": ctrl.last_latency_ms,
                    "cross_track_mm": ctrl.last_cross_track_mm,
                    "dock_attempts": ctrl._dock_attempts,
                    "deadlock_backoffs": ctrl._deadlock_backoff_count,
                    "yield_count": ctrl._yield_count,
                    "paused_marker": ctrl._paused_marker,
                    "yield_collision": ctrl._yield_collision,
                    "cmd_vw":   ctrl.last_velocity_cmd,
                }
        except Exception as e:
            print(f"[ControllerMain][ERROR] Lỗi get_status: {e}\n{traceback.format_exc()}")
        return status

    def emergency_stop(self):
        try:
            print("[Controller] !!! EMERGENCY STOP !!!")
            self._network.stop_all(blocking=True)
            for ctrl in self._controllers.values():
                ctrl.state = STATE_DONE
        except Exception as e:
            print(f"[ControllerMain][ERROR] Lỗi emergency_stop: {e}\n{traceback.format_exc()}")


def _normalize_angle(angle):
    try:
        while angle > math.pi:
            angle -= 2 * math.pi
        while angle < -math.pi:
            angle += 2 * math.pi
        return angle
    except Exception as e:
        print(f"[_normalize_angle][ERROR]: {e}")
        return 0.0


def _interpolate_angle(start, end, amount):
    return _normalize_angle(start + _normalize_angle(end - start) * amount)


def _clamp(value, lo, hi):
    try:
        return max(lo, min(hi, value))
    except Exception as e:
        print(f"[_clamp][ERROR]: {e}")
        return lo


def _build_stage_curve(waypoints, stage_start_idx, stage_end_idx, samples_per_seg=12):
    v_straight = getattr(constants, 'CONTROLS_MAX_STRAIGHT_SPEED_MM_S', 75.0)
    if stage_start_idx >= stage_end_idx:
        wp = waypoints[stage_start_idx]
        return [(wp[0], wp[1], wp[2], stage_start_idx, 0.0, v_straight)]

    pts = []
    for seg in range(stage_start_idx, stage_end_idx):
        t0 = waypoints[seg][3]
        t1 = waypoints[seg + 1][3]
        for k in range(samples_per_seg):
            t = t0 + (k / float(samples_per_seg)) * (t1 - t0)
            ref = trajectory_reference(waypoints, t, seg, seg + 1)[1]
            pts.append((ref[0], ref[1], ref[2], seg))
    end_wp = waypoints[stage_end_idx]
    pts.append((end_wp[0], end_wp[1], end_wp[2], stage_end_idx))

    n = len(pts)
    s_list = [0.0] * n
    for i in range(1, n):
        s_list[i] = s_list[i - 1] + math.hypot(pts[i][0] - pts[i - 1][0], pts[i][1] - pts[i - 1][1])

    a_lat = getattr(constants, 'CONTROLS_PROFILE_LAT_ACCEL_MM_S2', 50.0)
    decel = getattr(constants, 'CONTROLS_PROFILE_DECEL_MM_S2', 75.0)
    v_min = getattr(constants, 'CONTROLS_MIN_MOVING_SPEED_MM_S', 28.0)
    v_prof = [v_straight] * n
    for i in range(1, n - 1):
        ds = max(s_list[i + 1] - s_list[i - 1], 1e-3)
        dth = abs(_normalize_angle(pts[i + 1][2] - pts[i - 1][2]))
        kappa = dth / ds
        if kappa > 1e-4:
            v_prof[i] = min(v_straight, max(v_min, math.sqrt(a_lat / kappa)))
    v_prof[-1] = min(v_prof[-1], getattr(constants, 'CONTROLS_MAX_LINEAR_SPEED_MM_S', 48.0))

    # Backward pass: brake early before curves and dock points
    for i in range(n - 2, -1, -1):
        ds = max(s_list[i + 1] - s_list[i], 0.0)
        v_prof[i] = min(v_prof[i], math.sqrt(v_prof[i + 1] ** 2 + 2.0 * decel * ds))

    return [(pts[i][0], pts[i][1], pts[i][2], pts[i][3], s_list[i], v_prof[i]) for i in range(n)]


def trajectory_reference(waypoints, elapsed, stage_start_idx=0, stage_end_idx=None):
    if stage_end_idx is None:
        stage_end_idx = len(waypoints) - 1
    is_curve_segment = False
    stage_end_time = waypoints[stage_end_idx][3]
    curr_elapsed   = min(elapsed, stage_end_time)
    rotation_rate = 0.0

    if len(waypoints) <= 1:
        index = 0
        target = waypoints[0]
        dxdt = dydt = ddxdt = ddydt = 0.0
    else:
        max_cand = max(stage_start_idx, stage_end_idx - 1)
        index = max_cand
        for candidate in range(stage_start_idx, stage_end_idx):
            if curr_elapsed < waypoints[candidate + 1][3]:
                index = candidate
                break

        first    = waypoints[index]
        second   = waypoints[index + 1]
        duration = max(second[3] - first[3], 1e-3)
        u        = _clamp((curr_elapsed - first[3]) / duration, 0.0, 1.0)
        dx       = second[0] - first[0]
        dy       = second[1] - first[1]
        same_heading  = abs(_normalize_angle(second[2] - first[2])) < 1e-3
        same_position = math.hypot(dx, dy) < 1e-3
        is_curve_segment = not same_heading and not same_position

        if same_heading:
            target = [first[0] + u * dx, first[1] + u * dy, first[2], second[3], second[4]]
            dxdt = dx / duration
            dydt = dy / duration
            ddxdt = ddydt = 0.0
        elif same_position:
            target = [first[0], first[1],
                      first[2] + (second[2] - first[2]) * u,
                      second[3], second[4]]
            dxdt = dydt = ddxdt = ddydt = 0.0
            rotation_rate = (second[2] - first[2]) / duration
        else:
            seg_length    = math.hypot(dx, dy)
            tangent_scale = constants.tangent_curviness * seg_length
            m0 = (math.cos(first[2]) * tangent_scale,
                  -math.sin(first[2]) * tangent_scale)
            m1 = (math.cos(second[2]) * tangent_scale,
                  -math.sin(second[2]) * tangent_scale)
            h00 = 2 * u**3 - 3 * u**2 + 1
            h10 = u**3 - 2 * u**2 + u
            h01 = -2 * u**3 + 3 * u**2
            h11 = u**3 - u**2
            target = [
                h00 * first[0] + h10 * m0[0] + h01 * second[0] + h11 * m1[0],
                h00 * first[1] + h10 * m0[1] + h01 * second[1] + h11 * m1[1],
                0.0, second[3], second[4],
            ]
            dh00 = 6 * u**2 - 6 * u
            dh10 = 3 * u**2 - 4 * u + 1
            dh01 = -dh00
            dh11 = 3 * u**2 - 2 * u
            dxdt = (dh00 * first[0] + dh10 * m0[0] + dh01 * second[0] + dh11 * m1[0]) / duration
            dydt = (dh00 * first[1] + dh10 * m0[1] + dh01 * second[1] + dh11 * m1[1]) / duration
            ddh00 = 12 * u - 6
            ddh10 = 6 * u - 4
            ddh01 = -ddh00
            ddh11 = 6 * u - 2
            ddxdt = (ddh00 * first[0] + ddh10 * m0[0]
                     + ddh01 * second[0] + ddh11 * m1[0]) / (duration * duration)
            ddydt = (ddh00 * first[1] + ddh10 * m0[1]
                     + ddh01 * second[1] + ddh11 * m1[1]) / (duration * duration)
            target[2] = math.atan2(-dydt, dxdt)

    if len(waypoints) > 1 and (elapsed < first[3] or elapsed >= second[3]):
        endpoint = first if elapsed < first[3] else second
        target = list(endpoint)
        dxdt = dydt = ddxdt = ddydt = rotation_rate = 0.0

    return index, target, dxdt, dydt, ddxdt, ddydt, rotation_rate, is_curve_segment


def _velocity_to_legacy_pwms(linear_mm_s, angular_rad_s):
    """Fallback PWM conversion only when paired with a legacy network mock lacking send_velocity."""
    half_base = constants.CONTROLS_WHEEL_BASE_MM / 2.0
    v_left = linear_mm_s - half_base * angular_rad_s
    v_right = linear_mm_s + half_base * angular_rad_s
    scale = min(1.0, constants.CONTROLS_CALIBRATED_SPEED_MM_S / max(abs(v_left), abs(v_right), 1e-9))
    v_left *= scale
    v_right *= scale

    def map_wheel(vel, sign):
        if abs(vel) < 2.0:
            return PWM_NEUTRAL
        frac = min(abs(vel) / max(constants.CONTROLS_CALIBRATED_SPEED_MM_S, 1.0), 1.0)
        delta = constants.CONTROLS_PWM_START_OFFSET + frac * (PWM_MAX_DELTA - constants.CONTROLS_PWM_START_OFFSET)
        return int(round(_clamp(PWM_NEUTRAL + math.copysign(delta, vel * sign), PWM_MIN, PWM_MAX)))

    return map_wheel(v_left, constants.CONTROLS_WHEEL_LEFT_SIGN), map_wheel(v_right, constants.CONTROLS_WHEEL_RIGHT_SIGN)


def _find_pose_by_fid(poses, fid_ids, target_fid):
    try:
        for pose, fid in zip(poses, fid_ids):
            if fid == target_fid:
                return pose
    except Exception as e:
        print(f"[_find_pose_by_fid][ERROR]: {e}\n{traceback.format_exc()}")
    return None
