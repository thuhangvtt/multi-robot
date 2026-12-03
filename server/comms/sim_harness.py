import math
import threading
import time

import cv2 as cv
import numpy as np

import constants


class SimulatedNetwork:
    """In-memory mock network for hardware-free --sim testing."""

    def __init__(self, robot_hw_ids=None):
        self._hw_ids = list(robot_hw_ids or constants.ROBOT_HARDWARE_NUMBERS)
        self._lock = threading.Lock()
        self.commands = {
            hw: {"v": 0.0, "w": 0.0, "action": 0, "lifted": False, "yaw": 0.0, "gz": 0.0}
            for hw in self._hw_ids
        }
        self._stats = {
            hw: {
                "sent": 0,
                "failed": 0,
                "dropped": 0,
                "reconnects": 0,
                "rtt_ms": 12.0,
                "reconnecting": False,
                "imu_yaw": 0.0,
                "imu_gz": 0.0,
            }
            for hw in self._hw_ids
        }

    def check_health(self):
        return True

    def get_rtt(self, hw):
        return 0.012

    def send_velocity(self, robot_hw_id, linear_mm_s, angular_deg_s, pallet_action=0, blocking=False):
        with self._lock:
            if robot_hw_id not in self.commands:
                return False
            cmd = self.commands[robot_hw_id]
            cmd["v"] = max(-280.0, min(280.0, float(linear_mm_s)))
            cmd["w"] = max(-180.0, min(180.0, float(angular_deg_s)))
            cmd["action"] = int(pallet_action)
            if pallet_action == 1:
                cmd["lifted"] = True
            elif pallet_action == 2:
                cmd["lifted"] = False
            st = self._stats[robot_hw_id]
            st["sent"] += 1
            cmd["gz"] = cmd["w"]
            st["imu_gz"] = round(cmd["gz"], 1)
            st["imu_yaw"] = round(cmd["yaw"], 2)
        return True

    def send_command(self, robot_hw_id, left_pwm, right_pwm, pallet_action=0, blocking=False):
        v = ((left_pwm - 90) + (right_pwm - 90)) * 3.0
        w = ((right_pwm - 90) - (left_pwm - 90)) * 5.0
        return self.send_velocity(robot_hw_id, v, w, pallet_action=pallet_action, blocking=blocking)

    def stop_robot(self, robot_hw_id, blocking=False):
        return self.send_velocity(robot_hw_id, 0.0, 0.0, pallet_action=0, blocking=blocking)

    def lift_pallet(self, robot_hw_id):
        return self.send_velocity(robot_hw_id, 0.0, 0.0, pallet_action=1)

    def lower_pallet(self, robot_hw_id):
        return self.send_velocity(robot_hw_id, 0.0, 0.0, pallet_action=2)

    def stop_all(self, blocking=True):
        for hw in self._hw_ids:
            self.stop_robot(hw)

    def get_snapshot_cmd(self, hw):
        with self._lock:
            return dict(self.commands.get(hw, {"v": 0.0, "w": 0.0, "action": 0, "lifted": False}))

    def integrate_yaw(self, hw, dyaw_deg):
        with self._lock:
            if hw in self.commands:
                self.commands[hw]["yaw"] += dyaw_deg
                self._stats[hw]["imu_yaw"] = round(self.commands[hw]["yaw"], 2)

    def get_stats(self):
        with self._lock:
            return {hw: dict(s) for hw, s in self._stats.items()}

    def close(self):
        pass


class SimulatedCV:
    """Synthetic overhead camera + warehouse simulator implementing the CV interface."""

    def __init__(self, network: SimulatedNetwork, num_robots=2, tick_sleep=0.03):
        self.network = network
        self.num_robots = max(1, min(3, int(num_robots)))
        self.tick_sleep = float(tick_sleep)
        self.sandbox_width_mm = float(constants.CV_SANDBOX_WIDTH)
        self.sandbox_height_mm = float(constants.CV_SANDBOX_HEIGHT)
        self._frame_id = 0
        self._localized_frame_id = 0
        self._captured_at = time.monotonic()
        self._localized_at = self._captured_at
        self._last_step_t = self._captured_at

        default_robots = [
            (0, [1720.0, 420.0, math.pi]),
            (3, [1720.0, 1080.0, math.pi]),
            (5, [1200.0, 1300.0, math.pi / 2.0]),
        ]
        self._robots = {fid: list(pose) for fid, pose in default_robots[: self.num_robots]}
        self._pallets = {
            2: [920.0, 450.0, math.pi / 2.0],
            6: [920.0, 1020.0, math.pi / 2.0],
            8: [1120.0, 740.0, math.pi / 2.0],
        }
        self._goals = {
            9: [225.0, 450.0, math.pi / 2.0],
            11: [225.0, 1020.0, math.pi / 2.0],
            13: [225.0, 740.0, math.pi / 2.0],
        }
        self._carried_by = {}  # robot_fid -> pallet_fid
        self._base_canvas = None

    @staticmethod
    def _norm_ang(a):
        while a > math.pi:
            a -= 2 * math.pi
        while a < -math.pi:
            a += 2 * math.pi
        return a

    def _mm_to_px(self, pose):
        bx = self.sandbox_width_mm * constants.CV_SANDBOX_IMAGE_BUFFER_PERCENT / 2.0
        by = self.sandbox_height_mm * constants.CV_SANDBOX_IMAGE_BUFFER_PERCENT / 2.0
        if len(pose) == 2:
            return [pose[0] + bx, pose[1] + by]
        return [pose[0] + bx, pose[1] + by, pose[2]]

    def start_camera(self, webcam_id=None):
        print(f"[SIM CV] Virtual camera started ({self.num_robots} robots, {len(self._pallets)} pallets).")

    def stop_camera(self):
        print("[SIM CV] Virtual camera stopped.")

    def cv_InitComputerVision(self):
        print("[SIM CV] Computer Vision Field Ready (Simulated)")

    def cv_runLocalizer(self):
        if self.tick_sleep > 0.0:
            time.sleep(self.tick_sleep)
            now = time.monotonic()
            dt = min(max(now - self._last_step_t, 0.005), 0.08)
        else:
            now = self._last_step_t + 0.05
            dt = 0.05

        self._last_step_t = now
        self._frame_id += 1
        self._captured_at = now
        self._localized_frame_id = self._frame_id
        self._localized_at = now

        for idx, fid in enumerate(sorted(self._robots.keys())):
            hw = constants.ROBOT_HARDWARE_NUMBERS[constants.ROBOT_FIDUCIALS.index(fid)]
            cmd = self.network.get_snapshot_cmd(hw)
            v = cmd["v"]
            w_rad = math.radians(cmd["w"])
            pose = self._robots[fid]
            pose[2] = self._norm_ang(pose[2] + w_rad * dt)
            pose[0] = max(20.0, min(self.sandbox_width_mm - 20.0, pose[0] + v * math.cos(pose[2]) * dt))
            pose[1] = max(20.0, min(self.sandbox_height_mm - 20.0, pose[1] - v * math.sin(pose[2]) * dt))
            self.network.integrate_yaw(hw, cmd["w"] * dt)

            if cmd["lifted"] and fid not in self._carried_by:
                best_p = None
                best_d = 160.0
                for pid, ppose in self._pallets.items():
                    if pid in self._carried_by.values():
                        continue
                    d = math.hypot(ppose[0] - pose[0], ppose[1] - pose[1])
                    if d < best_d:
                        best_d, best_p = d, pid
                if best_p is not None:
                    self._carried_by[fid] = best_p
            elif not cmd["lifted"] and fid in self._carried_by:
                self._carried_by.pop(fid, None)

            if fid in self._carried_by:
                pid = self._carried_by[fid]
                self._pallets[pid] = [
                    pose[0] + 65.0 * math.cos(pose[2]),
                    pose[1] - 65.0 * math.sin(pose[2]),
                    pose[2] - constants.CV_PALLET_APPROACH_ANGLE_OFFSET,
                ]

        return True

    def frame_age(self):
        return 0.0

    def last_captured_at(self):
        return self._localized_at

    def marker_missed_frames(self, fid):
        return 0

    def marker_age(self, fid, now=None):
        return 0.0

    def is_marker_fresh(self, fid, max_missed_frames=2, max_age_s=None, now=None):
        fid = int(fid)
        return fid in self._robots or fid in self._pallets or fid in self._goals

    def assert_fresh(self, fid_ids=()):
        for fid in fid_ids:
            if not self.is_marker_fresh(fid):
                raise RuntimeError(f"Simulated marker {fid} not present")

    def cv_GetMarkerPositionsMM(self):
        out = {}
        for fid, pose in self._robots.items():
            out[fid] = list(pose)
        for pid, pose in self._pallets.items():
            out[pid] = list(pose)
        for gid, pose in self._goals.items():
            out[gid] = list(pose)
        return out

    def cv_GetRobotPositionsMM(self):
        ids = sorted(self._robots.keys())
        return [list(self._robots[fid]) for fid in ids], ids

    def cv_GetRobotPositions(self):
        ids = sorted(self._robots.keys())
        return [self._mm_to_px(self._robots[fid]) for fid in ids], ids

    def cv_GetPalletPositionsMM(self):
        return [list(self._pallets[pid]) for pid in sorted(self._pallets.keys())]

    def cv_GetPalletPositions(self):
        return [self._mm_to_px(self._pallets[pid]) for pid in sorted(self._pallets.keys())]

    def cv_GetGoalPositionsMM(self):
        return [list(self._goals[gid]) for gid in sorted(self._goals.keys())]

    def cv_GetGoalPositions(self):
        return [self._mm_to_px(self._goals[gid]) for gid in sorted(self._goals.keys())]

    def cv_GetCornerPositions(self):
        w, h = self.sandbox_width_mm, self.sandbox_height_mm
        corners = [[0.0, 0.0], [w, 0.0], [w, h], [0.0, h]]
        return [self._mm_to_px(c) + [None] for c in corners]

    def cv_GetSandboxSize(self):
        return self.sandbox_width_mm, self.sandbox_height_mm

    def _render_canvas(self, scale):
        bx = self.sandbox_width_mm * constants.CV_SANDBOX_IMAGE_BUFFER_PERCENT / 2.0
        by = self.sandbox_height_mm * constants.CV_SANDBOX_IMAGE_BUFFER_PERCENT / 2.0
        full_w = int(self.sandbox_width_mm + bx * 2)
        full_h = int(self.sandbox_height_mm + by * 2)
        img_w = max(1, int(full_w * scale))
        img_h = max(1, int(full_h * scale))
        canvas = np.full((img_h, img_w, 3), 236, dtype=np.uint8)

        x0 = int(bx * scale)
        y0 = int(by * scale)
        x1 = int((bx + self.sandbox_width_mm) * scale)
        y1 = int((by + self.sandbox_height_mm) * scale)
        cv.rectangle(canvas, (x0, y0), (x1, y1), (200, 200, 200), 1)
        for gx in range(250, int(self.sandbox_width_mm), 250):
            px = int((gx + bx) * scale)
            cv.line(canvas, (px, y0), (px, y1), (222, 222, 222), 1)
        for gy in range(250, int(self.sandbox_height_mm), 250):
            py = int((gy + by) * scale)
            cv.line(canvas, (x0, py), (x1, py), (222, 222, 222), 1)

        # Draw subtle floor footprints so live camera view shows virtual pallets & robots
        for pid, ppose in self._pallets.items():
            px = int((ppose[0] + bx) * scale)
            py = int((ppose[1] + by) * scale)
            cv.rectangle(canvas, (px - 10, py - 10), (px + 10, py + 10), (60, 60, 60), -1)
        for fid, rpose in self._robots.items():
            rx = int((rpose[0] + bx) * scale)
            ry = int((rpose[1] + by) * scale)
            cv.circle(canvas, (rx, ry), max(6, int(35 * scale)), (80, 95, 115), -1)
        return canvas

    def cv_getDisplayImage(self, scale=None):
        scale = float(constants.CV_VIZ_SCALE if scale is None else scale)
        return self._render_canvas(scale)

    def cv_getLatestSandboxImage(self):
        return self._render_canvas(1.0)
