import math
import threading
import time
import numpy as np

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String

from jaeger_c5_control.gripper import Gripper
from jaeger_c5_control.kinematics import JaegerKinematics
from jaeger_c5_control.trajectory import TrajectoryPlanner


SETTLE_TOL_DEG = 0.15
TELEMETRY_STALE_SEC = 1.0
STREAM_LOOKAHEAD_STEPS = 4
STREAM_MAX_LOOKAHEAD_DEG = 8.0
STREAM_MIN_RPM = 0.05
STREAM_KP_RPM_PER_DEG = 0.25
STREAM_TRACK_ACCEL_MIN = 60.0
STREAM_TRACK_ACCEL_MAX = 110.0
TRACKING_HOLD_DEG = 6.0
TRACKING_ABORT_DEG = 20.0
TRACKING_ABORT_TIME_SEC = 0.40
JUMP_ALERT_DEG = 8.0
JUMP_ALERT_VEL_DEG_S = 150.0


class JaegerRobot(Node):
    """High-level controller object for the Jaeger-C5 manipulator (4-DOF + Gripper)."""

    def __init__(self, node_name: str = 'jaeger_robot'):
        super().__init__(node_name)

        # DH geometry parameters
        self.declare_parameter('l1', 240.75)
        self.declare_parameter('l2', 171.0)
        self.declare_parameter('l3', 171.0)
        self.declare_parameter('l4', 91.0)
        self.declare_parameter('w1', 75.0)
        self.declare_parameter('w2', 21.0)
        self.declare_parameter('w3', -21.0)
        self.declare_parameter('w4', 13.750)
        self.declare_parameter('w_tool', 0.0)
        self.declare_parameter('l_tool_calibration', 70.0)
        self.declare_parameter('offsets_deg', [0.0, 0.0, 0.0, 0.0])
        self.declare_parameter('directions', [1.0, 1.0, 1.0, 1.0])
        self.declare_parameter('limits_min_deg', [-150.0, -60.0, -150.0, -120.0])
        self.declare_parameter('limits_max_deg', [150.0, 135.0, 140.0, 120.0])

        # Percentage-based speed and acceleration limits (1..100%)
        self.declare_parameter('max_speed_rpm', 10.0)
        self.declare_parameter('max_accel_deg_s2', 30.0)
        self.declare_parameter('max_cart_mm_s', 120.0)
        self.declare_parameter('joint_max_rpm', [10.0, 5.0, 10.0, 10.0])
        self.declare_parameter('speed_pct', 50.0)
        self.declare_parameter('accel_pct', 50.0)
        self.declare_parameter('default_tool', 'calibration')
        self.declare_parameter('ik_branch', 'auto')

        limits = list(zip(
            self.get_parameter('limits_min_deg').value,
            self.get_parameter('limits_max_deg').value,
        ))
        l_tool_cal = float(self.get_parameter('l_tool_calibration').value)
        w_tool = float(self.get_parameter('w_tool').value)

        self.max_speed_rpm = float(self.get_parameter('max_speed_rpm').value)
        self.max_accel_deg_s2 = float(self.get_parameter('max_accel_deg_s2').value)
        self.max_cart_mm_s = float(self.get_parameter('max_cart_mm_s').value)
        self.joint_max_rpm = [float(v) for v in self.get_parameter('joint_max_rpm').value[:4]]
        self.speed_pct = max(1.0, min(100.0, float(self.get_parameter('speed_pct').value)))
        self.accel_pct = max(1.0, min(100.0, float(self.get_parameter('accel_pct').value)))
        self.ik_branch = str(self.get_parameter('ik_branch').value).lower().strip()
        if self.ik_branch not in ('auto', 'elbow_up', 'elbow_down'):
            self.ik_branch = 'auto'

        # Submodules
        self.kin = JaegerKinematics(
            l1=self.get_parameter('l1').value,
            l2=self.get_parameter('l2').value,
            l3=self.get_parameter('l3').value,
            l4=self.get_parameter('l4').value,
            w1=self.get_parameter('w1').value,
            w2=self.get_parameter('w2').value,
            w3=self.get_parameter('w3').value,
            w4=self.get_parameter('w4').value,
            l_tool=l_tool_cal,
            w_tool=w_tool,
            offsets_deg=self.get_parameter('offsets_deg').value,
            directions=self.get_parameter('directions').value,
            limits_deg=limits,
        )
        self.planner = TrajectoryPlanner(self.kin, dt=0.06)

        self.active_joints = ['joint_1', 'joint_2', 'joint_3', 'joint_4']
        self.all_joints = ['joint_1', 'joint_2', 'joint_3', 'joint_4', 'joint_5']

        # Telemetry state
        self._lock = threading.Lock()
        self._current_deg = [0.0, 0.0, 0.0, 0.0]
        self._current_effort_a = [0.0, 0.0, 0.0, 0.0]
        self._has_feedback = False
        self._last_state_time = 0.0
        self._jump_detected = [False, False, False, False]
        self._last_wait_reason = ''

        self._traj_thread = None
        self._traj_cancel = threading.Event()

        # ROS 2 publishers and subscribers
        self._pub_joint_cmd = self.create_publisher(JointState, '/joint_commands', 10)
        self._pub_robot_cmd = self.create_publisher(String, '/robot_cmd', 10)
        self._sub_state = self.create_subscription(
            JointState, '/joint_states', self._on_joint_state, 10
        )

        # End-effector
        self.gripper = Gripper(
            send_cmd_fn=self.send_firmware,
            kinematics=self.kin,
            mode=str(self.get_parameter('default_tool').value),
            l_tool_calibration=l_tool_cal,
            w_tool=w_tool,
        )

    # =====================================================================
    # SPEED, ACCELERATION, AND IK BRANCH CONFIGURATION
    # =====================================================================
    def set_speed(self, percent: float):
        """Set global speed as a percentage (1..100%) of max_speed_rpm."""
        self.speed_pct = max(1.0, min(100.0, float(percent)))
        print(
            f"[SPEED] {self.speed_pct:.0f}% "
            f"({self.target_rpm:.2f} RPM max | {self.target_cart_speed:.1f} mm/s)"
        )

    def set_accel(self, percent: float):
        """Set global acceleration as a percentage (1..100%) of max_accel_deg_s2."""
        self.accel_pct = max(1.0, min(100.0, float(percent)))
        print(f"[ACCEL] {self.accel_pct:.0f}% ({self.target_accel:.2f} deg/s^2 max)")

    def set_ik_branch(self, branch: str):
        """Set IK elbow branch preference: 'auto', 'elbow_up', or 'elbow_down'."""
        key = (branch or '').lower().strip()
        if key not in ('auto', 'elbow_up', 'elbow_down'):
            print("[ERROR] Invalid IK branch. Use: auto, elbow_up, elbow_down")
            return
        self.ik_branch = key
        print(f"[IK] Branch set to: {self.ik_branch}")

    @property
    def target_rpm(self) -> float:
        return (self.speed_pct / 100.0) * self.max_speed_rpm

    @property
    def target_accel(self) -> float:
        return (self.accel_pct / 100.0) * self.max_accel_deg_s2

    @property
    def target_cart_speed(self) -> float:
        return (self.speed_pct / 100.0) * self.max_cart_mm_s

    # =====================================================================
    # TELEMETRY AND COMMUNICATION
    # =====================================================================
    def _on_joint_state(self, msg: JointState):
        if not msg.name:
            return
        now = time.monotonic()
        pos_map = dict(zip(msg.name, msg.position))
        eff_map = dict(zip(msg.name, msg.effort)) if len(msg.effort) == len(msg.name) else {}

        warnings = []
        with self._lock:
            dt = (now - self._last_state_time) if self._has_feedback else 0.0
            for i, name in enumerate(self.active_joints):
                if name not in pos_map:
                    continue
                new_deg = math.degrees(pos_map[name])
                if self._has_feedback and 0.002 < dt < 0.25:
                    delta = abs(new_deg - self._current_deg[i])
                    if delta > JUMP_ALERT_DEG and (delta / dt) > JUMP_ALERT_VEL_DEG_S:
                        self._jump_detected[i] = True
                        warnings.append((i + 1, self._current_deg[i], new_deg, delta))
                if name in eff_map:
                    self._current_effort_a[i] = float(eff_map[name])
                self._current_deg[i] = new_deg

            self._has_feedback = True
            self._last_state_time = now

        for mid, prev_a, new_a, d_a in warnings:
            print(
                f"\n[ALERT] M{mid}: abnormal encoder jump ({prev_a:.2f} -> {new_a:.2f} deg, "
                f"delta={d_a:.2f} deg). Possible 24V brownout or driver reset; check zero and run cal_zero."
            )

    def getJoints(self) -> list[float]:
        with self._lock:
            return list(self._current_deg)

    def getPose(self) -> tuple[float, float, float, float]:
        return self.kin.get_tcp_pose(self.getJoints())

    def getTelemetry(self) -> dict:
        with self._lock:
            age = (time.monotonic() - self._last_state_time) if self._has_feedback else -1.0
            return {
                'deg': list(self._current_deg),
                'effort_a': list(self._current_effort_a),
                'has_fb': self._has_feedback,
                'age_s': age,
                'jumps': list(self._jump_detected),
            }

    def send_firmware(self, cmd: str):
        msg = String()
        msg.data = cmd.strip()
        self._pub_robot_cmd.publish(msg)

    def _publish_joints(self, q4_deg: list[float], vels_rpm: list[float], accels: list[float]):
        with self._lock:
            if not self._has_feedback:
                self._current_deg = list(q4_deg)

        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = self.all_joints
        msg.position = [math.radians(a) for a in q4_deg] + [0.0]
        msg.velocity = [float(v) for v in vels_rpm] + [0.0]
        msg.effort = [float(a) for a in accels] + [0.0]
        self._pub_joint_cmd.publish(msg)

    def _check_telemetry(self, block_if_stale: bool = False) -> bool:
        snap = self.getTelemetry()
        if snap['has_fb'] and snap['age_s'] > TELEMETRY_STALE_SEC:
            print(
                f"[WARN] /joint_states stale ({snap['age_s']:.1f} s without ESP32 data). "
                f"Check USB connection in Terminal 1."
            )
            return not block_if_stale
        return True

    def _wait_stationary(self, timeout_s: float = 2.0, motor_idx: int | None = None) -> bool:
        self._last_wait_reason = ''
        snap = self.getTelemetry()
        if not snap['has_fb']:
            return True

        indices = [motor_idx] if motor_idx is not None else [0, 1, 2, 3]
        t0 = time.monotonic()
        stable_since = None
        prev_q = snap['deg']

        while (time.monotonic() - t0) < timeout_s:
            if not rclpy.ok():
                self._last_wait_reason = 'ROS shut down.'
                return False
            s = self.getTelemetry()
            if s['age_s'] > TELEMETRY_STALE_SEC:
                self._last_wait_reason = (
                    f"/joint_states stale ({s['age_s']:.1f} s). Check USB cable."
                )
                return False

            moved = max(abs(s['deg'][i] - prev_q[i]) for i in indices)
            prev_q = s['deg']
            if moved < 0.05:
                if stable_since is None:
                    stable_since = time.monotonic()
                elif (time.monotonic() - stable_since) >= 0.15:
                    return True
            else:
                stable_since = None
            time.sleep(0.05)

        self._last_wait_reason = 'axis is still moving according to encoder.'
        return False

    def _cancel_trajectory(self):
        if self._traj_thread is not None and self._traj_thread.is_alive():
            self._traj_cancel.set()
            self._traj_thread.join(timeout=0.8)

    def _settle_check(
        self,
        target_q: list[float],
        vels: list[float],
        accels: list[float],
        active_mask: list[bool] | None = None,
        timeout_s: float = 14.0,
        quiet: bool = False,
    ) -> bool:
        snap = self.getTelemetry()
        if not snap['has_fb']:
            return True

        mask = active_mask or [True, True, True, True]
        t0 = time.monotonic()
        stable_since = None
        prev_q = snap['deg']
        nudges = 0

        while (time.monotonic() - t0) < timeout_s:
            if self._traj_cancel.is_set() or not rclpy.ok():
                return False
            s = self.getTelemetry()
            if s['age_s'] > TELEMETRY_STALE_SEC:
                if not quiet:
                    print('\n[WARN] Settling check aborted: /joint_states stopped updating.')
                return False

            q_curr = s['deg']
            errs = [abs(target_q[i] - q_curr[i]) if mask[i] else 0.0 for i in range(4)]
            max_err = max(errs)
            moved = max(abs(q_curr[i] - prev_q[i]) for i in range(4))
            prev_q = q_curr

            if max_err <= SETTLE_TOL_DEG and moved < 0.03:
                if stable_since is None:
                    stable_since = time.monotonic()
                elif (time.monotonic() - stable_since) >= 0.20:
                    if not quiet:
                        print(f"\n[OK] Target reached: {[round(a, 2) for a in q_curr]} deg (max err {max_err:.2f} deg)")
                    return True
            elif moved < 0.03:
                if stable_since is None:
                    stable_since = time.monotonic()
                elif (time.monotonic() - stable_since) >= 0.45:
                    if nudges < 2:
                        nudges += 1
                        sync_v, sync_a, _ = self.planner.plan_sync_joints(
                            q_curr, target_q, min(self.target_rpm, 1.5),
                            min(self.target_accel, 10.0), self.joint_max_rpm, sync=True
                        )
                        self._publish_joints(target_q, sync_v, sync_a)
                        stable_since = None
                        time.sleep(0.20)
                    else:
                        break
            else:
                stable_since = None
            time.sleep(0.05)

        if not quiet:
            q_curr = self.getJoints()
            res = [round(target_q[i] - q_curr[i], 2) if mask[i] else 0.0 for i in range(4)]
            print(f"\n[WARN] Incomplete settling | Actual: {[round(a, 2) for a in q_curr]} deg | Error: {res} deg")
        return False

    def _start_settle_thread(self, target_q, vels, accels, active_mask=None):
        self._traj_cancel.clear()
        self._traj_thread = threading.Thread(
            target=self._settle_check,
            args=(target_q, vels, accels, active_mask),
            daemon=True,
        )
        self._traj_thread.start()

    def _compute_lookahead_target(
        self,
        waypoints: list[dict],
        idx: int,
        prev_q: list[float],
    ) -> list[float]:
        """Ramp lookahead gently at start/end and never cross an axis direction reversal."""
        total = len(waypoints)
        q_base = waypoints[idx]['q']
        q_cmd = list(q_base)

        # Ramp lookahead from 1 step at takeoff up to STREAM_LOOKAHEAD_STEPS at cruise
        horizon = min(STREAM_LOOKAHEAD_STEPS, 1 + idx)

        for i in range(4):
            dq0 = q_base[i] - prev_q[i]
            if abs(dq0) < 0.01:
                continue

            end_m = min(idx + horizon, total - 1)
            chosen = q_base[i]
            for m in range(idx + 1, end_m + 1):
                q_m = waypoints[m]['q'][i]
                dq_m = q_m - waypoints[m - 1]['q'][i]
                if dq_m * dq0 < -1e-4:
                    break
                if abs(q_m - q_base[i]) > STREAM_MAX_LOOKAHEAD_DEG:
                    break
                chosen = q_m
            q_cmd[i] = chosen

        return q_cmd

    def _stream_waypoints(self, waypoints: list[dict], start_q: list[float]):
        """Stream Cartesian S-curve with ramped lookahead, low-floor P sync, and sync closure."""
        self._traj_cancel.clear()
        if not waypoints:
            return

        dt = float(waypoints[0].get('dt', self.planner.dt))
        track_accel = max(
            STREAM_TRACK_ACCEL_MIN,
            min(STREAM_TRACK_ACCEL_MAX, self.target_accel * 2.5),
        )
        track_accels = [track_accel] * 4
        vel_caps = [
            min(self.joint_max_rpm[i], max(self.target_rpm * 1.25, 1.0))
            for i in range(4)
        ]

        def worker():
            total = len(waypoints)
            idx = 0
            prev_q = list(start_q)
            high_lag_since = None
            next_tick = time.monotonic()

            while idx < total:
                if self._traj_cancel.is_set() or not rclpy.ok():
                    return

                step = waypoints[idx]
                q_ref = step['q']
                v_ff = step['vel']
                q_cmd = self._compute_lookahead_target(waypoints, idx, prev_q)

                snap = self.getTelemetry()
                has_fresh_fb = snap['has_fb'] and (snap['age_s'] <= TELEMETRY_STALE_SEC)
                hold_index = False

                if has_fresh_fb:
                    q_act = snap['deg']
                    lag = max(abs(q_ref[i] - q_act[i]) for i in range(4))

                    if lag > TRACKING_ABORT_DEG:
                        if high_lag_since is None:
                            high_lag_since = time.monotonic()
                        elif (time.monotonic() - high_lag_since) >= TRACKING_ABORT_TIME_SEC:
                            self.send_firmware('STOP')
                            print(f"\n[STOP] Trajectory aborted: sustained tracking lag ({lag:.2f} deg).")
                            return
                    else:
                        high_lag_since = None

                    if lag > TRACKING_HOLD_DEG and idx < (total - 1):
                        hold_index = True

                    v_cmd = []
                    for i in range(4):
                        rem = q_cmd[i] - q_act[i]
                        direction = 1.0 if rem >= 0.0 else -1.0
                        err_along = (q_ref[i] - q_act[i]) * direction
                        v_i = v_ff[i] + (STREAM_KP_RPM_PER_DEG * err_along)
                        v_cmd.append(max(STREAM_MIN_RPM, min(v_i, vel_caps[i])))
                else:
                    v_cmd = [max(STREAM_MIN_RPM, min(v_ff[i] * 1.05, vel_caps[i])) for i in range(4)]

                self._publish_joints(q_cmd, v_cmd, track_accels)

                if not hold_index:
                    prev_q = q_ref
                    idx += 1

                next_tick += dt
                sleep_s = next_tick - time.monotonic()
                if sleep_s > 0.0:
                    time.sleep(sleep_s)
                else:
                    next_tick = time.monotonic()

            # Synchronous final closure so all 4 axes land on final_q together without side-kick
            if not self._traj_cancel.is_set() and rclpy.ok():
                final_q = waypoints[-1]['q']
                q_now = self.getJoints()
                close_v, close_a, _ = self.planner.plan_sync_joints(
                    q_now, final_q, min(self.target_rpm, 2.5),
                    self.target_accel, self.joint_max_rpm, sync=True
                )
                self._publish_joints(final_q, close_v, close_a)
                self._settle_check(final_q, close_v, close_a)

        self._traj_thread = threading.Thread(target=worker, daemon=True)
        self._traj_thread.start()

    # =====================================================================
    # PUBLIC MOTION API
    # =====================================================================
    def moveQ(
        self,
        q1: float,
        q2: float,
        q3: float,
        q4: float,
        sync: bool = True,
    ) -> bool:
        """Joint-space move (deg). Synchronous across all 4 axes by default."""
        self._cancel_trajectory()
        if not self._check_telemetry(block_if_stale=False):
            return False

        target = [float(q1), float(q2), float(q3), float(q4)]
        ok, msg = self.kin.check_limits(target)
        if not ok:
            print(f"[ERROR] moveQ rejected: {msg}")
            return False

        q_curr = self.getJoints()
        vels, accels, dur = self.planner.plan_sync_joints(
            q_curr, target, self.target_rpm, self.target_accel, self.joint_max_rpm, sync=sync
        )
        self._publish_joints(target, vels, accels)
        x, y, z, _ = self.kin.get_tcp_pose(target)
        mode_str = 'SYNC' if sync else 'ASYNC'
        print(
            f"[MOVEQ] [{mode_str} | {self.speed_pct:.0f}% | ~{dur:.2f}s] -> "
            f"{[round(a, 2) for a in target]} deg | RPM={[round(v, 2) for v in vels]} | "
            f"TCP=({x:.1f}, {y:.1f}, {z:.1f}) mm"
        )
        self._start_settle_thread(target, vels, accels)
        return True

    def moveJ(
        self,
        x: float,
        y: float,
        z: float,
        phi: float = 0.0,
        sync: bool = True,
        branch: str | None = None,
    ) -> bool:
        """Point-to-point Cartesian move (mm, deg) using IK with branch selection."""
        self._cancel_trajectory()
        if not self._check_telemetry(block_if_stale=True):
            return False

        chosen_branch = (branch or self.ik_branch).lower().strip()
        sol = self.kin.select_solution(x, y, z, phi, self.getJoints(), branch=chosen_branch)
        if sol is None:
            print(f"[ERROR] moveJ rejected: ({x}, {y}, {z}) mm, phi={phi} deg unreachable or out of limits.")
            return False

        q = sol['angles_deg']
        print(f"[IK] [{sol['label']}] -> {[round(a, 2) for a in q]} deg")
        return self.moveQ(q[0], q[1], q[2], q[3], sync=sync)

    def moveL(self, x: float, y: float, z: float, phi: float | None = None) -> bool:
        """Linear Cartesian trajectory (S-curve) with lookahead and closed-loop velocity sync."""
        self._cancel_trajectory()
        if not self._check_telemetry(block_if_stale=True):
            return False

        q_curr = self.getJoints()
        waypoints, info = self.planner.plan_linear(
            q_start=q_curr,
            x1=x, y1=y, z1=z, phi1=phi,
            cart_speed_mm_s=self.target_cart_speed,
            req_rpm=self.target_rpm,
            req_accel=self.target_accel,
            joint_max_rpm=self.joint_max_rpm,
        )
        if waypoints is None:
            print(f"[ERROR] moveL aborted: {info}")
            return False
        if not waypoints:
            print(f"[INFO] {info}")
            return True

        print(f"[MOVEL] [{self.speed_pct:.0f}% | {info}] -> ({x:.1f}, {y:.1f}, {z:.1f}) mm")
        self._stream_waypoints(waypoints, q_curr)
        return True

    def moveZ(
        self,
        dz: float | None = None,
        z: float | None = None,
        phi: float | None = None,
    ) -> bool:
        """Straight vertical move keeping current X and Y (relative dz or absolute z)."""
        if dz is None and z is None:
            print("[ERROR] moveZ requires dz (relative) or z (absolute).")
            return False
        x0, y0, z0, phi0 = self.getPose()
        z_target = float(z) if z is not None else (z0 + float(dz))
        phi_target = phi0 if phi is None else float(phi)
        print(f"[MOVEZ] Z={z_target:.1f} mm (X={x0:.1f}, Y={y0:.1f}, phi={phi_target:.1f} deg)")
        return self.moveL(x0, y0, z_target, phi_target)

    def moveC(
        self,
        via_xyz: tuple[float, float, float],
        end_xyz: tuple[float, float, float],
        phi: float | None = None,
    ) -> bool:
        """3D circular arc trajectory through via_xyz to end_xyz."""
        self._cancel_trajectory()
        if not self._check_telemetry(block_if_stale=True):
            return False

        q_curr = self.getJoints()
        waypoints, info = self.planner.plan_circular(
            q_start=q_curr,
            via_xyz=via_xyz,
            end_xyz=end_xyz,
            phi_end=phi,
            cart_speed_mm_s=self.target_cart_speed,
            req_rpm=self.target_rpm,
            req_accel=self.target_accel,
            joint_max_rpm=self.joint_max_rpm,
        )
        if waypoints is None:
            print(f"[ERROR] moveC aborted: {info}")
            return False

        print(f"[MOVEC] [{self.speed_pct:.0f}% | {info}]")
        self._stream_waypoints(waypoints, q_curr)
        return True

    def moveAxis(
        self,
        motor_id: int,
        angle: float | None = None,
        delta: float | None = None,
        velocity: float | None = None,
        check_limits: bool = True,
    ) -> bool:
        """Single-axis control (1..4): absolute angle, relative delta, or continuous velocity."""
        if motor_id < 1 or motor_id > 4:
            print("[ERROR] Invalid motor ID (use 1..4).")
            return False

        self._cancel_trajectory()
        idx = motor_id - 1
        rpm = min(self.target_rpm, self.joint_max_rpm[idx])
        accel = self.target_accel

        if velocity is not None:
            signed_rpm = math.copysign(rpm, velocity) if velocity != 0.0 else 0.0
            self.send_firmware(f'VEL:{motor_id},{signed_rpm:.2f},{accel:.2f}')
            print(f"[AXIS] M{motor_id} continuous velocity: {signed_rpm:.2f} RPM")
            return True

        if delta is not None:
            if check_limits and not self._wait_stationary(timeout_s=1.5, motor_idx=idx):
                print(f"[WARN] M{motor_id} relative move skipped: {self._last_wait_reason}")
                return False
            q_curr = self.getJoints()
            target = list(q_curr)
            target[idx] = q_curr[idx] + float(delta)
            if check_limits:
                ok, msg = self.kin.check_limits(target)
                if not ok:
                    print(f"[ERROR] M{motor_id} rejected: {msg}")
                    return False
            self.send_firmware(f'REL:{motor_id},{float(delta):.3f},{rpm:.2f},{accel:.2f}')
            print(f"[AXIS] M{motor_id} REL {float(delta):+.2f} deg @ {rpm:.2f} RPM")
            return True

        if angle is not None:
            q_curr = self.getJoints()
            target = list(q_curr)
            target[idx] = float(angle)
            if check_limits:
                ok, msg = self.kin.check_limits(target)
                if not ok:
                    print(f"[ERROR] M{motor_id} rejected: {msg}")
                    return False
            self.send_firmware(f'ABS:{motor_id},{float(angle):.3f},{rpm:.2f},{accel:.2f}')
            print(f"[AXIS] M{motor_id} ABS {float(angle):.2f} deg @ {rpm:.2f} RPM")
            return True

        print("[ERROR] Provide angle, delta, or velocity to moveAxis.")
        return False

    # =====================================================================
    # SAFETY, POSES, AND CALIBRATION
    # =====================================================================
    def stop(self, motor_id: int | None = None):
        """Global emergency stop or single-motor stop."""
        self._cancel_trajectory()
        if motor_id is not None:
            self.send_firmware(f'STOP:{int(motor_id)}')
            print(f"[STOP] Sent stop to M{motor_id}.")
        else:
            self.send_firmware('STOP')
            print("[STOP] GLOBAL EMERGENCY STOP.")

    def home(self):
        self._cancel_trajectory()
        self.send_firmware('HOME')
        print("[HOME] Executing firmware HOME pose.")

    def homeZero(self, sync: bool = True):
        return self.moveQ(0.0, 0.0, 0.0, 0.0, sync=sync)

    def rest(self):
        self._cancel_trajectory()
        self.send_firmware('HOME_REST')
        print("[REST] Executing firmware HOME_REST pose.")

    def zero(self, motor_id: int | None = None):
        if not self._wait_stationary(timeout_s=1.5):
            print(f"[WARN] ZERO skipped: {self._last_wait_reason}")
            return
        cmd = f'ZERO:{int(motor_id)}' if motor_id is not None else 'ZERO'
        self.send_firmware(cmd)
        print(f"[ZERO] Sent {cmd} to driver.")

    def calibratePose(self, q1: float, q2: float, q3: float, q4: float):
        if not self._wait_stationary(timeout_s=1.5):
            print(f"[WARN] Calibration skipped: {self._last_wait_reason}")
            return
        self.send_firmware(f'CAL_POSE:{q1},{q2},{q3},{q4}')
        with self._lock:
            self._jump_detected = [False, False, False, False]
        print(f"[CAL] Sent CAL_POSE ({q1}, {q2}, {q3}, {q4}) deg.")

    def calibrateZero(self):
        """Synchronize OFFSETS=0 -> ZERO (0x92) -> CAL_POSE:0,0,0,0 -> NVS_SAVE."""
        self._cancel_trajectory()
        if not self._wait_stationary(timeout_s=2.0):
            print(f"[ERROR] Calibration aborted: {self._last_wait_reason}")
            return
        self.send_firmware('OFFSETS:0,0,0,0')
        time.sleep(0.12)
        self.send_firmware('ZERO')
        time.sleep(0.45)
        self.send_firmware('CAL_POSE:0,0,0,0')
        time.sleep(0.25)
        self.send_firmware('NVS_SAVE')
        time.sleep(0.25)
        with self._lock:
            self._jump_detected = [False, False, False, False]
        print(f"[OK] Zero synchronized | Current reading: {[round(a, 2) for a in self.getJoints()]} deg")

    def checkZero(self):
        """Return to 0 deg synchronously and print repeatability audit."""
        if not self.homeZero(sync=True):
            return

        def audit():
            if self._traj_thread is not None and self._traj_thread is not threading.current_thread():
                self._traj_thread.join(timeout=15.0)
            snap = self.getTelemetry()
            q = snap['deg']
            eff = snap['effort_a']
            jumps = [f'M{i+1}' for i, j in enumerate(snap['jumps']) if j]
            x, y, z, phi = self.kin.get_tcp_pose(q)
            print('\n--- ZERO AUDIT ---')
            for i in range(4):
                print(f"  M{i+1}: encoder={q[i]:+7.3f} deg | error={-q[i]:+6.3f} deg | current={eff[i]:.2f} A")
            print(f"  TCP: ({x:.2f}, {y:.2f}, {z:.2f}) mm | phi={phi:.2f} deg | Jumps: {jumps or 'None'}")
            print('------------------')

        threading.Thread(target=audit, daemon=True).start()