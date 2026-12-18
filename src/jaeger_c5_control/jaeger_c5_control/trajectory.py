import math
import numpy as np

from jaeger_c5_control.kinematics import JaegerKinematics


MAX_STEP_JUMP_DEG = 15.0
MAX_TRAJ_DURATION_SEC = 120.0


class TrajectoryPlanner:
    """Synchronous joint-space and S-curve Cartesian trajectory planner."""

    def __init__(self, kinematics: JaegerKinematics, dt: float = 0.06):
        self.kin = kinematics
        self.dt = float(dt)

    @staticmethod
    def _min_jerk(u: float) -> float:
        """5th-order minimum-jerk polynomial with zero velocity and acceleration at endpoints."""
        return (u ** 3) * (10.0 + u * (-15.0 + 6.0 * u))

    @staticmethod
    def plan_sync_joints(
        q_start: list[float],
        q_target: list[float],
        req_rpm: float,
        req_accel: float,
        joint_max_rpm: list[float],
        sync: bool = True,
    ) -> tuple[list[float], list[float], float]:
        """Compute per-axis speeds (RPM) and accelerations (deg/s^2).

        When sync=True, scales v_i and a_i proportionally to |delta_q_i| so all
        joints start, accelerate, decelerate, and finish simultaneously.
        """
        deltas = [abs(q_target[i] - q_start[i]) for i in range(4)]
        caps_rpm = [max(0.2, min(req_rpm, joint_max_rpm[i])) for i in range(4)]
        req_accel = max(1.0, float(req_accel))

        moving = [i for i, d in enumerate(deltas) if d > 0.05]
        if not moving:
            return caps_rpm, [req_accel] * 4, 0.0

        if not sync:
            times = [deltas[i] / (6.0 * caps_rpm[i]) for i in moving]
            return caps_rpm, [req_accel] * 4, max(times)

        alpha = min(caps_rpm[i] / deltas[i] for i in moving)
        beta = req_accel / max(deltas[i] for i in moving)

        vels = []
        accels = []
        for i in range(4):
            if deltas[i] <= 0.05:
                vels.append(caps_rpm[i])
                accels.append(req_accel)
            else:
                vels.append(max(0.15, min(alpha * deltas[i], caps_rpm[i])))
                accels.append(max(1.0, min(beta * deltas[i], req_accel)))

        i_ref = max(moving, key=lambda i: deltas[i])
        v_deg_s = 6.0 * vels[i_ref]
        a_deg_s2 = accels[i_ref]
        d_ramp = (v_deg_s ** 2) / a_deg_s2
        if deltas[i_ref] >= d_ramp:
            duration = (deltas[i_ref] / v_deg_s) + (v_deg_s / a_deg_s2)
        else:
            duration = 2.0 * math.sqrt(deltas[i_ref] / a_deg_s2)

        return vels, accels, duration

    def _sample_cartesian_path(
        self,
        sample_pose_fn,
        dist_mm: float,
        d_phi_deg: float,
        q_start: list[float],
        cart_speed_mm_s: float,
        req_rpm: float,
        req_accel: float,
        joint_max_rpm: list[float],
    ) -> tuple[list[dict] | None, str]:
        """Generate pre-validated S-curve waypoints respecting joint velocity and acceleration limits."""
        caps_rpm = [max(0.2, min(req_rpm, joint_max_rpm[i])) for i in range(4)]
        safe_accel = max(2.0, float(req_accel))

        # Peak velocity of s(u) = 10u^3 - 15u^4 + 6u^5 is 1.875 * L / T
        duration = max(
            (dist_mm * 1.875) / max(cart_speed_mm_s, 1.0),
            (d_phi_deg * 1.875) / max(req_rpm * 6.0, 5.0),
            0.35,
        )

        for attempt in range(3):
            steps = max(6, min(2000, int(math.ceil(duration / self.dt))))
            step_dt = duration / steps

            waypoints = []
            ref_q = list(q_start)
            prev_vel_deg_s = [0.0, 0.0, 0.0, 0.0]
            max_vel_ratio = 0.0
            max_acc_ratio = 0.0

            for step in range(1, steps + 1):
                u = step / steps
                s = self._min_jerk(u)
                x, y, z, ph = sample_pose_fn(s)
                sol = self.kin.select_closest_solution(float(x), float(y), float(z), float(ph), ref_q)
                if sol is None:
                    return None, (
                        f'out of limits at step {step}/{steps} '
                        f'({x:.1f}, {y:.1f}, {z:.1f}) mm.'
                    )

                q_next = sol['angles_deg']
                max_jump = max(abs(q_next[i] - ref_q[i]) for i in range(4))
                if max_jump > MAX_STEP_JUMP_DEG:
                    return None, (
                        f'joint discontinuity ({max_jump:.1f} deg jump) at step {step}/{steps}.'
                    )

                step_vels = []
                vel_deg_s = []
                for i in range(4):
                    dq_signed = q_next[i] - ref_q[i]
                    v_deg_s_i = dq_signed / step_dt
                    vel_deg_s.append(v_deg_s_i)

                    req_rpm_i = abs(v_deg_s_i) / 6.0
                    vel_ratio_i = req_rpm_i / caps_rpm[i]
                    if vel_ratio_i > max_vel_ratio:
                        max_vel_ratio = vel_ratio_i

                    acc_i = abs(v_deg_s_i - prev_vel_deg_s[i]) / step_dt
                    acc_ratio_i = acc_i / safe_accel
                    if acc_ratio_i > max_acc_ratio:
                        max_acc_ratio = acc_ratio_i

                    step_vels.append(min(req_rpm_i, caps_rpm[i]))

                waypoints.append({
                    'q': q_next,
                    'vel': step_vels,
                    'accel': [safe_accel] * 4,
                    'dt': step_dt,
                })
                ref_q = q_next
                prev_vel_deg_s = vel_deg_s

            # Velocity scales as 1/T; acceleration scales as 1/T^2
            stretch = max(max_vel_ratio, math.sqrt(max_acc_ratio))
            if stretch <= 1.05 or attempt == 2:
                return waypoints, f'{steps} steps | dt={step_dt*1000:.0f} ms | {duration:.2f} s'

            duration = min(duration * stretch * 1.08, MAX_TRAJ_DURATION_SEC)

        return None, 'Failed to generate trajectory.'

    def plan_linear(
        self,
        q_start: list[float],
        x1: float,
        y1: float,
        z1: float,
        phi1: float | None,
        cart_speed_mm_s: float,
        req_rpm: float,
        req_accel: float,
        joint_max_rpm: list[float],
    ) -> tuple[list[dict] | None, str]:
        """Plan a straight Cartesian path (used by moveL and moveZ)."""
        x0, y0, z0, phi0 = self.kin.get_tcp_pose(q_start)
        phi_target = phi0 if phi1 is None else float(phi1)

        p0 = np.array([x0, y0, z0], dtype=float)
        p1 = np.array([x1, y1, z1], dtype=float)
        dist = float(np.linalg.norm(p1 - p0))
        d_phi = abs(phi_target - phi0)

        if dist < 0.2 and d_phi < 0.2:
            return [], 'TCP is already at target.'

        def sample_line(s: float):
            pt = p0 + s * (p1 - p0)
            return pt[0], pt[1], pt[2], phi0 + s * (phi_target - phi0)

        return self._sample_cartesian_path(
            sample_pose_fn=sample_line,
            dist_mm=dist,
            d_phi_deg=d_phi,
            q_start=q_start,
            cart_speed_mm_s=cart_speed_mm_s,
            req_rpm=req_rpm,
            req_accel=req_accel,
            joint_max_rpm=joint_max_rpm,
        )

    def plan_circular(
        self,
        q_start: list[float],
        via_xyz: tuple[float, float, float],
        end_xyz: tuple[float, float, float],
        phi_end: float | None,
        cart_speed_mm_s: float,
        req_rpm: float,
        req_accel: float,
        joint_max_rpm: list[float],
    ) -> tuple[list[dict] | None, str]:
        """Plan a 3D circular arc from current TCP through via_xyz to end_xyz."""
        x0, y0, z0, phi0 = self.kin.get_tcp_pose(q_start)
        phi_target = phi0 if phi_end is None else float(phi_end)

        p1 = np.array([x0, y0, z0], dtype=float)
        p2 = np.array(via_xyz, dtype=float)
        p3 = np.array(end_xyz, dtype=float)

        u = p2 - p1
        v = p3 - p1
        norm_u = float(np.linalg.norm(u))
        w = np.cross(u, v)
        norm_w = float(np.linalg.norm(w))

        if norm_u < 1.0 or norm_w < 1e-3:
            return None, 'the 3 points are collinear or too close.'

        ex = u / norm_u
        ez = w / norm_w
        ey = np.cross(ez, ex)

        x2p = norm_u
        x3p = float(np.dot(v, ex))
        y3p = float(np.dot(v, ey))

        cx = 0.5 * x2p
        cy = ((x3p ** 2) + (y3p ** 2) - (x2p * x3p)) / (2.0 * y3p)
        radius = math.hypot(cx, cy)
        center = p1 + cx * ex + cy * ey

        a1 = math.atan2(-cy, -cx)
        a2 = math.atan2(-cy, x2p - cx)
        a3 = math.atan2(y3p - cy, x3p - cx)

        two_pi = 2.0 * math.pi
        d12 = (a2 - a1) % two_pi
        d13 = (a3 - a1) % two_pi
        sweep = d13 if d12 < d13 else (d13 - two_pi)
        arc_len = radius * abs(sweep)

        def sample_arc(s: float):
            ang = a1 + s * sweep
            pt = center + radius * math.cos(ang) * ex + radius * math.sin(ang) * ey
            return pt[0], pt[1], pt[2], phi0 + s * (phi_target - phi0)

        waypoints, info = self._sample_cartesian_path(
            sample_pose_fn=sample_arc,
            dist_mm=arc_len,
            d_phi_deg=abs(phi_target - phi0),
            q_start=q_start,
            cart_speed_mm_s=cart_speed_mm_s,
            req_rpm=req_rpm,
            req_accel=req_accel,
            joint_max_rpm=joint_max_rpm,
        )
        if waypoints is None:
            return None, info
        return waypoints, f'R={radius:.1f} mm | L={arc_len:.1f} mm | {info}'