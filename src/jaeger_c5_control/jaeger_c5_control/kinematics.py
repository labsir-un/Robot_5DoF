import numpy as np


class JaegerKinematics:
    """Forward kinematics, inverse kinematics, joint limits, and TCP geometry for Jaeger-C5 (4-DOF)."""

    def __init__(
        self,
        l1: float = 230.75,
        l2: float = 171.0,
        l3: float = 171.0,
        l4: float = 91.0,
        w1: float = 75.0,
        w2: float = 21.0,
        w3: float = -21.0,
        w4: float = 13.750,
        l_tool: float = 70.0,
        w_tool: float = 0.0,
        h_tool: float = 0.0,
        phi_offset_deg: float = 0.0,
        offsets_deg=(0.0, 0.0, 0.0, 0.0),
        directions=(1.0, 1.0, 1.0, 1.0),
        limits_deg=None,
    ):
        self.l1, self.l2, self.l3, self.l4 = float(l1), float(l2), float(l3), float(l4)
        self.w1, self.w2, self.w3, self.w4 = float(w1), float(w2), float(w3), float(w4)
        self.l_tool = float(l_tool)
        self.w_tool = float(w_tool)
        self.h_tool = float(h_tool)
        self.phi_offset_deg = float(phi_offset_deg)
        self.offsets = [float(v) for v in offsets_deg[:4]]
        self.dirs = [float(v) for v in directions[:4]]
        self.limits_deg = limits_deg or [
            (-150.0, 150.0),
            (-60.0, 135.0),
            (-150.0, 140.0),
            (-120.0, 120.0),
        ]

    def set_tool(
        self,
        l_tool: float,
        w_tool: float = 0.0,
        h_tool: float = 0.0,
        phi_offset_deg: float = 0.0,
    ):
        """Update end-effector dimensions mounted at the end of link 4."""
        self.l_tool = float(l_tool)
        self.w_tool = float(w_tool)
        self.h_tool = float(h_tool)
        self.phi_offset_deg = float(phi_offset_deg)

    @staticmethod
    def mth(theta: float, alpha: float, d: float, a: float) -> np.ndarray:
        ct, st = np.cos(theta), np.sin(theta)
        ca, sa = np.cos(alpha), np.sin(alpha)
        return np.array([
            [ct, -ca * st,  sa * st, a * ct],
            [st,  ca * ct, -sa * ct, a * st],
            [0.0,      sa,       ca,      d],
            [0.0,     0.0,      0.0,    1.0],
        ])

    def _to_internal_rad(self, q_deg) -> list[float]:
        return [
            float(np.radians((q_deg[i] * self.dirs[i]) + self.offsets[i]))
            for i in range(4)
        ]

    def forward_kinematics(self, q_deg) -> np.ndarray:
        t1, t2, t3, t4 = self._to_internal_rad(q_deg)
        m1 = self.mth(t1, np.pi / 2.0, self.l1, self.w1)
        m2 = self.mth(t2, 0.0, self.w2, self.l2)
        m3 = self.mth(t3, 0.0, self.w3, self.l3)
        m4 = self.mth(t4, 0.0, self.w4, self.l4)
        m_tool = np.array([
            [1.0, 0.0, 0.0, self.l_tool],
            [0.0, 1.0, 0.0, self.h_tool],
            [0.0, 0.0, 1.0, self.w_tool],
            [0.0, 0.0, 0.0, 1.0],
        ])
        return m1 @ m2 @ m3 @ m4 @ m_tool

    def get_tcp_xyz(self, q_deg) -> tuple[float, float, float]:
        T = self.forward_kinematics(q_deg)
        return float(T[0, 3]), float(T[1, 3]), float(T[2, 3])

    def get_tcp_pose(self, q_deg) -> tuple[float, float, float, float]:
        """Return (X_mm, Y_mm, Z_mm, phi_deg) for the active TCP."""
        _, t2, t3, t4 = self._to_internal_rad(q_deg)
        T = self.forward_kinematics(q_deg)
        phi_deg = float(np.degrees(t2 + t3 + t4)) + self.phi_offset_deg
        return float(T[0, 3]), float(T[1, 3]), float(T[2, 3]), phi_deg

    def check_limits(self, q_deg) -> tuple[bool, str]:
        """Validate individual joint limits and coupled collision rules."""
        for i, ang in enumerate(q_deg[:4]):
            low, high = self.limits_deg[i]
            if not (low <= ang <= high):
                return False, f'joint_{i+1}={ang:.1f} deg out of range [{low}, {high}]'

        q2, q3, q4 = q_deg[1], q_deg[2], q_deg[3]
        if q2 < -35.0 and q3 < -115.0:
            return False, f'Elbow collision risk (q2={q2:.1f} deg, q3={q3:.1f} deg)'
        if abs(q3) > 130.0 and abs(q4) > 105.0:
            return False, f'Wrist collision risk (q3={q3:.1f} deg, q4={q4:.1f} deg)'

        return True, 'OK'

    def inverse_kinematics(
        self,
        x: float,
        y: float,
        z: float,
        phi_deg: float = 0.0,
        only_valid: bool = True,
    ) -> tuple[bool, list[dict]]:
        w_total = self.w2 + self.w3 + self.w4 + self.w_tool
        r_xy_sq = (x * x) + (y * y)
        if r_xy_sq < (w_total * w_total):
            return False, []

        root_w = np.sqrt(r_xy_sq - (w_total * w_total))
        t1_rad = np.arctan2(y, x) + np.arctan2(w_total, root_w)

        z_rel = z - self.l1
        r_proj = (x * np.cos(t1_rad)) + (y * np.sin(t1_rad)) - self.w1

        phi_w = np.radians(phi_deg - self.phi_offset_deg)
        l_eff = self.l4 + self.l_tool
        r_wrist = r_proj - (l_eff * np.cos(phi_w) - self.h_tool * np.sin(phi_w))
        z_wrist = z_rel - (l_eff * np.sin(phi_w) + self.h_tool * np.cos(phi_w))

        d_cos = (
            (r_wrist ** 2) + (z_wrist ** 2) - (self.l2 ** 2) - (self.l3 ** 2)
        ) / (2.0 * self.l2 * self.l3)

        if abs(d_cos) > 1.0:
            return False, []

        sin_d = np.sqrt(max(0.0, 1.0 - (d_cos ** 2)))
        branches = [
            ('elbow_up',   np.arctan2(-sin_d, d_cos)),
            ('elbow_down', np.arctan2( sin_d, d_cos)),
        ]

        solutions = []
        for label, t3_rad in branches:
            t2_rad = np.arctan2(z_wrist, r_wrist) - np.arctan2(
                self.l3 * np.sin(t3_rad),
                self.l2 + self.l3 * np.cos(t3_rad),
            )
            t4_rad = phi_w - (t2_rad + t3_rad)
            t4_norm = np.arctan2(np.sin(t4_rad), np.cos(t4_rad))

            th1 = (np.degrees(t1_rad)  - self.offsets[0]) * self.dirs[0]
            th2 = (np.degrees(t2_rad)  - self.offsets[1]) * self.dirs[1]
            th3 = (np.degrees(t3_rad)  - self.offsets[2]) * self.dirs[2]
            th4 = (np.degrees(t4_norm) - self.offsets[3]) * self.dirs[3]

            q_deg = [float(th1), float(th2), float(th3), float(th4)]
            valid, msg = self.check_limits(q_deg)

            if not only_valid or valid:
                solutions.append({
                    'label': label,
                    'angles_deg': q_deg,
                    'valid': valid,
                    'msg': msg,
                })

        return (len(solutions) > 0), solutions

    def select_closest_solution(
        self,
        x: float,
        y: float,
        z: float,
        phi_deg: float,
        ref_q: list[float],
    ) -> dict | None:
        """Return the valid IK solution closest to ref_q, or None if unreachable."""
        ok, sols = self.inverse_kinematics(x, y, z, phi_deg, only_valid=True)
        if not ok:
            return None
        ref = np.array(ref_q[:4], dtype=float)
        return min(sols, key=lambda s: float(np.linalg.norm(np.array(s['angles_deg']) - ref)))

    def select_solution(
        self,
        x: float,
        y: float,
        z: float,
        phi_deg: float,
        ref_q: list[float],
        branch: str = 'auto',
    ) -> dict | None:
        """Select a valid IK solution by branch ('auto', 'elbow_up', 'elbow_down')."""
        ok, sols = self.inverse_kinematics(x, y, z, phi_deg, only_valid=True)
        if not ok:
            return None

        branch_key = (branch or 'auto').lower().strip()
        ref = np.array(ref_q[:4], dtype=float)

        if branch_key in ('elbow_up', 'elbow_down'):
            filtered = [s for s in sols if s['label'] == branch_key]
            if filtered:
                return min(filtered, key=lambda s: float(np.linalg.norm(np.array(s['angles_deg']) - ref)))
            print(f"[WARN] Branch '{branch_key}' out of limits; falling back to closest valid solution.")

        return min(sols, key=lambda s: float(np.linalg.norm(np.array(s['angles_deg']) - ref)))


JaegerKinematic4DOF = JaegerKinematics