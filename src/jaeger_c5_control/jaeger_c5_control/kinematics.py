import numpy as np


class JaegerKinematic4DOF:
    """Cinemática Directa e Inversa analítica para el manipulador Jaeger con 4 GDL."""

    def __init__(
        self,
        l1: float,
        l2: float,
        l3: float,
        l_tool: float,
        w1: float = 0.0,
        w2: float = 0.0,
        w3: float = 0.0,
        w_tool: float = 0.0,
        offsets_deg=(0.0, 0.0, 0.0, 0.0),
        directions=(1.0, -1.0, -1.0, -1.0),
        limits_deg=None,
    ):
        self.l1, self.l2, self.l3, self.l_tool = l1, l2, l3, l_tool
        self.w1, self.w2, self.w3, self.w_tool = w1, w2, w3, w_tool
        self.offsets = list(offsets_deg[:4])
        self.dirs = list(directions[:4])
        self.limits_deg = limits_deg or [
            (-150.0, 150.0),
            (-60.0, 135.0),
            (-150.0, 140.0),
            (-120.0, 120.0),
        ]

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

    def _to_internal_rad(self, q_deg) -> list:
        return [
            np.radians((q_deg[i] * self.dirs[i]) + self.offsets[i])
            for i in range(4)
        ]

    def forward_kinematics(self, q_deg) -> np.ndarray:
        t1, t2, t3, t4 = self._to_internal_rad(q_deg)
        m1 = self.mth(t1, np.pi / 2.0, self.l1, self.w1)
        m2 = self.mth(t2, 0.0, self.w2, self.l2)
        m3 = self.mth(t3, 0.0, self.w3, self.l3)
        m4 = self.mth(t4, 0.0, self.w_tool, self.l_tool)
        return m1 @ m2 @ m3 @ m4

    def get_tcp_xyz(self, q_deg) -> tuple[float, float, float]:
        T = self.forward_kinematics(q_deg)
        return float(T[0, 3]), float(T[1, 3]), float(T[2, 3])

    def get_tcp_pose(self, q_deg) -> tuple[float, float, float, float]:
        """Retorna (X_mm, Y_mm, Z_mm, phi_deg) del TCP."""
        _, t2, t3, t4 = self._to_internal_rad(q_deg)
        T = self.forward_kinematics(q_deg)
        phi_deg = float(np.degrees(t2 + t3 + t4))
        return float(T[0, 3]), float(T[1, 3]), float(T[2, 3]), phi_deg

    def check_limits(self, q_deg) -> tuple[bool, str]:
        """Verifica límites individuales y reglas anti-colisión acopladas del firmware."""
        for i, ang in enumerate(q_deg[:4]):
            low, high = self.limits_deg[i]
            if not (low <= ang <= high):
                return False, f'joint_{i+1}={ang:.1f}° fuera de rango [{low}°, {high}°]'

        q2, q3, q4 = q_deg[1], q_deg[2], q_deg[3]
        if q2 < -35.0 and q3 < -115.0:
            return False, f'Riesgo colisión codo (q2={q2:.1f}°, q3={q3:.1f}°)'
        if abs(q3) > 130.0 and abs(q4) > 105.0:
            return False, f'Riesgo colisión muñeca (q3={q3:.1f}°, q4={q4:.1f}°)'

        return True, 'OK'

    def inverse_kinematics(
        self,
        x: float,
        y: float,
        z: float,
        phi_deg: float = 0.0,
        only_valid: bool = True,
    ) -> tuple[bool, list[dict]]:
        w_total = self.w2 + self.w3 + self.w_tool
        r_xy_sq = (x * x) + (y * y)
        if r_xy_sq < (w_total * w_total):
            return False, []

        raiz_w = np.sqrt(r_xy_sq - (w_total * w_total))
        t1_rad = np.arctan2(y, x) + np.arctan2(w_total, raiz_w)

        z_rel = z - self.l1
        r_proj = (x * np.cos(t1_rad)) + (y * np.sin(t1_rad)) - self.w1

        phi_rad = np.radians(phi_deg)
        r_wrist = r_proj - self.l_tool * np.cos(phi_rad)
        z_wrist = z_rel - self.l_tool * np.sin(phi_rad)

        d_cos = (
            (r_wrist ** 2) + (z_wrist ** 2) - (self.l2 ** 2) - (self.l3 ** 2)
        ) / (2.0 * self.l2 * self.l3)

        if abs(d_cos) > 1.0:
            return False, []

        sin_d = np.sqrt(max(0.0, 1.0 - (d_cos ** 2)))
        ramas = [
            ('codo_arriba', np.arctan2(-sin_d, d_cos)),
            ('codo_abajo',  np.arctan2( sin_d, d_cos)),
        ]

        soluciones = []
        for etiqueta, t3_rad in ramas:
            t2_rad = np.arctan2(z_wrist, r_wrist) - np.arctan2(
                self.l3 * np.sin(t3_rad),
                self.l2 + self.l3 * np.cos(t3_rad),
            )
            t4_rad = phi_rad - (t2_rad + t3_rad)
            t4_norm = np.arctan2(np.sin(t4_rad), np.cos(t4_rad))

            th1 = (np.degrees(t1_rad)  - self.offsets[0]) * self.dirs[0]
            th2 = (np.degrees(t2_rad)  - self.offsets[1]) * self.dirs[1]
            th3 = (np.degrees(t3_rad)  - self.offsets[2]) * self.dirs[2]
            th4 = (np.degrees(t4_norm) - self.offsets[3]) * self.dirs[3]

            q_deg = [float(th1), float(th2), float(th3), float(th4)]
            valido, msg = self.check_limits(q_deg)

            if not only_valid or valido:
                soluciones.append({
                    'label': etiqueta,
                    'angles_deg': q_deg,
                    'valid': valido,
                    'msg': msg,
                })

        return (len(soluciones) > 0), soluciones
