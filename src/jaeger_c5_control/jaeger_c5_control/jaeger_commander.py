#!/usr/bin/env python3
import math
import threading
import time
import numpy as np

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String

from jaeger_c5_control.kinematics import JaegerKinematic4DOF


SPEED_PROFILES = {
    'lento':  {'joint_rpm': 2.0, 'joint_accel': 8.0,  'cart_mm_s': 25.0},
    'medio':  {'joint_rpm': 4.0, 'joint_accel': 15.0, 'cart_mm_s': 55.0},
    'rapido': {'joint_rpm': 6.5, 'joint_accel': 25.0, 'cart_mm_s': 95.0},
}

# Límites seguros por eje en RPM de salida (M2 es 60:1 -> menor techo de velocidad para evitar pérdida de pasos)
MAX_SAFE_JOINT_RPM = [6.5, 4.0, 6.5, 6.5]

# Parámetros de interpolación suave y supervisión anti-deriva
TRAJ_DT_SEC = 0.05              # 20 Hz: evita congestión CAN y escalones dentro de banda muerta
MIN_STEP_SEND_DEG = 0.06        # Evita emitir tramas menores a la banda muerta del firmware (0.05°)
SETTLE_TOL_DEG = 0.15           # Tolerancia de llegada confirmada por encoder (°)
DEADBAND_NUDGE_MIN_DEG = 0.06   # Umbral mínimo para pulso fino de corrección (°)
TELEMETRY_STALE_SEC = 1.0       # Tiempo máximo sin recibir /joint_states (s)
STATIONARY_VEL_DEG_S = 1.0      # Velocidad máxima para considerar los ejes en reposo (°/s)
TRACKING_PACE_DEG = 3.5         # Retraso a partir del cual el stream espera al brazo (°)
TRACKING_ABORT_DEG = 14.0       # Retraso crítico: aborta trayectoria con STOP (°)
JUMP_ALERT_DEG = 8.0            # Salto mínimo para sospechar reinicio/brownout de un MKS (°)
JUMP_ALERT_VEL_DEG_S = 150.0    # Velocidad imposible físicamente para evitar falsos positivos (°/s)


class JaegerCommander(Node):
    def __init__(self):
        super().__init__('jaeger_commander')

        self.declare_parameter('l1', 240.75)
        self.declare_parameter('l2', 191.0)
        self.declare_parameter('l3', 150.0)
        self.declare_parameter('l_tool', 90.0)
        self.declare_parameter('w1', 75.0)
        self.declare_parameter('w2', 20.0)
        self.declare_parameter('w3', 0.0)
        self.declare_parameter('w_tool', 0.0)
        self.declare_parameter('offsets_deg', [0.0, 0.0, 0.0, 0.0])
        self.declare_parameter('directions', [-1.0, -1.0, -1.0, -1.0])
        self.declare_parameter('limits_min_deg', [-150.0, -60.0, -150.0, -120.0])
        self.declare_parameter('limits_max_deg', [150.0, 135.0, 140.0, 120.0])

        limits = list(zip(
            self.get_parameter('limits_min_deg').value,
            self.get_parameter('limits_max_deg').value,
        ))
        offsets = list(self.get_parameter('offsets_deg').value)
        directions = list(self.get_parameter('directions').value)

        self.kin = JaegerKinematic4DOF(
            l1=self.get_parameter('l1').value,
            l2=self.get_parameter('l2').value,
            l3=self.get_parameter('l3').value,
            l_tool=self.get_parameter('l_tool').value,
            w1=self.get_parameter('w1').value,
            w2=self.get_parameter('w2').value,
            w3=self.get_parameter('w3').value,
            w_tool=self.get_parameter('w_tool').value,
            offsets_deg=offsets,
            directions=directions,
            limits_deg=limits,
        )

        self.active_joints = ['joint_1', 'joint_2', 'joint_3', 'joint_4']
        self.all_joints = ['joint_1', 'joint_2', 'joint_3', 'joint_4', 'joint_5']

        self.state_lock = threading.Lock()
        self.current_deg = [0.0, 0.0, 0.0, 0.0]
        self.current_vel_deg_s = [0.0, 0.0, 0.0, 0.0]
        self.current_effort_a = [0.0, 0.0, 0.0, 0.0]
        self.has_joint_feedback = False
        self.last_state_time = 0.0
        self.jump_detected = [False, False, False, False]

        self.last_motion_was_raw = False
        self.speed_mode = 'medio'
        self.traj_thread = None
        self.traj_cancel = threading.Event()

        self.pub_joint_cmd = self.create_publisher(JointState, '/joint_commands', 10)
        self.pub_robot_cmd = self.create_publisher(String, '/robot_cmd', 10)

        self.sub_state = self.create_subscription(
            JointState, '/joint_states', self.state_callback, 10
        )
        self.sub_motion = self.create_subscription(
            String, '/motion_cmd', self.motion_topic_callback, 10
        )

        print(
            f"ℹ️ Cinemática cargada | directions={directions} | offsets={offsets} | "
            f"limits={limits}"
        )

    # =====================================================================
    # TELEMETRÍA Y SUPERVISIÓN ANTI-DERIVA / ANTI-BROWNOUT
    # =====================================================================
    def state_callback(self, msg: JointState):
        if not msg.name:
            return

        now = time.monotonic()
        pos_map = dict(zip(msg.name, msg.position))
        vel_map = dict(zip(msg.name, msg.velocity)) if len(msg.velocity) == len(msg.name) else {}
        eff_map = dict(zip(msg.name, msg.effort)) if len(msg.effort) == len(msg.name) else {}

        jump_warnings = []
        with self.state_lock:
            dt = (now - self.last_state_time) if self.has_joint_feedback else 0.0
            for i, name in enumerate(self.active_joints):
                if name not in pos_map:
                    continue
                new_deg = math.degrees(pos_map[name])

                # Detecta salto instantáneo físicamente imposible (típico de caída 24V / reinicio MKS)
                if self.has_joint_feedback and 0.002 < dt < 0.25:
                    delta = abs(new_deg - self.current_deg[i])
                    inst_vel = delta / dt
                    if delta > JUMP_ALERT_DEG and inst_vel > JUMP_ALERT_VEL_DEG_S:
                        self.jump_detected[i] = True
                        jump_warnings.append((i + 1, self.current_deg[i], new_deg, delta))

                if name in vel_map:
                    self.current_vel_deg_s[i] = math.degrees(vel_map[name])
                elif self.has_joint_feedback and dt > 1e-4:
                    self.current_vel_deg_s[i] = (new_deg - self.current_deg[i]) / dt
                else:
                    self.current_vel_deg_s[i] = 0.0

                if name in eff_map:
                    self.current_effort_a[i] = float(eff_map[name])

                self.current_deg[i] = new_deg

            self.has_joint_feedback = True
            self.last_state_time = now

        for mid, prev_a, new_a, d_a in jump_warnings:
            print(
                f"\n🚨 ALERTA M{mid}: salto anómalo de encoder ({prev_a:.2f}° -> {new_a:.2f}°, "
                f"Δ={d_a:.2f}°). Posible caída de 24V o reinicio del driver MKS. "
                f"Verifica el cero físico y recalibra con 'cal_zero'."
            )

    def get_current_joints(self) -> list[float]:
        with self.state_lock:
            return list(self.current_deg)

    def get_telemetry_snapshot(self) -> dict:
        with self.state_lock:
            age = (time.monotonic() - self.last_state_time) if self.has_joint_feedback else -1.0
            return {
                'deg': list(self.current_deg),
                'vel_deg_s': list(self.current_vel_deg_s),
                'effort_a': list(self.current_effort_a),
                'has_fb': self.has_joint_feedback,
                'age_s': age,
                'jumps': list(self.jump_detected),
            }

    def _check_telemetry_health(self, block_if_stale: bool = False) -> bool:
        snap = self.get_telemetry_snapshot()
        if snap['has_fb'] and snap['age_s'] > TELEMETRY_STALE_SEC:
            print(
                f"⚠️ Telemetría /joint_states congelada ({snap['age_s']:.1f} s sin actualizarse). "
                f"Revisa la conexión con la ESP32."
            )
            if block_if_stale:
                return False

        if any(snap['jumps']):
            ejes = ', '.join(f'M{i+1}' for i, j in enumerate(snap['jumps']) if j)
            print(
                f"⚠️ Aviso: se registró un salto de encoder en [{ejes}] desde la última calibración "
                f"(usa 'cal_zero' tras alinear físicamente)."
            )
        return True

    def _wait_until_stationary(self, timeout_s: float = 2.5) -> bool:
        snap = self.get_telemetry_snapshot()
        if not snap['has_fb']:
            return True

        t0 = time.monotonic()
        stable_since = None
        prev_q = snap['deg']

        while (time.monotonic() - t0) < timeout_s:
            if not rclpy.ok():
                return False
            s = self.get_telemetry_snapshot()
            if s['age_s'] > TELEMETRY_STALE_SEC:
                return False

            moved = max(abs(s['deg'][i] - prev_q[i]) for i in range(4))
            max_vel = max(abs(v) for v in s['vel_deg_s'])
            prev_q = s['deg']

            if moved < 0.04 and max_vel < STATIONARY_VEL_DEG_S:
                if stable_since is None:
                    stable_since = time.monotonic()
                elif (time.monotonic() - stable_since) >= 0.20:
                    return True
            else:
                stable_since = None
            time.sleep(0.05)

        return False

    def send_raw_firmware(self, cmd: str):
        msg = String()
        msg.data = cmd.strip()
        self.pub_robot_cmd.publish(msg)

    def publish_joints(self, q4_deg: list[float], rpm: float, accel: float):
        with self.state_lock:
            if not self.has_joint_feedback:
                self.current_deg = list(q4_deg)

        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = self.all_joints
        msg.position = [math.radians(a) for a in q4_deg] + [0.0]
        msg.velocity = [float(rpm)] * 4 + [0.0]
        msg.effort = [float(accel)] * 4 + [0.0]
        self.pub_joint_cmd.publish(msg)

    def cancel_active_trajectory(self):
        if self.traj_thread is not None and self.traj_thread.is_alive():
            self.traj_cancel.set()
            self.traj_thread.join(timeout=0.8)

    def _select_closest_solution(self, x: float, y: float, z: float, phi: float, ref_q: list[float]):
        ok, sols = self.kin.inverse_kinematics(x, y, z, phi, only_valid=True)
        if not ok:
            return None
        return min(
            sols,
            key=lambda s: np.linalg.norm(np.array(s['angles_deg']) - np.array(ref_q)),
        )

    # =====================================================================
    # ASENTAMIENTO VERIFICADO POR ENCODER (CORRIGE ERROR RESIDUAL / DEADBAND)
    # =====================================================================
    def _settle_to_target(
        self,
        target_q4: list[float],
        rpm: float,
        accel: float,
        active_mask: list[bool] = None,
        use_joint_topic: bool = True,
        timeout_s: float = 14.0,
        quiet: bool = False,
    ) -> bool:
        snap = self.get_telemetry_snapshot()
        if not snap['has_fb']:
            return True

        mask = active_mask or [True, True, True, True]
        t0 = time.monotonic()
        stable_since = None
        prev_q = snap['deg']
        nudges_done = 0
        max_nudges = 2

        while (time.monotonic() - t0) < timeout_s:
            if self.traj_cancel.is_set() or not rclpy.ok():
                return False

            s = self.get_telemetry_snapshot()
            if s['age_s'] > TELEMETRY_STALE_SEC:
                if not quiet:
                    print('\n⚠️ Verificación detenida: /joint_states dejó de actualizarse.')
                return False

            q_curr = s['deg']
            errs = [abs(target_q4[i] - q_curr[i]) if mask[i] else 0.0 for i in range(4)]
            max_err = max(errs)
            moved = max(abs(q_curr[i] - prev_q[i]) for i in range(4))
            prev_q = q_curr

            if max_err <= SETTLE_TOL_DEG and moved < 0.03:
                if stable_since is None:
                    stable_since = time.monotonic()
                elif (time.monotonic() - stable_since) >= 0.20:
                    if not quiet:
                        print(
                            f"\n✅ Llegada confirmada por encoder: {[round(a, 2) for a in q_curr]}° "
                            f"(error máx: {max_err:.2f}°)"
                        )
                    return True
            elif moved < 0.03:
                if stable_since is None:
                    stable_since = time.monotonic()
                elif (time.monotonic() - stable_since) >= 0.45:
                    if nudges_done < max_nudges:
                        nudges_done += 1
                        nudge_rpm = min(rpm, 1.8)
                        nudge_acc = min(accel, 8.0)
                        if use_joint_topic:
                            self.publish_joints(target_q4, nudge_rpm, nudge_acc)
                        else:
                            for i in range(4):
                                if mask[i] and errs[i] > DEADBAND_NUDGE_MIN_DEG:
                                    self.send_raw_firmware(
                                        f'ABS:{i+1},{target_q4[i]:.3f},{nudge_rpm:.2f},{nudge_acc:.2f}'
                                    )
                        stable_since = None
                        time.sleep(0.20)
                    else:
                        break
            else:
                stable_since = None

            time.sleep(0.05)

        if not quiet:
            s = self.get_telemetry_snapshot()
            q_curr = s['deg']
            res = [round(target_q4[i] - q_curr[i], 2) if mask[i] else 0.0 for i in range(4)]
            print(
                f"\n⚠️ Asentamiento incompleto | Objetivo: {[round(a, 2) for a in target_q4]}° | "
                f"Encoder: {[round(a, 2) for a in q_curr]}° | Error: {res}°"
            )
            print('   Revisa estado de stall (info / unlock), habilitación (en) o corriente (curr).')
        return False

    def _start_settle_monitor(
        self,
        target_q4: list[float],
        rpm: float,
        accel: float,
        active_mask: list[bool] = None,
        use_joint_topic: bool = True,
        timeout_s: float = 14.0,
    ):
        self.traj_cancel.clear()

        def worker():
            self._settle_to_target(
                target_q4=target_q4,
                rpm=rpm,
                accel=accel,
                active_mask=active_mask,
                use_joint_topic=use_joint_topic,
                timeout_s=timeout_s,
            )

        self.traj_thread = threading.Thread(target=worker, daemon=True)
        self.traj_thread.start()

    # =====================================================================
    # GENERADOR DE TRAYECTORIAS SUAVES (MINIMUM-JERK + LÍMITE POR EJE)
    # =====================================================================
    def _build_smooth_trajectory(
        self,
        sample_pose_fn,
        dist_mm: float,
        d_phi_deg: float,
        q_curr: list[float],
    ):
        prof = SPEED_PROFILES[self.speed_mode]
        speed_mm_s = prof['cart_mm_s']
        dt = TRAJ_DT_SEC

        # Velocidad pico de s(u) = 10u³ - 15u⁴ + 6u⁵ es 1.875 * L / T
        duration = max(
            (dist_mm * 1.875) / speed_mm_s,
            (d_phi_deg * 1.875) / 30.0,
            0.35,
        )

        # Velocidad máxima permitida por eje según perfil (protege especialmente M2 60:1)
        scale = {'lento': 0.50, 'medio': 0.80, 'rapido': 1.00}.get(self.speed_mode, 0.80)
        allowed_rpm = [lim * scale for lim in MAX_SAFE_JOINT_RPM]

        for attempt in range(2):
            steps = max(6, min(600, int(math.ceil(duration / dt))))
            waypoints_q = []
            ref_q = list(q_curr)
            max_ratio = 0.0

            for step in range(1, steps + 1):
                u = step / steps
                s = (u ** 3) * (10.0 + u * (-15.0 + 6.0 * u))
                x, y, z, ph = sample_pose_fn(s)
                sol = self._select_closest_solution(float(x), float(y), float(z), float(ph), ref_q)
                if sol is None:
                    return None, (
                        f'tramo inválido en paso {step}/{steps} ({x:.1f}, {y:.1f}, {z:.1f}) mm.'
                    )
                q_next = sol['angles_deg']
                for i in range(4):
                    req_rpm_i = (abs(q_next[i] - ref_q[i]) / dt) / 6.0
                    ratio_i = req_rpm_i / max(allowed_rpm[i], 0.2)
                    if ratio_i > max_ratio:
                        max_ratio = ratio_i
                waypoints_q.append(q_next)
                ref_q = q_next

            if max_ratio <= 1.05 or attempt == 1:
                if max_ratio > 1.4:
                    print(
                        f'⚠️ Zona cercana a singularidad (relación vel {max_ratio:.1f}x); '
                        f'se mantendrá velocidad suavizada.'
                    )
                return waypoints_q, f'{steps} pasos | {duration:.2f} s'

            # Estira el tiempo total para que ningún motor sature ni pierda pasos
            duration = min(duration * max_ratio * 1.08, 30.0)

        return None, 'No se pudo generar una trayectoria válida.'

    def _start_trajectory_stream(self, waypoints_q: list[list[float]], dt: float, start_q: list[float]):
        self.traj_cancel.clear()
        prof = SPEED_PROFILES[self.speed_mode]
        rpm_cap = min(prof['joint_rpm'] * 1.35, 6.5)
        # Aceleración moderada para evitar golpes de torque y vibración en 0xF5
        stream_accel = prof['joint_accel'] * 1.10
        self.last_motion_was_raw = False

        def worker():
            prev_q = list(start_q)
            last_sent_q = list(start_q)
            smooth_rpm = max(0.8, prof['joint_rpm'] * 0.45)
            next_tick = time.monotonic()
            total = len(waypoints_q)

            for idx, q_step in enumerate(waypoints_q):
                if self.traj_cancel.is_set() or not rclpy.ok():
                    return

                is_last = (idx == total - 1)
                max_dq_step = max(abs(q_step[i] - prev_q[i]) for i in range(4))
                max_dq_sent = max(abs(q_step[i] - last_sent_q[i]) for i in range(4))

                # Evita emitir micro-pasos dentro de la banda muerta del firmware (0.05°)
                if not is_last and max_dq_sent < MIN_STEP_SEND_DEG:
                    prev_q = q_step
                    next_tick += dt
                    sleep_s = next_tick - time.monotonic()
                    if sleep_s > 0.0:
                        time.sleep(sleep_s)
                    continue

                # Lazo de ritmo con encoder real: evita que el objetivo se escape y cause tirones
                snap = self.get_telemetry_snapshot()
                if snap['has_fb'] and snap['age_s'] <= TELEMETRY_STALE_SEC:
                    lag = max(abs(prev_q[i] - snap['deg'][i]) for i in range(4))
                    if lag > TRACKING_ABORT_DEG:
                        self.send_raw_firmware('STOP')
                        print(
                            f'\n🛑 Trayectoria abortada: retraso excesivo de seguimiento ({lag:.2f}°). '
                            f'Posible sobrecarga o stall; verifica con info/unlock.'
                        )
                        return
                    if lag > TRACKING_PACE_DEG:
                        pace_t0 = time.monotonic()
                        while (time.monotonic() - pace_t0) < 0.20:
                            if self.traj_cancel.is_set() or not rclpy.ok():
                                return
                            s_now = self.get_telemetry_snapshot()
                            if max(abs(prev_q[i] - s_now['deg'][i]) for i in range(4)) <= TRACKING_PACE_DEG:
                                break
                            time.sleep(0.02)
                        next_tick = time.monotonic()

                # Empareja RPM al desplazamiento real del intervalo (elimina frenados entre pasos)
                req_rpm = ((max_dq_step / dt) / 6.0) * 1.12
                target_rpm = max(0.5, min(req_rpm, rpm_cap))
                smooth_rpm = (0.65 * smooth_rpm) + (0.35 * target_rpm)

                self.publish_joints(q_step, rpm=smooth_rpm, accel=stream_accel)
                prev_q = q_step
                last_sent_q = q_step

                next_tick += dt
                sleep_s = next_tick - time.monotonic()
                if sleep_s > 0.0:
                    time.sleep(sleep_s)

            # Cierre final suave + confirmación de llegada por encoder
            if not self.traj_cancel.is_set() and rclpy.ok():
                self.publish_joints(waypoints_q[-1], rpm=prof['joint_rpm'], accel=prof['joint_accel'])
                self._settle_to_target(
                    target_q4=waypoints_q[-1],
                    rpm=prof['joint_rpm'],
                    accel=prof['joint_accel'],
                    use_joint_topic=True,
                )

        self.traj_thread = threading.Thread(target=worker, daemon=True)
        self.traj_thread.start()

    # =====================================================================
    # MOVIMIENTOS: MOVEJ, MOVEJ_Q, MOVEL, MOVEZ, MOVEC Y MOTOR INDIVIDUAL
    # =====================================================================
    def _dispatch_joint_target(
        self,
        q4_deg: list[float],
        rpm: float,
        accel: float,
        force_abs_sync: bool = False,
    ):
        # Si se mueve mucho M2 (60:1), limita las RPM para evitar sobrecarga/pérdida de pasos
        q_curr = self.get_current_joints()
        safe_rpm = min(rpm, MAX_SAFE_JOINT_RPM[1]) if abs(q4_deg[1] - q_curr[1]) > 2.0 else rpm
        self.publish_joints(q4_deg, safe_rpm, accel)
        if (self.last_motion_was_raw or force_abs_sync) and self.get_telemetry_snapshot()['has_fb']:
            # Reenvía un ligero pulso por /joint_commands si hubo movimientos crudos previos
            time.sleep(0.02)
            self.publish_joints(q4_deg, safe_rpm, accel)
        self.last_motion_was_raw = False
        return safe_rpm

    def execute_movej_cart(self, x: float, y: float, z: float, phi: float = 0.0):
        self.cancel_active_trajectory()
        if not self._check_telemetry_health(block_if_stale=True):
            return

        ref_q = self.get_current_joints()
        elegida = self._select_closest_solution(x, y, z, phi, ref_q)
        if elegida is None:
            print(f'❌ MOVEJ rechazado: ({x}, {y}, {z}) mm, phi={phi}° fuera de límites o alcance.')
            return

        prof = SPEED_PROFILES[self.speed_mode]
        q_target = elegida['angles_deg']
        used_rpm = self._dispatch_joint_target(q_target, prof['joint_rpm'], prof['joint_accel'])
        print(
            f"🚀 MOVEJ [{self.speed_mode.upper()} | {used_rpm:.1f} RPM] -> "
            f"{[round(a, 2) for a in q_target]}° ({elegida['label']})"
        )
        self._start_settle_monitor(q_target, used_rpm, prof['joint_accel'], use_joint_topic=True)

    def execute_movej_joints(self, q4_deg: list[float], force_abs_sync: bool = False):
        self.cancel_active_trajectory()
        if not self._check_telemetry_health(block_if_stale=False):
            return

        ok, msg = self.kin.check_limits(q4_deg)
        if not ok:
            print(f'❌ MOVEJ_Q rechazado: {msg}')
            return

        prof = SPEED_PROFILES[self.speed_mode]
        used_rpm = self._dispatch_joint_target(
            q4_deg,
            prof['joint_rpm'],
            prof['joint_accel'],
            force_abs_sync=force_abs_sync,
        )
        xyz = self.kin.get_tcp_pose(q4_deg)
        print(
            f"🚀 MOVEJ_Q [{self.speed_mode.upper()} | {used_rpm:.1f} RPM] -> "
            f"{[round(a, 2) for a in q4_deg]}° | TCP=({xyz[0]:.1f}, {xyz[1]:.1f}, {xyz[2]:.1f}) mm"
        )
        self._start_settle_monitor(q4_deg, used_rpm, prof['joint_accel'], use_joint_topic=True)

    def execute_movel(self, x1: float, y1: float, z1: float, phi1: float = None):
        self.cancel_active_trajectory()
        if not self._check_telemetry_health(block_if_stale=True):
            return

        q_curr = self.get_current_joints()
        x0, y0, z0, phi0 = self.kin.get_tcp_pose(q_curr)
        if phi1 is None:
            phi1 = phi0

        p0 = np.array([x0, y0, z0], dtype=float)
        p1 = np.array([x1, y1, z1], dtype=float)
        dist = float(np.linalg.norm(p1 - p0))
        d_phi = abs(phi1 - phi0)

        if dist < 0.2 and d_phi < 0.2:
            print('ℹ️ El TCP ya se encuentra en el punto destino.')
            return

        def sample_line(s: float):
            pt = p0 + s * (p1 - p0)
            ph = phi0 + s * (phi1 - phi0)
            return pt[0], pt[1], pt[2], ph

        waypoints_q, info = self._build_smooth_trajectory(sample_line, dist, d_phi, q_curr)
        if waypoints_q is None:
            print(f'❌ MOVEL abortado antes de iniciar: {info}')
            return

        print(
            f"📏 MOVEL [{self.speed_mode.upper()} | S-curve]: "
            f"({x0:.1f},{y0:.1f},{z0:.1f}) -> ({x1:.1f},{y1:.1f},{z1:.1f}) mm ({info})..."
        )
        self._start_trajectory_stream(waypoints_q, TRAJ_DT_SEC, start_q=q_curr)

    def execute_movez(self, z_val: float, relative: bool = True, phi1: float = None):
        self.cancel_active_trajectory()
        if not self._check_telemetry_health(block_if_stale=True):
            return

        q_curr = self.get_current_joints()
        x0, y0, z0, phi0 = self.kin.get_tcp_pose(q_curr)
        z_target = (z0 + z_val) if relative else z_val
        phi_target = phi0 if phi1 is None else phi1
        etiqueta = f'{z_val:+.1f} mm' if relative else f'Z={z_target:.1f} mm'
        print(
            f'↕️ MOVEZ ({etiqueta}) manteniendo X={x0:.1f} mm, Y={y0:.1f} mm, '
            f'phi={phi_target:.1f}°'
        )
        self.execute_movel(x0, y0, z_target, phi_target)

    def execute_movec(
        self,
        xv: float, yv: float, zv: float,
        xe: float, ye: float, ze: float,
        phi_end: float = None,
    ):
        self.cancel_active_trajectory()
        if not self._check_telemetry_health(block_if_stale=True):
            return

        q_curr = self.get_current_joints()
        x0, y0, z0, phi0 = self.kin.get_tcp_pose(q_curr)
        if phi_end is None:
            phi_end = phi0

        p1 = np.array([x0, y0, z0], dtype=float)
        p2 = np.array([xv, yv, zv], dtype=float)
        p3 = np.array([xe, ye, ze], dtype=float)

        u = p2 - p1
        v = p3 - p1
        norm_u = float(np.linalg.norm(u))
        w = np.cross(u, v)
        norm_w = float(np.linalg.norm(w))

        if norm_u < 1.0 or norm_w < 1e-3:
            print('❌ MOVEC inválido: los 3 puntos son colineales o están demasiado cerca.')
            return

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
        d_phi = abs(phi_end - phi0)

        def sample_arc(s: float):
            ang = a1 + s * sweep
            pt = center + radius * math.cos(ang) * ex + radius * math.sin(ang) * ey
            ph = phi0 + s * (phi_end - phi0)
            return pt[0], pt[1], pt[2], ph

        waypoints_q, info = self._build_smooth_trajectory(sample_arc, arc_len, d_phi, q_curr)
        if waypoints_q is None:
            print(f'❌ MOVEC abortado antes de iniciar: {info}')
            return

        print(
            f"🔄 MOVEC [{self.speed_mode.upper()} | S-curve | R={radius:.1f} mm | L={arc_len:.1f} mm]: "
            f"({info})..."
        )
        self._start_trajectory_stream(waypoints_q, TRAJ_DT_SEC, start_q=q_curr)

    def execute_single_motor(self, motor_id: int, mode: str, value: float = 0.0):
        if motor_id < 1 or motor_id > 4:
            print('❌ ID de motor inválido. Usa M1, M2, M3 o M4.')
            return

        self.cancel_active_trajectory()
        prof = SPEED_PROFILES[self.speed_mode]
        idx = motor_id - 1
        rpm = min(prof['joint_rpm'], MAX_SAFE_JOINT_RPM[idx])
        accel = prof['joint_accel']

        if mode == 'stop':
            self.send_raw_firmware(f'STOP:{motor_id}')
            print(f'🛑 Parada enviada a M{motor_id}.')
            return

        if mode == 'vel':
            signed_rpm = math.copysign(rpm, value) if value != 0.0 else 0.0
            self.send_raw_firmware(f'VEL:{motor_id},{signed_rpm:.2f},{accel:.2f}')
            self.last_motion_was_raw = True
            print(f'⚙️ M{motor_id} velocidad continua: {signed_rpm:.2f} RPM (acel {accel} °/s²).')
            return

        if mode == 'rel_raw':
            # Bypass explícito sin chequeo de límites (solo para alineación inicial a 0°)
            self.send_raw_firmware(f'REL:{motor_id},{value:.3f},{rpm:.2f},{accel:.2f}')
            self.last_motion_was_raw = True
            print(f'⚠️ M{motor_id} (REL_RAW sin límites) -> {value:+.2f}°')
            return

        if mode not in ('abs', 'rel'):
            print('❌ Modo de motor no reconocido. Usa: abs, rel, rel_raw, vel o stop.')
            return

        if mode == 'rel':
            # Exige reposo real antes de aplicar REL para no apilar derivas en 0xF4
            if not self._wait_until_stationary(timeout_s=1.5):
                print(f'⚠️ M{motor_id} aún está en movimiento; espera a que se detenga antes de otro REL.')
                return

        q_curr = self.get_current_joints()
        target_q = list(q_curr)
        target_q[idx] = value if mode == 'abs' else (q_curr[idx] + value)

        ok, msg = self.kin.check_limits(target_q)
        if not ok:
            print(f'❌ Movimiento M{motor_id} rechazado por seguridad: {msg}')
            return

        if mode == 'abs':
            self.send_raw_firmware(f'ABS:{motor_id},{value:.3f},{rpm:.2f},{accel:.2f}')
            print(
                f"🦾 M{motor_id} (ABS) [{self.speed_mode.upper()} | {rpm:.1f} RPM] -> "
                f"{value:.2f}°"
            )
            self.last_motion_was_raw = True
            mask = [i == idx for i in range(4)]
            self._start_settle_monitor(target_q, rpm, accel, active_mask=mask, use_joint_topic=False)
        else:
            self.send_raw_firmware(f'REL:{motor_id},{value:.3f},{rpm:.2f},{accel:.2f}')
            print(
                f"🦾 M{motor_id} (REL) [{self.speed_mode.upper()} | {rpm:.1f} RPM] -> "
                f"{value:+.2f}° (objetivo ~{target_q[idx]:.2f}°)"
            )
            self.last_motion_was_raw = True

    # =====================================================================
    # CALIBRACIÓN SINCRONIZADA Y AUDITORÍA DE REPETIBILIDAD EN CERO
    # =====================================================================
    def execute_cal_zero(self):
        self.cancel_active_trajectory()
        print('🧭 Iniciando calibración sincronizada de 0° (Driver MKS 0x92 + ESP32 NVS)...')

        if not self._wait_until_stationary(timeout_s=2.0):
            print('❌ Calibración abortada: el brazo aún se mueve o /joint_states está caído.')
            return

        # 1. Limpia offsets previos en RAM/NVS
        self.send_raw_firmware('OFFSETS:0,0,0,0')
        time.sleep(0.12)

        # 2. Fija 0x92 en todos los drivers MKS y espera escritura en su Flash interna
        self.send_raw_firmware('ZERO')
        time.sleep(0.45)

        # 3. Sincroniza huella magnética 0x30 en la ESP32 y persiste en NVS
        self.send_raw_firmware('CAL_POSE:0,0,0,0')
        time.sleep(0.25)
        self.send_raw_firmware('NVS_SAVE')
        time.sleep(0.25)

        with self.state_lock:
            self.jump_detected = [False, False, False, False]
        self.last_motion_was_raw = True

        snap = self.get_telemetry_snapshot()
        q = snap['deg']
        max_err = max(abs(a) for a in q)
        if max_err <= 0.10:
            print(f"✅ Cero sincronizado correctamente | Encoder actual: {[round(a, 2) for a in q]}°")
        else:
            print(
                f"⚠️ Calibración enviada, pero /joint_states reporta {[round(a, 2) for a in q]}°. "
                f"Ejecuta 'nvs_info' y 'pos' en 1 s para confirmar."
            )

    def execute_check_zero(self):
        """Retorna a [0, 0, 0, 0]° en velocidad controlada y reporta métricas para comparar con sensores externos."""
        self.cancel_active_trajectory()
        if not self._check_telemetry_health(block_if_stale=True):
            return

        prof = SPEED_PROFILES[self.speed_mode]
        target = [0.0, 0.0, 0.0, 0.0]
        print('🔎 Retornando a 0° para auditoría de repetibilidad...')
        used_rpm = self._dispatch_joint_target(target, prof['joint_rpm'], prof['joint_accel'], force_abs_sync=True)

        self.traj_cancel.clear()

        def worker():
            self._settle_to_target(target, used_rpm, prof['joint_accel'], use_joint_topic=True, quiet=False)
            snap = self.get_telemetry_snapshot()
            q = snap['deg']
            eff = snap['effort_a']
            jumps = [f'M{i+1}' for i, j in enumerate(snap['jumps']) if j]
            x, y, z, phi = self.kin.get_tcp_pose(q)
            print('\n--- AUDITORÍA EN CERO (CONTROLADOR VS SENSORES EXTERNOS) ---')
            for i in range(4):
                print(f"  M{i+1}: encoder={q[i]:+7.3f}° | error={-q[i]:+6.3f}° | corriente={eff[i]:.2f} A")
            print(f"  TCP estimado : ({x:.2f}, {y:.2f}, {z:.2f}) mm | phi={phi:.2f}°")
            print(f"  Saltos 24V/MKS detectados: {jumps if jumps else 'Ninguno'}")
            print('------------------------------------------------------------')

        self.traj_thread = threading.Thread(target=worker, daemon=True)
        self.traj_thread.start()

    # =====================================================================
    # INTÉRPRETE DE COMANDOS (INTERACTIVO Y POR TÓPICO /motion_cmd)
    # =====================================================================
    def motion_topic_callback(self, msg: String):
        self.process_command(msg.data)

    def process_command(self, raw: str) -> bool:
        line = raw.strip()
        if not line:
            return True

        parts = line.replace(',', ' ').split()
        cmd = parts[0].lower()

        if cmd in ('salir', 'exit', 'q'):
            return False

        # --- Parada de emergencia ---
        if cmd in ('stop', 's'):
            self.cancel_active_trajectory()
            self.send_raw_firmware('STOP')
            print('🛑 PARADA DE EMERGENCIA GLOBAL (motores + bomba de vacío).')
            return True

        # --- Selección de velocidad ---
        if cmd in ('vel', 'velocidad', 'speed'):
            if len(parts) >= 2 and parts[1].lower() in SPEED_PROFILES:
                self.speed_mode = parts[1].lower()
                p = SPEED_PROFILES[self.speed_mode]
                print(
                    f"⚡ Perfil de velocidad: {self.speed_mode.upper()} "
                    f"({p['joint_rpm']} RPM articular | {p['cart_mm_s']:.0f} mm/s cartesiano)"
                )
            else:
                print('Uso: vel <lento|medio|rapido>')
            return True

        # --- Estado actual ---
        if cmd in ('pos', 'estado', 'status'):
            snap = self.get_telemetry_snapshot()
            q = snap['deg']
            x, y, z, phi = self.kin.get_tcp_pose(q)
            fb_txt = f"OK ({snap['age_s']*1000:.0f} ms)" if snap['has_fb'] else 'SIN FEEDBACK'
            if snap['has_fb'] and snap['age_s'] > TELEMETRY_STALE_SEC:
                fb_txt = f"⚠️ CONGELADO ({snap['age_s']:.1f} s)"
            print(
                f"📍 Articulaciones: {[round(a, 2) for a in q]}° | "
                f"TCP: ({x:.1f}, {y:.1f}, {z:.1f}) mm, phi={phi:.1f}° | "
                f"Vel: {self.speed_mode} | FB: {fb_txt}"
            )
            return True

        # --- MOVEJ (cartesiano con IK) ---
        if cmd == 'movej':
            if len(parts) < 4:
                print('Uso: movej <x_mm> <y_mm> <z_mm> [phi_deg]')
                return True
            x, y, z = float(parts[1]), float(parts[2]), float(parts[3])
            phi = float(parts[4]) if len(parts) >= 5 else 0.0
            self.execute_movej_cart(x, y, z, phi)
            return True

        # --- MOVEJ_Q (articular directo) ---
        if cmd == 'movej_q':
            if len(parts) < 5:
                print('Uso: movej_q <q1_deg> <q2_deg> <q3_deg> <q4_deg>')
                return True
            self.execute_movej_joints([float(parts[i]) for i in range(1, 5)])
            return True

        # --- MOVEL (interpolación lineal cartesiana suave) ---
        if cmd == 'movel':
            if len(parts) < 4:
                print('Uso: movel <x_mm> <y_mm> <z_mm> [phi_deg]')
                return True
            x, y, z = float(parts[1]), float(parts[2]), float(parts[3])
            phi = float(parts[4]) if len(parts) >= 5 else None
            self.execute_movel(x, y, z, phi)
            return True

        # --- MOVEZ (desplazamiento vertical recto en Z manteniendo X, Y) ---
        if cmd == 'movez':
            if len(parts) < 2:
                print('Uso: movez <dz_mm> [phi_deg]  |  movez abs <z_mm> [phi_deg]')
                return True
            if parts[1].lower() == 'abs':
                if len(parts) < 3:
                    print('Uso: movez abs <z_mm> [phi_deg]')
                    return True
                z_abs = float(parts[2])
                phi = float(parts[3]) if len(parts) >= 4 else None
                self.execute_movez(z_abs, relative=False, phi1=phi)
            else:
                dz = float(parts[1])
                phi = float(parts[2]) if len(parts) >= 3 else None
                self.execute_movez(dz, relative=True, phi1=phi)
            return True

        # --- MOVEC (interpolación circular 3D suave) ---
        if cmd == 'movec':
            if len(parts) < 7:
                print('Uso: movec <x_via> <y_via> <z_via> <x_fin> <y_fin> <z_fin> [phi_fin]')
                return True
            xv, yv, zv = float(parts[1]), float(parts[2]), float(parts[3])
            xe, ye, ze = float(parts[4]), float(parts[5]), float(parts[6])
            phi_e = float(parts[7]) if len(parts) >= 8 else None
            self.execute_movec(xv, yv, zv, xe, ye, ze, phi_e)
            return True

        # --- Control individual por motor ---
        if cmd in ('m1', 'm2', 'm3', 'm4'):
            mid = int(cmd[1])
            if len(parts) < 2:
                print(f'Uso: m{mid} <abs|rel|rel_raw|vel|stop> [valor]')
                return True
            sub = parts[1].lower()
            val = float(parts[2]) if len(parts) >= 3 else 0.0
            self.execute_single_motor(mid, sub, val)
            return True

        # --- Poses de Home del firmware ESP32 y auditoría ---
        if cmd == 'home':
            self.cancel_active_trajectory()
            self.send_raw_firmware('HOME')
            self.last_motion_was_raw = True
            print('🏠 Ejecutando pose HOME de trabajo en ESP32...')
            return True

        if cmd == 'homezero':
            self.execute_movej_joints([0.0, 0.0, 0.0, 0.0], force_abs_sync=True)
            return True

        if cmd == 'homezero_fw':
            self.cancel_active_trajectory()
            self.send_raw_firmware('HOMEZERO')
            self.last_motion_was_raw = True
            print('🏠 Enviado HOMEZERO limpio al firmware ESP32...')
            return True

        if cmd == 'check_zero':
            self.execute_check_zero()
            return True

        if cmd in ('reposo', 'home_rest'):
            self.cancel_active_trajectory()
            self.send_raw_firmware('HOME_REST')
            self.last_motion_was_raw = True
            print('🛌 Ejecutando pose de reposo HOME_REST en ESP32...')
            return True

        if cmd == 'set_home':
            if len(parts) >= 5:
                self.send_raw_firmware(f'SET_HOME:{parts[1]},{parts[2]},{parts[3]},{parts[4]}')
            else:
                self.send_raw_firmware('SET_HOME')
            return True

        if cmd == 'set_reposo':
            if len(parts) >= 5:
                self.send_raw_firmware(f'SET_REPOSO:{parts[1]},{parts[2]},{parts[3]},{parts[4]}')
            else:
                self.send_raw_firmware('SET_REPOSO')
            return True

        # --- Calibración, Offsets y NVS del firmware ESP32 ---
        if cmd == 'cal_zero':
            self.execute_cal_zero()
            return True

        if cmd == 'cal_pose':
            if len(parts) < 5:
                print('Uso: cal_pose <q1> <q2> <q3> <q4>  (ej: cal_pose 0 0 0 0)')
                return True
            if not self._wait_until_stationary(timeout_s=1.5):
                print('⚠️ Espera a que el robot esté quieto antes de calibrar.')
                return True
            self.send_raw_firmware(f'CAL_POSE:{parts[1]},{parts[2]},{parts[3]},{parts[4]}')
            with self.state_lock:
                self.jump_detected = [False, False, False, False]
            self.last_motion_was_raw = True
            print(f'🧭 Calibrando encoder magnético + NVS en ({parts[1]}, {parts[2]}, {parts[3]}, {parts[4]})°...')
            return True

        if cmd == 'zero':
            if not self._wait_until_stationary(timeout_s=1.5):
                print('⚠️ Espera a que el robot esté quieto antes de fijar ZERO.')
                return True
            if len(parts) >= 2:
                self.send_raw_firmware(f'ZERO:{int(parts[1])}')
            else:
                self.send_raw_firmware('ZERO')
            self.last_motion_was_raw = True
            print('0️⃣ Cero 0x92 enviado al driver (espera ~0.4 s antes de mover o ejecutar cal_pose).')
            return True

        if cmd == 'offset' and len(parts) >= 3:
            self.send_raw_firmware(f'OFFSET:{int(parts[1])},{float(parts[2])}')
            return True

        if cmd == 'offsets' and len(parts) >= 5:
            self.send_raw_firmware(f'OFFSETS:{parts[1]},{parts[2]},{parts[3]},{parts[4]}')
            return True

        if cmd == 'nvs_save':
            self.send_raw_firmware('NVS_SAVE')
            print('💾 Posiciones guardadas en Flash NVS.')
            return True

        if cmd == 'nvs_info':
            self.send_raw_firmware('NVS_INFO')
            return True

        if cmd == 'auto_align' and len(parts) >= 2:
            self.send_raw_firmware(f'AUTO_ALIGN:{int(parts[1])}')
            return True

        # --- Hardware, protecciones y bomba de vacío ---
        if cmd == 'en' and len(parts) >= 3:
            self.send_raw_firmware(f'EN:{int(parts[1])},{int(parts[2])}')
            return True

        if cmd == 'unlock' and len(parts) >= 2:
            self.send_raw_firmware(f'UNLOCK:{int(parts[1])}')
            return True

        if cmd == 'curr' and len(parts) >= 3:
            self.send_raw_firmware(f'CURR:{int(parts[1])},{int(parts[2])}')
            return True

        if cmd == 'limits' and len(parts) >= 4:
            self.send_raw_firmware(f'LIMITS:{int(parts[1])},{float(parts[2])},{float(parts[3])}')
            return True

        if cmd == 'info':
            for q_cmd in ('HOME_INFO', 'LIMITS_INFO', 'MOTION_INFO', 'HW_INFO', 'NVS_INFO'):
                self.send_raw_firmware(q_cmd)
                time.sleep(0.03)
            return True

        if cmd in ('vacio', 'vacuum', 'tool'):
            if len(parts) < 2:
                print('Uso: vacio <0..100 | on | off>')
                return True
            arg = parts[1].lower()
            pct = 100.0 if arg == 'on' else (0.0 if arg == 'off' else float(arg))
            self.send_raw_firmware(f'TOOL:{pct:.1f}')
            print(f'💨 Bomba de vacío al {pct:.1f}%')
            return True

        if cmd in ('ayuda', 'help'):
            print_help()
            return True

        print(f"❓ Comando no reconocido: '{line}'. Escribe 'ayuda' para ver la lista.")
        return True


def print_help():
    print("""
==================== COMANDOS JAEGER-C5 (4 GDL + ESP32) ====================
VELOCIDAD Y ESTADO:
  vel <lento|medio|rapido>               -> Cambia perfil de velocidad
  pos                                    -> Muestra ángulos, TCP y estado de telemetría
  check_zero                             -> Retorna a 0° con asentamiento fino y auditoría
  stop                                   -> Parada de emergencia global

TRAYECTORIAS CINEMÁTICAS (CURVA S MINIMUM-JERK):
  movej <x> <y> <z> [phi]                -> Movimiento punto a punto (IK)
  movej_q <q1> <q2> <q3> <q4>            -> Movimiento articular directo (°)
  movel <x> <y> <z> [phi]                -> Trayectoria lineal cartesiana suavizada
  movez <dz_mm> [phi]                    -> Desplazamiento vertical relativo en Z (recto)
  movez abs <z_mm> [phi]                 -> Desplazamiento vertical absoluto en Z (recto)
  movec <xv> <yv> <zv> <xf> <yf> <zf> [phi] -> Arco circular suavizado por punto vía hasta final

MOTOR INDIVIDUAL (M1..M4):
  m<1..4> abs <ang>                      -> Ángulo absoluto de un solo eje (°) con límites
  m<1..4> rel <delta>                    -> Incremento relativo de un solo eje (°) en reposo
  m<1..4> rel_raw <delta>                -> Incremento relativo sin límites (alineación inicial)
  m<1..4> vel <1|-1|0>                   -> Giro continuo a velocidad del perfil (0 detiene)
  m<1..4> stop                           -> Detiene ese motor

POSES HOME, CALIBRACIÓN Y NVS (ESP32):
  home | homezero | homezero_fw | reposo -> Poses guardadas / retorno verificado a 0°
  cal_zero                               -> Calibración sincronizada: OFFSETS=0 -> ZERO -> CAL_POSE -> NVS
  cal_pose <q1> <q2> <q3> <q4>           -> Calibra cero magnético 0x30 + NVS en postura conocida
  zero [id]                              -> Fija 0.0° (0x92) en driver
  offset <id> <deg> | offsets o1..o4     -> Ajusta offsets angulares en NVS
  nvs_save | nvs_info | auto_align <0|1> -> Gestión de memoria Flash NVS

HARDWARE Y BOMBA DE VACÍO:
  vacio <0..100|on|off>                  -> Controla potencia de bomba de vacío
  en <id> <0|1> | unlock <id>            -> Habilita eje o libera protección stall
  curr <id> <mA> | limits <id> <min> <max> | info -> Ajustes y diagnóstico ESP32
============================================================================
""")


def main(args=None):
    rclpy.init(args=args)
    node = JaegerCommander()

    spin_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin_thread.start()

    print_help()
    try:
        while rclpy.ok():
            raw = input(f'Jaeger [{node.speed_mode}] > ')
            try:
                if not node.process_command(raw):
                    break
            except ValueError:
                print('⚠️ Error de formato: verifica que los parámetros numéricos sean válidos.')
    except (KeyboardInterrupt, EOFError):
        pass
    finally:
        node.cancel_active_trajectory()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
