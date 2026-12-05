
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
    'medio':  {'joint_rpm': 4.0, 'joint_accel': 15.0, 'cart_mm_s': 60.0},
    'rapido': {'joint_rpm': 7.0, 'joint_accel': 30.0, 'cart_mm_s': 110.0},
}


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
        self.declare_parameter('directions', [1.0, -1.0, -1.0, -1.0])
        self.declare_parameter('limits_min_deg', [-150.0, -60.0, -150.0, -120.0])
        self.declare_parameter('limits_max_deg', [150.0, 135.0, 140.0, 120.0])

        limits = list(zip(
            self.get_parameter('limits_min_deg').value,
            self.get_parameter('limits_max_deg').value,
        ))

        self.kin = JaegerKinematic4DOF(
            l1=self.get_parameter('l1').value,
            l2=self.get_parameter('l2').value,
            l3=self.get_parameter('l3').value,
            l_tool=self.get_parameter('l_tool').value,
            w1=self.get_parameter('w1').value,
            w2=self.get_parameter('w2').value,
            w3=self.get_parameter('w3').value,
            w_tool=self.get_parameter('w_tool').value,
            offsets_deg=self.get_parameter('offsets_deg').value,
            directions=self.get_parameter('directions').value,
            limits_deg=limits,
        )

        self.active_joints = ['joint_1', 'joint_2', 'joint_3', 'joint_4']
        self.all_joints = ['joint_1', 'joint_2', 'joint_3', 'joint_4', 'joint_5']

        self.state_lock = threading.Lock()
        self.current_deg = [0.0, 0.0, 0.0, 0.0]
        self.has_joint_feedback = False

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

    def state_callback(self, msg: JointState):
        if not msg.name:
            return
        mapping = dict(zip(msg.name, msg.position))
        with self.state_lock:
            for i, name in enumerate(self.active_joints):
                if name in mapping:
                    self.current_deg[i] = math.degrees(mapping[name])
            self.has_joint_feedback = True

    def get_current_joints(self) -> list[float]:
        with self.state_lock:
            return list(self.current_deg)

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
            self.traj_thread.join(timeout=0.5)

    def _select_closest_solution(self, x: float, y: float, z: float, phi: float, ref_q: list[float]):
        ok, sols = self.kin.inverse_kinematics(x, y, z, phi, only_valid=True)
        if not ok:
            return None
        return min(
            sols,
            key=lambda s: np.linalg.norm(np.array(s['angles_deg']) - np.array(ref_q)),
        )

    # =====================================================================
    # MOVIMIENTOS: MOVEJ, MOVEL, MOVEC Y MOTOR INDIVIDUAL
    # =====================================================================
    def execute_movej_cart(self, x: float, y: float, z: float, phi: float = 0.0):
        self.cancel_active_trajectory()
        ref_q = self.get_current_joints()
        elegida = self._select_closest_solution(x, y, z, phi, ref_q)
        if elegida is None:
            print(f'❌ MOVEJ rechazado: ({x}, {y}, {z}) mm, phi={phi}° fuera de límites o alcance.')
            return

        prof = SPEED_PROFILES[self.speed_mode]
        q_target = elegida['angles_deg']
        self.publish_joints(q_target, prof['joint_rpm'], prof['joint_accel'])
        print(
            f"🚀 MOVEJ [{self.speed_mode.upper()} | {prof['joint_rpm']} RPM] -> "
            f"{[round(a, 2) for a in q_target]}° ({elegida['label']})"
        )

    def execute_movej_joints(self, q4_deg: list[float]):
        self.cancel_active_trajectory()
        ok, msg = self.kin.check_limits(q4_deg)
        if not ok:
            print(f'❌ MOVEJ_Q rechazado: {msg}')
            return

        prof = SPEED_PROFILES[self.speed_mode]
        self.publish_joints(q4_deg, prof['joint_rpm'], prof['joint_accel'])
        xyz = self.kin.get_tcp_pose(q4_deg)
        print(
            f"🚀 MOVEJ_Q [{self.speed_mode.upper()} | {prof['joint_rpm']} RPM] -> "
            f"{[round(a, 2) for a in q4_deg]}° | TCP=({xyz[0]:.1f}, {xyz[1]:.1f}, {xyz[2]:.1f}) mm"
        )

    def execute_movel(self, x1: float, y1: float, z1: float, phi1: float = None):
        self.cancel_active_trajectory()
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

        speed_mm_s = SPEED_PROFILES[self.speed_mode]['cart_mm_s']
        dt = 0.04  # 25 Hz
        duration = max(dist / speed_mm_s, d_phi / 30.0, dt)
        steps = max(2, int(math.ceil(duration / dt)))

        # Pre-validar toda la trayectoria lineal antes de mover un solo grado
        waypoints_q = []
        ref_q = list(q_curr)
        for step in range(1, steps + 1):
            s = step / steps
            pt = p0 + s * (p1 - p0)
            ph = phi0 + s * (phi1 - phi0)
            sol = self._select_closest_solution(float(pt[0]), float(pt[1]), float(pt[2]), float(ph), ref_q)
            if sol is None:
                print(
                    f'❌ MOVEL abortado antes de iniciar: tramo inválido en paso {step}/{steps} '
                    f'({pt[0]:.1f}, {pt[1]:.1f}, {pt[2]:.1f}) mm.'
                )
                return
            ref_q = sol['angles_deg']
            waypoints_q.append(ref_q)

        print(
            f"📏 MOVEL [{self.speed_mode.upper()} | {speed_mm_s:.0f} mm/s]: "
            f"({x0:.1f},{y0:.1f},{z0:.1f}) -> ({x1:.1f},{y1:.1f},{z1:.1f}) mm ({steps} pasos)..."
        )
        self._start_trajectory_stream(waypoints_q, dt)

    def execute_movec(
        self,
        xv: float, yv: float, zv: float,
        xe: float, ye: float, ze: float,
        phi_end: float = None,
    ):
        self.cancel_active_trajectory()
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
        speed_mm_s = SPEED_PROFILES[self.speed_mode]['cart_mm_s']
        dt = 0.04  # 25 Hz
        duration = max(arc_len / speed_mm_s, abs(phi_end - phi0) / 30.0, dt)
        steps = max(4, int(math.ceil(duration / dt)))

        # Pre-validar todo el arco circular antes de mover
        waypoints_q = []
        ref_q = list(q_curr)
        for step in range(1, steps + 1):
            s = step / steps
            ang = a1 + s * sweep
            pt = center + radius * math.cos(ang) * ex + radius * math.sin(ang) * ey
            ph = phi0 + s * (phi_end - phi0)
            sol = self._select_closest_solution(float(pt[0]), float(pt[1]), float(pt[2]), float(ph), ref_q)
            if sol is None:
                print(
                    f'❌ MOVEC abortado antes de iniciar: punto del arco fuera de límites en paso {step}/{steps} '
                    f'({pt[0]:.1f}, {pt[1]:.1f}, {pt[2]:.1f}) mm.'
                )
                return
            ref_q = sol['angles_deg']
            waypoints_q.append(ref_q)

        print(
            f"🔄 MOVEC [{self.speed_mode.upper()} | {speed_mm_s:.0f} mm/s | R={radius:.1f} mm | L={arc_len:.1f} mm]: "
            f"({steps} pasos)..."
        )
        self._start_trajectory_stream(waypoints_q, dt)

    def _start_trajectory_stream(self, waypoints_q: list[list[float]], dt: float):
        self.traj_cancel.clear()

        def worker():
            for q_step in waypoints_q:
                if self.traj_cancel.is_set() or not rclpy.ok():
                    return
                # Alta velocidad de seguimiento interno para evitar retraso entre pasos de 40 ms
                self.publish_joints(q_step, rpm=10.0, accel=45.0)
                time.sleep(dt)
            print('✅ Trayectoria completada.')

        self.traj_thread = threading.Thread(target=worker, daemon=True)
        self.traj_thread.start()

    def execute_single_motor(self, motor_id: int, mode: str, value: float = 0.0):
        if motor_id < 1 or motor_id > 4:
            print('❌ ID de motor inválido. Usa M1, M2, M3 o M4.')
            return

        self.cancel_active_trajectory()
        prof = SPEED_PROFILES[self.speed_mode]
        rpm = prof['joint_rpm']
        accel = prof['joint_accel']

        if mode == 'stop':
            self.send_raw_firmware(f'STOP:{motor_id}')
            print(f'🛑 Parada enviada a M{motor_id}.')
            return

        if mode == 'vel':
            # Velocidad continua directa en el driver MKS (0xF6)
            signed_rpm = math.copysign(rpm, value) if value != 0.0 else 0.0
            self.send_raw_firmware(f'VEL:{motor_id},{signed_rpm:.2f},{accel:.2f}')
            print(f'⚙️ M{motor_id} velocidad continua: {signed_rpm:.2f} RPM (acel {accel} °/s²).')
            return

        if mode == 'abs':
            # Posición absoluta directa en un solo motor (0xF5)
            self.send_raw_firmware(f'ABS:{motor_id},{value:.3f},{rpm:.2f},{accel:.2f}')
            print(
                f"🦾 M{motor_id} (ABS) [{self.speed_mode.upper()} | {rpm} RPM] -> "
                f"{value:.2f}°"
            )
            return

        if mode == 'rel':
            # Movimiento relativo directo en un solo motor (0xF4)
            self.send_raw_firmware(f'REL:{motor_id},{value:.3f},{rpm:.2f},{accel:.2f}')
            print(
                f"🦾 M{motor_id} (REL) [{self.speed_mode.upper()} | {rpm} RPM] -> "
                f"{value:+.2f}°"
            )
            return

        print('❌ Modo de motor no reconocido. Usa: abs, rel, vel o stop.')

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
            q = self.get_current_joints()
            x, y, z, phi = self.kin.get_tcp_pose(q)
            print(
                f"📍 Articulaciones: {[round(a, 2) for a in q]}° | "
                f"TCP: ({x:.1f}, {y:.1f}, {z:.1f}) mm, phi={phi:.1f}° | Vel: {self.speed_mode}"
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

        # --- MOVEL (interpolación lineal cartesiana) ---
        if cmd == 'movel':
            if len(parts) < 4:
                print('Uso: movel <x_mm> <y_mm> <z_mm> [phi_deg]')
                return True
            x, y, z = float(parts[1]), float(parts[2]), float(parts[3])
            phi = float(parts[4]) if len(parts) >= 5 else None
            self.execute_movel(x, y, z, phi)
            return True

        # --- MOVEC (interpolación circular 3D: punto intermedio + punto final) ---
        if cmd == 'movec':
            if len(parts) < 7:
                print('Uso: movec <x_via> <y_via> <z_via> <x_fin> <y_fin> <z_fin> [phi_fin]')
                return True
            xv, yv, zv = float(parts[1]), float(parts[2]), float(parts[3])
            xe, ye, ze = float(parts[4]), float(parts[5]), float(parts[6])
            phi_e = float(parts[7]) if len(parts) >= 8 else None
            self.execute_movec(xv, yv, zv, xe, ye, ze, phi_e)
            return True

        # --- Control individual por motor: m1 abs 45 | m2 rel -10 | m3 vel 1 | m1 stop ---
        if cmd in ('m1', 'm2', 'm3', 'm4'):
            mid = int(cmd[1])
            if len(parts) < 2:
                print(f'Uso: m{mid} <abs|rel|vel|stop> [valor]')
                return True
            sub = parts[1].lower()
            val = float(parts[2]) if len(parts) >= 3 else 0.0
            self.execute_single_motor(mid, sub, val)
            return True

        # --- Poses de Home del firmware ESP32 ---
        if cmd == 'home':
            self.cancel_active_trajectory()
            prof = SPEED_PROFILES[self.speed_mode]
            self.send_raw_firmware(f"HOME:{prof['joint_rpm']},{prof['joint_accel']}")
            print('🏠 Ejecutando pose HOME de trabajo en ESP32...')
            return True

        if cmd == 'homezero':
            self.cancel_active_trajectory()
            prof = SPEED_PROFILES[self.speed_mode]
            self.send_raw_firmware(f"HOMEZERO:{prof['joint_rpm']},{prof['joint_accel']}")
            print('🏠 Ejecutando pose HOMEZERO (0,0,0,0) en ESP32...')
            return True

        if cmd in ('reposo', 'home_rest'):
            self.cancel_active_trajectory()
            self.send_raw_firmware('HOME_REST')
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
        if cmd == 'cal_pose':
            if len(parts) < 5:
                print('Uso: cal_pose <q1> <q2> <q3> <q4>  (ej: cal_pose 0 0 0 0)')
                return True
            self.send_raw_firmware(f'CAL_POSE:{parts[1]},{parts[2]},{parts[3]},{parts[4]}')
            print(f'🧭 Calibrando encoder magnético + NVS en ({parts[1]}, {parts[2]}, {parts[3]}, {parts[4]})°...')
            return True

        if cmd == 'zero':
            if len(parts) >= 2:
                self.send_raw_firmware(f'ZERO:{int(parts[1])}')
            else:
                self.send_raw_firmware('ZERO')
            print('0️⃣ Cero de referencia fijado en driver + NVS.')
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
  pos                                    -> Muestra ángulos actuales y TCP (X,Y,Z,phi)
  stop                                   -> Parada de emergencia global

TRAYECTORIAS CINEMÁTICAS:
  movej <x> <y> <z> [phi]                -> Movimiento punto a punto (IK)
  movej_q <q1> <q2> <q3> <q4>            -> Movimiento articular directo (°)
  movel <x> <y> <z> [phi]                -> Trayectoria lineal cartesiana
  movec <xv> <yv> <zv> <xf> <yf> <zf> [phi] -> Arco circular por punto vía (xv,yv,zv) hasta (xf,yf,zf)

MOTOR INDIVIDUAL (M1..M4):
  m<1..4> abs <ang>                      -> Ángulo absoluto de un solo eje (°)
  m<1..4> rel <delta>                    -> Incremento relativo de un solo eje (°)
  m<1..4> vel <1|-1|0>                   -> Giro continuo a velocidad del perfil (0 detiene)
  m<1..4> stop                           -> Detiene ese motor

POSES HOME, CALIBRACIÓN Y NVS (ESP32):
  home | homezero | reposo               -> Poses guardadas en ESP32
  set_home [q1 q2 q3 q4] | set_reposo    -> Guarda postura actual o dada en NVS
  cal_pose <q1> <q2> <q3> <q4>           -> Calibra cero magnético 0x30 + NVS (ej: cal_pose 0 0 0 0)
  zero [id]                              -> Fija 0.0° en driver + NVS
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
