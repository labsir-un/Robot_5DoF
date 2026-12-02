#!/usr/bin/env python3
import math
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

from jaeger_c5_control.kinematics import JaegerKinematic4DOF


class JaegerIKCLI(Node):
    def __init__(self):
        super().__init__('jaeger_ik_cli')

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
        self.declare_parameter('limits_min_deg', [-150.0, -90.0, -110.0, -100.0])
        self.declare_parameter('limits_max_deg', [150.0, 15.0, 110.0, 100.0])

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

        self.all_joints = ['joint_1', 'joint_2', 'joint_3', 'joint_4', 'joint_5']
        self.current_deg = [0.0, 0.0, 0.0, 0.0]
        self.pub_cmd = self.create_publisher(JointState, '/joint_commands', 10)

    def send_joints_deg(self, q4_deg):
        self.current_deg = list(q4_deg)
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = self.all_joints
        msg.position = [math.radians(a) for a in q4_deg] + [0.0]
        self.pub_cmd.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = JaegerIKCLI()

    print('\n=== CINEMÁTICA INVERSA INTERACTIVA -> RVIZ2 (4 GDL) ===')
    print('Escribe: X Y Z [phi]   (en mm y grados; phi por defecto = 0°)')
    print("Comandos extra: 'home' (volver a 0°) | 'salir'\n")

    try:
        while rclpy.ok():
            raw = input('Punto (X Y Z [phi]) > ').strip()
            if not raw:
                continue
            if raw.lower() in ('salir', 'exit', 'q'):
                break
            if raw.lower() == 'home':
                node.send_joints_deg([0.0, 0.0, 0.0, 0.0])
                xyz = node.kin.get_tcp_xyz([0.0, 0.0, 0.0, 0.0])
                print(f'-> HOME [0, 0, 0, 0]° | TCP = ({xyz[0]:.1f}, {xyz[1]:.1f}, {xyz[2]:.1f}) mm\n')
                continue

            parts = raw.replace(',', ' ').split()
            if len(parts) < 3:
                print('Formato inválido. Ingresa al menos X Y Z (ej: 380 0 200 -20)\n')
                continue

            try:
                x, y, z = float(parts[0]), float(parts[1]), float(parts[2])
                phi = float(parts[3]) if len(parts) >= 4 else 0.0
            except ValueError:
                print('Error: todos los valores deben ser números.\n')
                continue

            ok, soluciones = node.kin.inverse_kinematics(x, y, z, phi, only_valid=False)
            if not ok:
                print(f'❌ Punto ({x}, {y}, {z}) mm con phi={phi}° fuera del alcance geométrico.\n')
                continue

            validas = []
            for s in soluciones:
                angs = [round(a, 2) for a in s['angles_deg']]
                estado = '✅ VÁLIDA' if s['valid'] else f"❌ {s['msg']}"
                print(f"  - {s['label']:11s}: {angs}° -> {estado}")
                if s['valid']:
                    validas.append(s)

            if not validas:
                print('⚠️ Ninguna solución cumple los límites articulares. No se movió RViz.\n')
                continue

            elegida = min(
                validas,
                key=lambda s: np.linalg.norm(np.array(s['angles_deg']) - np.array(node.current_deg)),
            )
            node.send_joints_deg(elegida['angles_deg'])
            print(f"🚀 Enviado a RViz [{elegida['label']}]: {[round(a, 2) for a in elegida['angles_deg']]}°\n")

    except (KeyboardInterrupt, EOFError):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
