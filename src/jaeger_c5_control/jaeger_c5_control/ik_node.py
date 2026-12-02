import math
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

from jaeger_c5_control.kinematics import JaegerKinematic4DOF


class JaegerIKNode(Node):
    def __init__(self):
        super().__init__('jaeger_ik_node')

        self.declare_parameter('l1', 240.75)
        self.declare_parameter('l2', 191.0)
        self.declare_parameter('l3', 150.0)
        self.declare_parameter('l_tool', 90.0)
        self.declare_parameter('w1', 75.0)
        self.declare_parameter('w2', 20.0)
        self.declare_parameter('w3', 0.0)
        self.declare_parameter('w_tool', 0.0)
        self.declare_parameter('offsets_deg', [0.0, 90.0, 0.0, 0.0])
        self.declare_parameter('directions', [1.0, -1.0, -1.0, -1.0])
        self.declare_parameter('limits_min_deg', [-150.0, -90.0, -110.0, -100.0])
        self.declare_parameter('limits_max_deg', [150.0, 15.0, 110.0, 100.0])

        mins = self.get_parameter('limits_min_deg').value
        maxs = self.get_parameter('limits_max_deg').value
        limits = list(zip(mins, maxs))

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

        # Nombres compatibles con serial_bridge.py y jaeger_c5.urdf (joint_5 fijo en 0.0)
        self.active_joints = ['joint_1', 'joint_2', 'joint_3', 'joint_4']
        self.all_joints = ['joint_1', 'joint_2', 'joint_3', 'joint_4', 'joint_5']
        self.current_deg = [0.0] * 4

        self.pub_cmd = self.create_publisher(JointState, '/joint_commands', 10)
        self.sub_state = self.create_subscription(
            JointState, '/joint_states', self.state_callback, 10
        )
        # Formato esperado en /ik_goal: [x_mm, y_mm, z_mm, phi_deg]
        self.sub_goal = self.create_subscription(
            Float64MultiArray, '/ik_goal', self.goal_callback, 10
        )

        self.get_logger().info(
            'Nodo CI (4 GDL) listo. Publica [x_mm, y_mm, z_mm, phi_deg] en /ik_goal'
        )

    def state_callback(self, msg: JointState):
        if not msg.name:
            return
        mapping = dict(zip(msg.name, msg.position))
        for i, name in enumerate(self.active_joints):
            if name in mapping:
                self.current_deg[i] = math.degrees(mapping[name])

    def goal_callback(self, msg: Float64MultiArray):
        data = list(msg.data)
        if len(data) < 3:
            self.get_logger().error('Se requieren al menos 3 valores: [x_mm, y_mm, z_mm]')
            return

        x, y, z = data[0], data[1], data[2]
        phi_deg = data[3] if len(data) >= 4 else 0.0

        ok, soluciones = self.kin.inverse_kinematics(x, y, z, phi_deg, only_valid=True)
        if not ok:
            self.get_logger().warn(
                f'Punto ({x:.1f}, {y:.1f}, {z:.1f}) mm con phi={phi_deg:.1f}° inalcanzable o fuera de límites.'
            )
            return

        # Elegir la rama con menor desplazamiento angular respecto a la postura actual
        elegida = min(
            soluciones,
            key=lambda s: np.linalg.norm(np.array(s['angles_deg']) - np.array(self.current_deg)),
        )
        q4_deg = elegida['angles_deg']

        cmd = JointState()
        cmd.header.stamp = self.get_clock().now().to_msg()
        cmd.name = self.all_joints
        cmd.position = [math.radians(a) for a in q4_deg] + [0.0]
        self.pub_cmd.publish(cmd)

        self.get_logger().info(
            f"CI 4-GDL [{elegida['label']}] -> {[round(a, 2) for a in q4_deg]} deg"
        )


def main(args=None):
    rclpy.init(args=args)
    node = JaegerIKNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()