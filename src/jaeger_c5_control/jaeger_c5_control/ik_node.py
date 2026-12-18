#!/usr/bin/env python3
import rclpy
from std_msgs.msg import Float64MultiArray

from jaeger_c5_control.robot import JaegerRobot


class JaegerIKNode(JaegerRobot):
    """ROS 2 node that listens for [x_mm, y_mm, z_mm, phi_deg] on /ik_goal and executes moveJ."""

    def __init__(self):
        super().__init__(node_name='jaeger_ik_node')
        self.create_subscription(Float64MultiArray, '/ik_goal', self._on_goal, 10)
        self.get_logger().info('IK node ready. Publish [x_mm, y_mm, z_mm, phi_deg] to /ik_goal')

    def _on_goal(self, msg: Float64MultiArray):
        data = list(msg.data)
        if len(data) < 3:
            self.get_logger().error('At least 3 values are required: [x_mm, y_mm, z_mm]')
            return
        phi = data[3] if len(data) >= 4 else 0.0
        self.moveJ(data[0], data[1], data[2], phi=phi, sync=True)


def main(args=None):
    rclpy.init(args=args)
    node = JaegerIKNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
