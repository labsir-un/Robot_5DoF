#!/usr/bin/env python3
import glob
import math
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float32, String
import serial


class JaegerSerialBridge(Node):
    """Bidirectional serial bridge between ROS 2 Jazzy and the Jaeger-C5 ESP32-S3."""

    def __init__(self):
        super().__init__('jaeger_serial_bridge')

        self.declare_parameter('serial_port', '/dev/ttyUSB0')
        self.declare_parameter('baud_rate', 460800)

        self.port = str(self.get_parameter('serial_port').value)
        self.baud = int(self.get_parameter('baud_rate').value)
        self.ser = None
        self.last_reconnect_t = 0.0

        self.joint_names = ['joint_1', 'joint_2', 'joint_3', 'joint_4', 'joint_5']
        self.last_vel_rad_s = [0.0] * 5
        self.last_effort_a = [0.0] * 5

        self.joint_pub = self.create_publisher(JointState, '/joint_states', 10)
        self.mks_pub = self.create_publisher(String, '/mks_telemetry', 10)
        self.tool_pub = self.create_publisher(String, '/tool_status', 10)
        self.vac_state_pub = self.create_publisher(Float32, '/vacuum_state', 10)

        self.cmd_sub = self.create_subscription(
            JointState, '/joint_commands', self.joint_cmd_callback, 10
        )
        self.robot_cmd_sub = self.create_subscription(
            String, '/robot_cmd', self.robot_cmd_callback, 10
        )
        self.vac_cmd_sub = self.create_subscription(
            Float32, '/vacuum_cmd', self.vacuum_cmd_callback, 10
        )
        self.vac_on_sub = self.create_subscription(
            Bool, '/vacuum_on', self.vacuum_on_callback, 10
        )

        self._open_serial(self.port)
        self.timer = self.create_timer(0.005, self.read_serial_loop)

    def _open_serial(self, port: str) -> bool:
        try:
            self.ser = serial.Serial(port, self.baud, timeout=0.005)
            self.port = port
            self.get_logger().info(f'Connected to ESP32 on {port} @ {self.baud} baud.')
            return True
        except (serial.SerialException, OSError) as e:
            self.ser = None
            self.get_logger().warn(f'Failed to open {port}: {e}')
            return False

    def _close_serial(self, reason: str):
        if self.ser is not None:
            try:
                self.ser.close()
            except Exception:
                pass
            self.ser = None
            self.get_logger().error(f'Serial link lost ({reason}). Reconnecting...')

    def _try_reconnect(self):
        now = time.monotonic()
        if (now - self.last_reconnect_t) < 1.5:
            return
        self.last_reconnect_t = now

        candidates = [self.port] + sorted(
            glob.glob('/dev/ttyUSB*') + glob.glob('/dev/ttyACM*')
        )
        seen = set()
        for p in candidates:
            if p not in seen:
                seen.add(p)
                if self._open_serial(p):
                    return

    def send_line(self, line: str, log_tx: bool = False):
        if not self.ser or not self.ser.is_open:
            self._try_reconnect()
            return
        clean = line.strip()
        if not clean:
            return
        try:
            self.ser.write((clean + '\n').encode('utf-8'))
            if log_tx:
                self.get_logger().info(f'ESP32 TX -> {clean}')
        except (serial.SerialException, OSError) as e:
            self._close_serial(f'write failed: {e}')

    def joint_cmd_callback(self, msg: JointState):
        if len(msg.position) < 4:
            return
        q = [math.degrees(p) for p in msg.position[:4]]
        if len(msg.velocity) >= 4 and len(msg.effort) >= 4:
            v = [float(x) for x in msg.velocity[:4]]
            a = [float(x) for x in msg.effort[:4]]
            frame = (
                f'MABS:{q[0]:.3f},{q[1]:.3f},{q[2]:.3f},{q[3]:.3f},0.000,'
                f'{v[0]:.2f},{v[1]:.2f},{v[2]:.2f},{v[3]:.2f},0.00,'
                f'{a[0]:.2f},{a[1]:.2f},{a[2]:.2f},{a[3]:.2f},0.00'
            )
        else:
            frame = f'CMD:{q[0]:.3f},{q[1]:.3f},{q[2]:.3f},{q[3]:.3f},0.000'
        self.send_line(frame, log_tx=False)

    def robot_cmd_callback(self, msg: String):
        self.send_line(msg.data, log_tx=True)

    def vacuum_cmd_callback(self, msg: Float32):
        pct = max(0.0, min(100.0, float(msg.data)))
        self.send_line(f'TOOL:{pct:.1f}', log_tx=True)

    def vacuum_on_callback(self, msg: Bool):
        pct = 100.0 if msg.data else 0.0
        self.send_line(f'TOOL:{pct:.1f}', log_tx=True)

    def read_serial_loop(self):
        if not self.ser or not self.ser.is_open:
            self._try_reconnect()
            return

        try:
            waiting = self.ser.in_waiting
        except (serial.SerialException, OSError) as e:
            self._close_serial(f'read failed: {e}')
            return

        lines_read = 0
        while waiting > 0 and lines_read < 30:
            try:
                raw = self.ser.readline()
                waiting = self.ser.in_waiting
            except (serial.SerialException, OSError) as e:
                self._close_serial(f'read failed: {e}')
                return

            lines_read += 1
            if not raw:
                break

            line = raw.decode('utf-8', errors='ignore').strip()
            if line:
                self._handle_serial_line(line)

    def _handle_serial_line(self, line: str):
        if line.startswith('POS:'):
            parts = line[4:].split(',')
            if len(parts) >= 4:
                try:
                    degs = [float(v) for v in parts[:5]]
                    while len(degs) < 5:
                        degs.append(0.0)
                    msg = JointState()
                    msg.header.stamp = self.get_clock().now().to_msg()
                    msg.name = self.joint_names
                    msg.position = [math.radians(a) for a in degs]
                    msg.velocity = list(self.last_vel_rad_s)
                    msg.effort = list(self.last_effort_a)
                    self.joint_pub.publish(msg)
                except ValueError:
                    pass
            return

        if line.startswith('MKS:'):
            self.mks_pub.publish(String(data=line))
            parts = line[4:].split(',')
            if len(parts) >= 8:
                try:
                    idx = int(parts[0]) - 1
                    if 0 <= idx < 5:
                        self.last_vel_rad_s[idx] = float(parts[6]) * (2.0 * math.pi / 60.0)
                        self.last_effort_a[idx] = float(parts[7]) / 1000.0
                except ValueError:
                    pass
            return

        if line.startswith('TOOL:'):
            self.tool_pub.publish(String(data=line))
            parts = line[5:].split(',')
            if len(parts) >= 3:
                try:
                    self.vac_state_pub.publish(Float32(data=float(parts[2])))
                except ValueError:
                    pass
            return

        self.get_logger().info(f'ESP32 RX <- {line}')


def main(args=None):
    rclpy.init(args=args)
    node = JaegerSerialBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node.ser and node.ser.is_open:
            try:
                node.ser.close()
            except Exception:
                pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
