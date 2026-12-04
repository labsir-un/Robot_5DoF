#!/usr/bin/env python3
import math
import threading
import time
import serial

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float32, String


class JaegerSerialBridge(Node):
    def __init__(self):
        super().__init__('jaeger_serial_bridge')

        self.declare_parameter('serial_port', '/dev/ttyUSB0')
        self.declare_parameter('baud_rate', 460800)
        self.declare_parameter('min_cmd_interval_sec', 0.02)  # Máx 50 Hz
        self.declare_parameter(
            'joint_names',
            ['joint_1', 'joint_2', 'joint_3', 'joint_4', 'joint_5'],
        )

        self.port_name = self.get_parameter('serial_port').value
        self.baud_rate = int(self.get_parameter('baud_rate').value)
        self.min_cmd_interval = float(self.get_parameter('min_cmd_interval_sec').value)
        self.joint_names = list(self.get_parameter('joint_names').value)
        self.active_4dof_names = ['joint_1', 'joint_2', 'joint_3', 'joint_4']

        self.ser = None
        self.serial_lock = threading.Lock()
        self.running = True
        self.last_cmd_time = 0.0
        self.last_stalled = [False] * 4

        self.pub_joint_states = self.create_publisher(JointState, '/joint_states', 10)
        self.pub_vacuum_state = self.create_publisher(Float32, '/vacuum_state', 10)
        self.pub_mks_telemetry = self.create_publisher(String, '/mks_telemetry', 10)

        self.sub_joint_cmd = self.create_subscription(
            JointState, '/joint_commands', self.joint_cmd_callback, 10
        )
        self.sub_vacuum_float = self.create_subscription(
            Float32, '/vacuum_cmd', self.vacuum_float_callback, 10
        )
        self.sub_vacuum_bool = self.create_subscription(
            Bool, '/vacuum_on', self.vacuum_bool_callback, 10
        )
        self.sub_robot_cmd = self.create_subscription(
            String, '/robot_cmd', self.robot_cmd_callback, 10
        )

        self._connect_serial()
        self.rx_thread = threading.Thread(target=self._read_serial_loop, daemon=True)
        self.rx_thread.start()

    def _connect_serial(self):
        try:
            self.ser = serial.Serial(
                port=self.port_name,
                baudrate=self.baud_rate,
                timeout=0.05,
                write_timeout=0.05,
            )
            time.sleep(0.1)
            self.ser.reset_input_buffer()
            self.get_logger().info(
                f'Conectado a ESP32 en {self.port_name} @ {self.baud_rate} baudios (4 GDL + Bomba Vacío).'
            )
        except serial.SerialException as e:
            self.get_logger().error(f'No se pudo abrir {self.port_name}: {e}')
            self.ser = None

    def _send_line(self, text: str):
        if self.ser is None or not self.ser.is_open:
            return
        line = text.strip() + '\n'
        with self.serial_lock:
            try:
                self.ser.write(line.encode('utf-8'))
            except serial.SerialException as e:
                self.get_logger().error(f'Error escribiendo en Serial: {e}')

    def joint_cmd_callback(self, msg: JointState):
        now = time.monotonic()
        if (now - self.last_cmd_time) < self.min_cmd_interval:
            return
        self.last_cmd_time = now

        q_deg = [0.0, 0.0, 0.0, 0.0]
        if msg.name:
            mapping = dict(zip(msg.name, msg.position))
            for i, name in enumerate(self.active_4dof_names):
                if name in mapping:
                    q_deg[i] = math.degrees(mapping[name])
        elif len(msg.position) >= 4:
            q_deg = [math.degrees(msg.position[i]) for i in range(4)]
        else:
            return

        rpm_override = float(msg.velocity[0]) if (msg.velocity and msg.velocity[0] > 0.0) else 0.0
        accel_override = float(msg.effort[0]) if (msg.effort and msg.effort[0] >= 0.0) else -1.0

        # Siempre 4 ángulos primero (el ESP32 lee v[4]=RPM y v[5]=acel)
        if rpm_override > 0.0 and accel_override >= 0.0:
            cmd_str = f'CMD:{q_deg[0]:.3f},{q_deg[1]:.3f},{q_deg[2]:.3f},{q_deg[3]:.3f},{rpm_override:.2f},{accel_override:.2f}'
        elif rpm_override > 0.0:
            cmd_str = f'CMD:{q_deg[0]:.3f},{q_deg[1]:.3f},{q_deg[2]:.3f},{q_deg[3]:.3f},{rpm_override:.2f}'
        else:
            cmd_str = f'CMD:{q_deg[0]:.3f},{q_deg[1]:.3f},{q_deg[2]:.3f},{q_deg[3]:.3f}'

        self._send_line(cmd_str)

    def vacuum_float_callback(self, msg: Float32):
        pct = max(0.0, min(100.0, float(msg.data)))
        self._send_line(f'TOOL:{pct:.1f}')

    def vacuum_bool_callback(self, msg: Bool):
        pct = 100.0 if msg.data else 0.0
        self._send_line(f'TOOL:{pct:.1f}')

    def robot_cmd_callback(self, msg: String):
        raw = msg.data.strip()
        if raw:
            self._send_line(raw)
            self.get_logger().info(f'ESP32 TX -> {raw}')

    def _read_serial_loop(self):
        while self.running and rclpy.ok():
            if self.ser is None or not self.ser.is_open:
                time.sleep(0.5)
                continue

            try:
                raw_bytes = self.ser.readline()
                if not raw_bytes:
                    continue
                line = raw_bytes.decode('utf-8', errors='ignore').strip()
                if not line:
                    continue

                if line.startswith('POS:'):
                    parts = line[4:].split(',')
                    if len(parts) >= 4:
                        angles_deg = [float(p) for p in parts[:5]]
                        while len(angles_deg) < 5:
                            angles_deg.append(0.0)

                        js = JointState()
                        js.header.stamp = self.get_clock().now().to_msg()
                        js.name = self.joint_names
                        js.position = [math.radians(a) for a in angles_deg]
                        self.pub_joint_states.publish(js)

                elif line.startswith('TOOL:'):
                    parts = line[5:].split(',')
                    if len(parts) >= 3:
                        st = Float32()
                        st.data = float(parts[2])
                        self.pub_vacuum_state.publish(st)

                elif line.startswith('MKS:'):
                    msg_str = String()
                    msg_str.data = line
                    self.pub_mks_telemetry.publish(msg_str)

                    parts = line[4:].split(',')
                    if len(parts) >= 4:
                        m_idx = int(parts[0]) - 1
                        stalled = (int(parts[3]) == 1)
                        if 0 <= m_idx < 4:
                            if stalled and not self.last_stalled[m_idx]:
                                self.get_logger().error(
                                    f'¡ALERTA STALL en M{m_idx + 1}! Libera con: unlock {m_idx + 1}'
                                )
                            self.last_stalled[m_idx] = stalled

                elif line.startswith('ERR:'):
                    self.get_logger().warn(f'ESP32 rechazó orden -> {line}')

                elif any(
                    line.startswith(p)
                    for p in ('HOME', 'LIMITS:', 'NVS:', 'MOTION:', 'HW:')
                ):
                    self.get_logger().info(f'ESP32 RX <- {line}')

            except (ValueError, serial.SerialException):
                continue

    def destroy_node(self):
        self.running = False
        if self.ser is not None and self.ser.is_open:
            self.ser.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = JaegerSerialBridge()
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
