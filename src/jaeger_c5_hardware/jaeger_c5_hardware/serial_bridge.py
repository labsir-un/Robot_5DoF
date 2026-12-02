import math
import serial
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float32, String


class JaegerSerialBridge(Node):
    def __init__(self):
        super().__init__('jaeger_serial_bridge')

        self.declare_parameter('serial_port', '/dev/ttyUSB0')
        self.declare_parameter('baud_rate', 460800)

        port = self.get_parameter('serial_port').get_parameter_value().string_value
        baud = self.get_parameter('baud_rate').get_parameter_value().integer_value

        self.joint_names = ['joint_1', 'joint_2', 'joint_3', 'joint_4', 'joint_5']
        self.velocities_rad_s = [0.0] * 5
        self.efforts_amp = [0.0] * 5
        self.stall_flags = [False] * 5
        self.ser = None

        try:
            self.ser = serial.Serial(port, baud, timeout=0.005)
            self.get_logger().info(f'Conectado a ESP32 en {port} a {baud} baudios')
        except serial.SerialException as e:
            self.get_logger().error(f'No se pudo abrir puerto serial: {e}')

        # Publicadores hacia ROS 2 / RViz2
        self.pub_states = self.create_publisher(JointState, '/joint_states', 10)
        self.pub_tool = self.create_publisher(String, '/tool_state', 10)

        # Suscriptores de órdenes desde ROS 2 hacia la ESP32
        self.sub_cmds = self.create_subscription(
            JointState, '/joint_commands', self.command_callback, 10
        )
        self.sub_tool = self.create_subscription(
            Float32, '/tool_command', self.tool_callback, 10
        )
        self.sub_raw = self.create_subscription(
            String, '/robot_cmd', self.raw_cmd_callback, 10
        )

        # Lectura serial a 100 Hz (drena el stream de 50 Hz de POS + MKS + TOOL)
        self.timer = self.create_timer(0.01, self.read_serial_loop)

    def send_line(self, text: str):
        if not self.ser or not self.ser.is_open:
            return
        try:
            payload = text.strip() + '\n'
            self.ser.write(payload.encode('utf-8'))
        except serial.SerialException as e:
            self.get_logger().warn(f'Error escribiendo en serial: {e}')

    def command_callback(self, msg: JointState):
        if len(msg.position) < 4:
            return

        if msg.name:
            name_map = dict(zip(msg.name, msg.position))
            angles_rad = [name_map.get(j, 0.0) for j in self.joint_names]
        else:
            angles_rad = list(msg.position[:5])
            while len(angles_rad) < 5:
                angles_rad.append(0.0)

        deg = [math.degrees(r) for r in angles_rad]
        self.send_line(
            f'CMD:{deg[0]:.2f},{deg[1]:.2f},{deg[2]:.2f},{deg[3]:.2f},{deg[4]:.2f}'
        )

    def tool_callback(self, msg: Float32):
        # Envia TOOL:<valor> (% bomba 0..100, grados servo 0..180 o ticks JGY370)
        self.send_line(f'TOOL:{msg.data:.2f}')

    def raw_cmd_callback(self, msg: String):
        # Permite enviar ZERO, STOP, UNLOCK:1, TOOL_ZERO, ABS:..., VEL:..., MABS:...
        cmd = msg.data.strip()
        if cmd:
            self.send_line(cmd)
            self.get_logger().info(f'Comando enviado a ESP32 -> {cmd}')

    def read_serial_loop(self):
        if not self.ser or not self.ser.is_open:
            return

        lines_read = 0
        while self.ser.in_waiting > 0 and lines_read < 50:
            lines_read += 1
            try:
                line = self.ser.readline().decode('utf-8', errors='ignore').strip()
            except serial.SerialException:
                return

            if not line:
                continue

            # 1) Posiciones articulares -> /joint_states
            if line.startswith('POS:'):
                parts = line[4:].split(',')
                if len(parts) != 5:
                    continue
                try:
                    angles_rad = [math.radians(float(p)) for p in parts]
                except ValueError:
                    continue

                js = JointState()
                js.header.stamp = self.get_clock().now().to_msg()
                js.name = self.joint_names
                js.position = angles_rad
                js.velocity = list(self.velocities_rad_s)
                js.effort = list(self.efforts_amp)
                self.pub_states.publish(js)

            # 2) Telemetría detallada por motor:
            # MKS:id,online,en,stall,status,ang,vel_rpm,curr_mA,pulses
            elif line.startswith('MKS:'):
                parts = line[4:].split(',')
                if len(parts) < 9:
                    continue
                try:
                    idx = int(parts[0]) - 1
                    stalled = (int(parts[3]) == 1)
                    rpm = float(parts[6])
                    curr_ma = float(parts[7])
                except ValueError:
                    continue

                if 0 <= idx < 5:
                    self.velocities_rad_s[idx] = rpm * (2.0 * math.pi / 60.0)
                    self.efforts_amp[idx] = curr_ma / 1000.0
                    if stalled and not self.stall_flags[idx]:
                        self.get_logger().error(
                            f'ALERTA STALL en motor M{idx + 1} (ID {idx + 1}). '
                            f'Envia UNLOCK:{idx + 1} por /robot_cmd para liberar.'
                        )
                    self.stall_flags[idx] = stalled

            # 3) Telemetría de herramienta: TOOL:tipo,ticks,comando
            elif line.startswith('TOOL:'):
                msg_tool = String()
                msg_tool.data = line
                self.pub_tool.publish(msg_tool)


def main(args=None):
    rclpy.init(args=args)
    node = JaegerSerialBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node.ser and node.ser.is_open:
            node.ser.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
