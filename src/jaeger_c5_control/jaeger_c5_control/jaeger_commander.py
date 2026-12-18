#!/usr/bin/env python3
import threading
import time

import rclpy
from std_msgs.msg import String

from jaeger_c5_control.robot import JaegerRobot


class JaegerCLI:
    """Interactive CLI and /motion_cmd topic bridge over JaegerRobot."""

    def __init__(self, robot: JaegerRobot):
        self.robot = robot
        self.robot.create_subscription(
            String, '/motion_cmd', lambda msg: self.handle(msg.data), 10
        )

    def handle(self, raw: str) -> bool:
        line = raw.strip()
        if not line:
            return True

        parts = line.replace(',', ' ').split()
        cmd = parts[0].lower()

        if cmd in ('exit', 'quit', 'q'):
            return False

        if cmd in ('stop', 's'):
            self.robot.stop()
            return True

        if cmd == 'speed':
            if len(parts) < 2:
                print(f"Current speed: {self.robot.speed_pct:.0f}% | Usage: speed <1..100>")
            else:
                self.robot.set_speed(float(parts[1]))
            return True

        if cmd == 'accel':
            if len(parts) < 2:
                print(f"Current accel: {self.robot.accel_pct:.0f}% | Usage: accel <1..100>")
            else:
                self.robot.set_accel(float(parts[1]))
            return True

        if cmd in ('elbow', 'ik_branch'):
            if len(parts) < 2:
                print(f"Current IK branch: {self.robot.ik_branch} | Usage: elbow <auto|up|down>")
                return True
            alias = {'up': 'elbow_up', 'down': 'elbow_down', 'auto': 'auto'}
            choice = alias.get(parts[1].lower(), parts[1].lower())
            self.robot.set_ik_branch(choice)
            return True

        if cmd in ('pos', 'status'):
            snap = self.robot.getTelemetry()
            q = snap['deg']
            x, y, z, phi = self.robot.getPose()
            fb = f"OK ({snap['age_s']*1000:.0f} ms)" if snap['has_fb'] else 'NO_FEEDBACK'
            print(
                f"[STATUS] Q={[round(a, 2) for a in q]} deg | TCP=({x:.1f}, {y:.1f}, {z:.1f}) mm, "
                f"phi={phi:.1f} deg | Speed={self.robot.speed_pct:.0f}% | "
                f"Accel={self.robot.accel_pct:.0f}% | Branch={self.robot.ik_branch} | "
                f"Tool={self.robot.gripper.mode} | FB={fb}"
            )
            return True

        # --- Motion commands ---
        if cmd == 'movej':
            if len(parts) < 4:
                print('Usage: moveJ <x> <y> <z> [phi]')
                return True
            phi = float(parts[4]) if len(parts) >= 5 else 0.0
            self.robot.moveJ(float(parts[1]), float(parts[2]), float(parts[3]), phi)
            return True

        if cmd == 'moveq':
            if len(parts) < 5:
                print('Usage: moveQ <q1> <q2> <q3> <q4>')
                return True
            self.robot.moveQ(*[float(parts[i]) for i in range(1, 5)])
            return True

        if cmd == 'movel':
            if len(parts) < 4:
                print('Usage: moveL <x> <y> <z> [phi]')
                return True
            phi = float(parts[4]) if len(parts) >= 5 else None
            self.robot.moveL(float(parts[1]), float(parts[2]), float(parts[3]), phi)
            return True

        if cmd == 'movez':
            if len(parts) < 2:
                print('Usage: moveZ <dz_mm> [phi] | moveZ abs <z_mm> [phi]')
                return True
            if parts[1].lower() == 'abs':
                if len(parts) < 3:
                    print('Usage: moveZ abs <z_mm> [phi]')
                    return True
                phi = float(parts[3]) if len(parts) >= 4 else None
                self.robot.moveZ(z=float(parts[2]), phi=phi)
            else:
                phi = float(parts[2]) if len(parts) >= 3 else None
                self.robot.moveZ(dz=float(parts[1]), phi=phi)
            return True

        if cmd == 'movec':
            if len(parts) < 7:
                print('Usage: moveC <xv> <yv> <zv> <xf> <yf> <zf> [phi]')
                return True
            via = (float(parts[1]), float(parts[2]), float(parts[3]))
            end = (float(parts[4]), float(parts[5]), float(parts[6]))
            phi = float(parts[7]) if len(parts) >= 8 else None
            self.robot.moveC(via, end, phi)
            return True

        # --- Single axis ---
        if cmd in ('m1', 'm2', 'm3', 'm4'):
            mid = int(cmd[1])
            if len(parts) < 2:
                print(f'Usage: m{mid} <abs|rel|rel_raw|vel|stop> [value]')
                return True
            sub = parts[1].lower()
            val = float(parts[2]) if len(parts) >= 3 else 0.0
            if sub == 'stop':
                self.robot.stop(mid)
            elif sub == 'abs':
                self.robot.moveAxis(mid, angle=val)
            elif sub == 'rel':
                self.robot.moveAxis(mid, delta=val)
            elif sub == 'rel_raw':
                self.robot.moveAxis(mid, delta=val, check_limits=False)
            elif sub == 'vel':
                self.robot.moveAxis(mid, velocity=val)
            else:
                print(f'Usage: m{mid} <abs|rel|rel_raw|vel|stop> [value]')
            return True

        # --- Gripper / tool ---
        if cmd in ('gripper', 'tool'):
            if len(parts) < 2:
                print('Usage: gripper <open|close|stop|zero|mode <name>|pos <val>|spd <duty>>')
                return True
            sub = parts[1].lower()
            if sub == 'open':
                self.robot.gripper.open()
            elif sub == 'close':
                self.robot.gripper.close()
            elif sub == 'stop':
                self.robot.gripper.stop()
            elif sub == 'zero':
                self.robot.gripper.zero()
            elif sub == 'mode' and len(parts) >= 3:
                self.robot.gripper.set_mode(parts[2])
            elif sub == 'pos' and len(parts) >= 3:
                self.robot.gripper.set_position(float(parts[2]))
            elif sub == 'spd' and len(parts) >= 3:
                self.robot.gripper.set_speed(float(parts[2]))
            else:
                print('Usage: gripper <open|close|stop|zero|mode <name>|pos <val>|spd <duty>>')
            return True

        if cmd == 'vacuum':
            if len(parts) < 2:
                print('Usage: vacuum <0..100 | on | off>')
                return True
            arg = parts[1].lower()
            pct = 100.0 if arg == 'on' else (0.0 if arg == 'off' else float(arg))
            self.robot.gripper.set_vacuum(pct)
            return True

        # --- Poses and calibration ---
        if cmd == 'home':
            self.robot.home()
            return True
        if cmd in ('home_zero', 'homezero'):
            self.robot.homeZero()
            return True
        if cmd in ('rest', 'home_rest'):
            self.robot.rest()
            return True
        if cmd == 'cal_zero':
            self.robot.calibrateZero()
            return True
        if cmd == 'check_zero':
            self.robot.checkZero()
            return True
        if cmd == 'cal_pose' and len(parts) >= 5:
            self.robot.calibratePose(*[float(parts[i]) for i in range(1, 5)])
            return True
        if cmd == 'zero':
            self.robot.zero(int(parts[1]) if len(parts) >= 2 else None)
            return True

        # --- Direct ESP32 firmware utilities ---
        if cmd in ('nvs_save', 'nvs_info'):
            self.robot.send_firmware(cmd.upper())
            return True
        if cmd == 'en' and len(parts) >= 3:
            self.robot.send_firmware(f'EN:{int(parts[1])},{int(parts[2])}')
            return True
        if cmd == 'unlock' and len(parts) >= 2:
            self.robot.send_firmware(f'UNLOCK:{int(parts[1])}')
            return True
        if cmd == 'curr' and len(parts) >= 3:
            self.robot.send_firmware(f'CURR:{int(parts[1])},{int(parts[2])}')
            return True
        if cmd == 'limits' and len(parts) >= 4:
            self.robot.send_firmware(f'LIMITS:{int(parts[1])},{float(parts[2])},{float(parts[3])}')
            return True
        if cmd == 'info':
            for q_cmd in ('HOME_INFO', 'LIMITS_INFO', 'MOTION_INFO', 'HW_INFO', 'NVS_INFO'):
                self.robot.send_firmware(q_cmd)
                time.sleep(0.03)
            return True
        if cmd == 'help':
            print_help()
            return True

        print(f"[ERROR] Unknown command: '{line}'. Type 'help'.")
        return True


def print_help():
    print("""
================= JAEGER-C5 COMMANDS (SYNCHRONOUS API) =================
SPEED, BRANCH, AND STATUS:
  speed <1..100>                  -> Speed percentage (max 10 RPM)
  accel <1..100>                  -> Acceleration percentage (max 30 deg/s^2)
  elbow <auto|up|down>            -> Select IK branch (auto, elbow_up, elbow_down)
  status | pos | check_zero       -> State readout and zero repeatability audit
  stop | s                        -> Global emergency stop

MOTION:
  moveJ <x> <y> <z> [phi]         -> Cartesian point-to-point (IK)
  moveQ <q1> <q2> <q3> <q4>       -> Direct joint move (synchronous)
  moveL <x> <y> <z> [phi]         -> Linear Cartesian path
  moveZ <dz> [phi] | moveZ abs <z> -> Vertical linear move along Z
  moveC <xv> <yv> <zv> <xf> <yf> <zf> [phi] -> 3D circular arc
  m<1..4> <abs|rel|rel_raw|vel|stop> [val]  -> Single-axis control

GRIPPER / TOOL:
  gripper mode <calibration|vacuum|servo|jgy370>
  gripper <open|close|stop|zero> | gripper pos <val> | gripper spd <duty>
  vacuum <0..100|on|off>

CALIBRATION AND FIRMWARE:
  home | home_zero | rest | cal_zero | cal_pose q1..q4 | zero [id]
  en <id> <0|1> | unlock <id> | curr <id> <mA> | info | nvs_save | nvs_info
  help | exit
========================================================================
""")


def main(args=None):
    rclpy.init(args=args)
    robot = JaegerRobot(node_name='jaeger_commander')
    cli = JaegerCLI(robot)

    spin_thread = threading.Thread(target=rclpy.spin, args=(robot,), daemon=True)
    spin_thread.start()

    print_help()
    try:
        while rclpy.ok():
            prompt = f"Jaeger [{robot.speed_pct:.0f}% | {robot.ik_branch} | {robot.gripper.mode}] > "
            try:
                if not cli.handle(input(prompt)):
                    break
            except ValueError:
                print('[ERROR] Invalid numeric argument.')
    except (KeyboardInterrupt, EOFError):
        pass
    finally:
        robot.stop()
        robot.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()