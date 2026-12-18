#!/usr/bin/env python3
import threading
import rclpy

from jaeger_c5_control.robot import JaegerRobot


def main(args=None):
    rclpy.init(args=args)
    robot = JaegerRobot(node_name='jaeger_ik_cli')
    threading.Thread(target=rclpy.spin, args=(robot,), daemon=True).start()

    print('\n=== INTERACTIVE IK (JaegerRobot) ===')
    print("Input: X Y Z [phi] | 'home' | 'exit'\n")

    try:
        while rclpy.ok():
            raw = input('Target (X Y Z [phi]) > ').strip()
            if not raw:
                continue
            if raw.lower() in ('exit', 'quit', 'q'):
                break
            if raw.lower() == 'home':
                robot.homeZero(sync=True)
                continue

            parts = raw.replace(',', ' ').split()
            if len(parts) < 3:
                print('[ERROR] Invalid format. Example: 380 0 200 -20')
                continue
            try:
                x, y, z = float(parts[0]), float(parts[1]), float(parts[2])
                phi = float(parts[3]) if len(parts) >= 4 else 0.0
            except ValueError:
                print('[ERROR] All values must be numeric.')
                continue

            robot.moveJ(x, y, z, phi=phi, sync=True)
    except (KeyboardInterrupt, EOFError):
        pass
    finally:
        robot.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
