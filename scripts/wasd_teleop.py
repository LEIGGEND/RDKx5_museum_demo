#!/usr/bin/env python3

import argparse
import signal
import sys
import threading

import geometry_msgs.msg
import rclpy
from rclpy.node import Node

if sys.platform == 'win32':
    import msvcrt
else:
    import termios
    import tty


HELP_TEXT = """
OriginBot WASD teleop
---------------------------
Moving around:
   w
 a s d

space / k : stop
u / j     : increase / decrease both speeds by 10%
CTRL-C or q to quit
""".strip()


MOVE_BINDINGS = {
    'w': (1.0, 0.0),
    'a': (0.0, 1.0),
    's': (-1.0, 0.0),
    'd': (0.0, -1.0),
}

def get_key(settings):
    if sys.platform == 'win32':
        return msvcrt.getwch()

    tty.setraw(sys.stdin.fileno())
    key = sys.stdin.read(1)
    termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
    return key


def save_terminal_settings():
    if sys.platform == 'win32':
        return None
    return termios.tcgetattr(sys.stdin)


def restore_terminal_settings(old_settings):
    if sys.platform == 'win32':
        return
    termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old_settings)


def speed_status(speed, turn):
    return f'currently: speed {speed:.2f} turn {turn:.2f}'


def parse_args(argv):
    parser = argparse.ArgumentParser(description='OriginBot WASD teleop using teleop_twist_keyboard-style publishing.')
    parser.add_argument('--cmd-vel-topic', default='cmd_vel', help='Twist topic to publish. Default: cmd_vel')
    parser.add_argument('--linear-speed', type=float, default=0.15, help='Default linear speed in m/s. Default: 0.15')
    parser.add_argument('--angular-speed', type=float, default=0.80, help='Default angular speed in rad/s. Default: 0.80')
    parser.add_argument('--speed-step', type=float, default=0.10, help='Fraction used by U/J speed change. Default: 0.10')
    return parser.parse_args(argv)


def main(argv=None):
    args = parse_args(argv if argv is not None else sys.argv[1:])
    settings = save_terminal_settings()

    rclpy.init(args=None)
    node = Node('originbot_wasd_teleop')
    publisher = node.create_publisher(geometry_msgs.msg.Twist, args.cmd_vel_topic, 10)
    spinner = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spinner.start()

    speed = args.linear_speed
    turn = args.angular_speed
    speed_up_scale = 1.0 + args.speed_step
    speed_down_scale = max(0.01, 1.0 - args.speed_step)
    linear = 0.0
    angular = 0.0
    status_count = 0
    twist = geometry_msgs.msg.Twist()
    should_exit = {'value': False}

    def request_exit(_signum, _frame):
        should_exit['value'] = True
        raise SystemExit(0)

    signal.signal(signal.SIGINT, request_exit)
    signal.signal(signal.SIGTERM, request_exit)
    if hasattr(signal, 'SIGHUP'):
        signal.signal(signal.SIGHUP, request_exit)

    try:
        print(HELP_TEXT)
        print(speed_status(speed, turn))

        while True:
            if should_exit['value']:
                break
            key = get_key(settings)

            if key in MOVE_BINDINGS:
                linear = MOVE_BINDINGS[key][0]
                angular = MOVE_BINDINGS[key][1]
            elif key == 'u':
                speed *= speed_up_scale
                turn *= speed_up_scale
                print(speed_status(speed, turn))
                status_count = (status_count + 1) % 15
                if status_count == 14:
                    print(HELP_TEXT)
            elif key == 'j':
                speed = max(0.01, speed * speed_down_scale)
                turn = max(0.05, turn * speed_down_scale)
                print(speed_status(speed, turn))
                status_count = (status_count + 1) % 15
                if status_count == 14:
                    print(HELP_TEXT)
            elif key in (' ', 'k'):
                linear = 0.0
                angular = 0.0
            elif key in ('q', '\x03'):
                break
            else:
                linear = 0.0
                angular = 0.0

            twist.linear.x = linear * speed
            twist.linear.y = 0.0
            twist.linear.z = 0.0
            twist.angular.x = 0.0
            twist.angular.y = 0.0
            twist.angular.z = angular * turn
            publisher.publish(twist)

    finally:
        twist.linear.x = 0.0
        twist.linear.y = 0.0
        twist.linear.z = 0.0
        twist.angular.x = 0.0
        twist.angular.y = 0.0
        twist.angular.z = 0.0
        publisher.publish(twist)
        rclpy.shutdown()
        spinner.join(timeout=2.0)
        restore_terminal_settings(settings)

    return 0


if __name__ == '__main__':
    raise SystemExit(main())
