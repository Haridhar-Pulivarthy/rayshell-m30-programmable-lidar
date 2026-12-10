#!/usr/bin/env python3
# Keyboard driving that runs ON THE PI (12-09: laptop -> robot /cmd_vel not getting through, as on 12-03, and the Pi has no
# teleop_twist_keyboard). From a laptop terminal (interactive, needs the -t):
#   ssh -t -o HostKeyAlias=tb7 ubuntu@10.42.0.1 'source /etc/turtlebot4/setup.bash && python3 ~/kbd_teleop.py'
# Latched like teleop_twist_keyboard (no key-repeat needed over ssh): the last command keeps going until you change it.
# Publishes TwistStamped on /cmd_vel at 20 Hz; if this script or the ssh dies, publishing stops and the base stops.
import select
import sys
import termios
import time
import tty

import rclpy
from geometry_msgs.msg import TwistStamped

HELP = """
  w = forward (straight)     s = slow reverse      SPACE or k = STOP
  a / d = turn left / right (arc if moving, spin if stopped)
  q / e = gentle left / right (course corrections)
  + / - = speed up / down (0.05 .. 0.30 m/s)       Ctrl-C = stop and quit
"""


def main():
    rclpy.init()
    node = rclpy.create_node('kbd_teleop_pi')
    pub = node.create_publisher(TwistStamped, '/cmd_vel', 10)
    speed, lin, ang = 0.20, 0.0, 0.0
    fd = sys.stdin.fileno()
    old = termios.tcgetattr(fd)
    tty.setcbreak(fd)
    print(HELP)
    t_start, last_print = time.monotonic(), 0.0

    def send(lx, az):
        m = TwistStamped()
        m.header.stamp = node.get_clock().now().to_msg()
        m.header.frame_id = 'base_link'
        m.twist.linear.x = lx
        m.twist.angular.z = az
        pub.publish(m)

    try:
        while True:
            if select.select([sys.stdin], [], [], 0.05)[0]:
                c = sys.stdin.read(1)
                if c == 'w':
                    lin, ang = speed, 0.0
                elif c == 's':
                    lin, ang = -min(speed, 0.10), 0.0
                elif c in ' kx':
                    lin, ang = 0.0, 0.0
                elif c == 'a':
                    ang = 0.5
                elif c == 'd':
                    ang = -0.5
                elif c == 'q':
                    ang = 0.15
                elif c == 'e':
                    ang = -0.15
                elif c in '+=':
                    speed = min(0.30, round(speed + 0.05, 2))
                    lin = speed if lin > 0 else lin
                elif c == '-':
                    speed = max(0.05, round(speed - 0.05, 2))
                    lin = speed if lin > 0 else lin
            send(lin, ang)
            now = time.monotonic()
            if now - last_print > 1.0:
                subs = pub.get_subscription_count()
                warn = '  << base NOT subscribed to /cmd_vel' if subs == 0 and now - t_start > 3 else ''
                print(f'\r lin {lin:+.2f} m/s  ang {ang:+.2f} rad/s  set speed {speed:.2f}  subscribers {subs}{warn}      ',
                      end='', flush=True)
                last_print = now
    except KeyboardInterrupt:
        pass
    finally:
        for _ in range(5):
            send(0.0, 0.0)
            time.sleep(0.02)
        termios.tcsetattr(fd, termios.TCSADRAIN, old)
        print('\nstopped')
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
