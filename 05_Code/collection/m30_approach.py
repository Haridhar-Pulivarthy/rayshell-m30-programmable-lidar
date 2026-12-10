#!/usr/bin/env python3
"""Block 4: drive the robot straight ahead at a steady slow speed, then stop. Runs on the LAPTOP.

    source ~/tb4/tb_env.sh && python3 ~/tb4/m30_approach.py --dist 4.7            # forward 4.7 m at 0.1 m/s
    source ~/tb4/tb_env.sh && python3 ~/tb4/m30_approach.py --dist 4.7 --back     # reverse to the start mark

Stops at whichever comes first: --dist of wheel odometry, the nearest return in the lane ahead (from /m30/scan, as
m30_auto.py) closer than --stop m (forward only), or Ctrl-C. A gamepad press still overrides it (both publish /cmd_vel),
so keep the controller in hand. Logs start/stop (laptop clock) to stdout.
"""
import argparse
import math
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Twist, TwistStamped  # the robot's /cmd_vel is stamped (laptop_teleop.yaml publish_stamped_twist)
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--dist", type=float, required=True, help="m to drive (wheel odometry)")
    ap.add_argument("--speed", type=float, default=0.1)
    ap.add_argument("--stop", type=float, default=0.33, help="forward: stop when something in the lane is this close (m)")
    ap.add_argument("--lane", type=float, default=0.3)
    ap.add_argument("--back", action="store_true")
    ap.add_argument("--unstamped", action="store_true", help="publish plain Twist on /cmd_vel_unstamped (TB7 base, Iron software)")
    a = ap.parse_args()
    rclpy.init()
    n = rclpy.create_node("m30_approach")
    pub = n.create_publisher(Twist, "/cmd_vel_unstamped", 10) if a.unstamped else n.create_publisher(TwistStamped, "/cmd_vel", 10)
    st = dict(p0=None, p=None, near=math.inf, low=0, yaw=None, yaw0=None)

    def odom(m):
        p = m.pose.pose.position
        q = m.pose.pose.orientation
        st["p"] = (p.x, p.y)
        st["yaw"] = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        if st["yaw0"] is None:
            st["yaw0"] = st["yaw"]
        if st["p0"] is None:
            st["p0"] = st["p"]

    def scan(m):
        r = np.asarray(m.ranges, float)
        ang = m.angle_min + m.angle_increment * np.arange(len(r))
        x, y = r * np.cos(ang), r * np.sin(ang)
        ok = np.isfinite(r) & (r > 0.30) & (np.abs(y) < a.lane) & (x > 0)   # < 0.3 m: stray returns (12-02 false stop at 0.27 m)
        xs = np.sort(x[ok])
        d = float(xs[4]) if len(xs) >= 5 else math.inf
        st["low"] = st["low"] + 1 if d < a.stop else 0     # obstacle only if 3 scans in a row agree
        st["near"] = d

    n.create_subscription(Odometry, "/odom", odom, qos_profile_sensor_data)
    n.create_subscription(LaserScan, "/m30/scan", scan, qos_profile_sensor_data)
    t_end = time.time() + 5
    while st["p0"] is None and time.time() < t_end:
        rclpy.spin_once(n, timeout_sec=0.1)
    if st["p0"] is None:
        raise SystemExit("no /odom: is drive_m30.sh running and the laptop on the robot's hotspot?")
    v = -a.speed if a.back else a.speed

    def twist(x):
        # heading hold: steer back to the start heading (wheel imbalance made 12 m drives curve, 12-03)
        w = 0.0
        if x != 0.0 and st["yaw"] is not None:
            e = math.atan2(math.sin(st["yaw"] - st["yaw0"]), math.cos(st["yaw"] - st["yaw0"]))
            w = max(-0.3, min(0.3, -1.5 * e))
        if a.unstamped:
            u = Twist(); u.linear.x = x; u.angular.z = w; return u
        m = TwistStamped()
        m.header.stamp = n.get_clock().now().to_msg()
        m.header.frame_id = "base_link"
        m.twist.linear.x = x
        m.twist.angular.z = w
        return m
    print(f"{time.time():.3f} start: {'back' if a.back else 'forward'} {a.dist} m at {a.speed} m/s", flush=True)
    why, last = "?", 0.0
    try:
        while True:
            rclpy.spin_once(n, timeout_sec=0.02)
            d = math.dist(st["p"], st["p0"])
            if d >= a.dist:
                why = f"distance {d:.2f} m"
                break
            if not a.back and st["low"] >= 3:
                why = f"obstacle at {st['near']:.2f} m"
                break
            pub.publish(twist(v))
            if time.time() - last > 1.0:
                print(f"  driven {d:4.2f} m, nearest ahead {st['near']:.2f} m, heading {math.degrees(st['yaw'] - st['yaw0']):+.1f} deg", flush=True)
                last = time.time()
            time.sleep(0.03)
    except KeyboardInterrupt:
        why = "Ctrl-C"
    finally:
        for _ in range(10):
            pub.publish(twist(0.0))
            time.sleep(0.02)
        print(f"{time.time():.3f} stop: {why}", flush=True)


if __name__ == "__main__":
    main()
