# Status line for drive.sh: rates of the streams the run needs; prints GO once all are live.
import os, time
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy, ReliabilityPolicy
from sensor_msgs.msg import LaserScan, CompressedImage, BatteryState
from nav_msgs.msg import Odometry, OccupancyGrid

STREAMS = {'scan': (os.environ.get('SCAN_TOPIC', '/scan'), LaserScan),   # drive_m30.sh: /m30/scan
           'cam': ('/oakd/rgb/preview/image_raw/compressed', CompressedImage),
           'odom': ('/odom', Odometry)}
READY = os.environ.get('READY_FILE')   # drive_m30.sh: exists once the laptop and Pi bags subscribe to every topic
GO_FILE = os.environ.get('GO_FILE')    # auto_m30.sh: touched at GO; m30_repeat.py waits for it before driving

class Monitor(Node):
    def __init__(self):
        super().__init__('drive_monitor')
        self.n = {k: 0 for k in STREAMS}
        for k, (topic, typ) in STREAMS.items():
            self.create_subscription(typ, topic, lambda _m, k=k: self.n.__setitem__(k, self.n[k] + 1),
                                     qos_profile_sensor_data)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.maps = 0
        self.create_subscription(OccupancyGrid, '/map', lambda _m: setattr(self, 'maps', self.maps + 1), latched)
        self.batt = None
        self.create_subscription(BatteryState, '/battery_state', lambda m: setattr(self, 'batt', m.percentage),
                                 qos_profile_sensor_data)
        self.go, self.t0, self.last = False, time.time(), time.time()
        self.create_timer(2.0, self.report)

    def report(self):
        dt, self.last = time.time() - self.last, time.time()
        hz = {k: v / dt for k, v in self.n.items()}
        self.n = {k: 0 for k in self.n}
        bags = READY is None or os.path.exists(READY)
        ok = hz['scan'] > 5 and hz['cam'] > 5 and hz['odom'] > 10 and self.maps > 0 and bags
        batt = f'{self.batt * 100:.0f}%' if self.batt is not None else '?'
        line = (f"scan {hz['scan']:4.1f} Hz | cam {hz['cam']:4.1f} Hz | odom {hz['odom']:4.1f} Hz | "
                f"maps {self.maps} | battery {batt} | {time.time() - self.t0:5.0f} s")
        if READY:
            line += ' | bags ' + ('recording' if bags else 'starting')
        if ok and not self.go:
            self.go = True
            if GO_FILE:
                print('\n================  GO: recording, hands off: it drives itself after the hold  ================',
                      flush=True)
                open(GO_FILE, 'w').close()
            else:
                print('\n================  GO: recording, drive  ================', flush=True)
        if not ok:
            # cam too: the M30 scan runs docked, the camera doesn't
            hint = (' (docked? the lidar and camera only run undocked; the M30 scan takes ~15 s to start)'
                    if hz['scan'] < 1 or hz['cam'] < 1 else '')
            line = 'WAIT  ' + line + hint
        print(line, flush=True)

def main():
    rclpy.init()
    node = Monitor()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass

if __name__ == '__main__':
    main()
