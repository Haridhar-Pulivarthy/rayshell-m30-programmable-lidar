#!/usr/bin/env python3
"""Config D for Block 5: switch the M30 config live from how close the nearest thing ahead is. Runs on the LAPTOP.

Live (laptop on the robot's hotspot, drive_m30.sh <run> already recording, after GO):
    source ~/tb4/tb_env.sh && python3 ~/tb4/m30_auto.py <run>
Offline check of the rule on a recorded laptop bag (no sensor, nothing sent):
    python ~/tb4/m30_auto.py <run> --bag ~/tb4/runs/<old run>/bag

Reads /m30/scan, which the laptop already receives for its own bag, so it adds no work on the Pi beyond the
config sends. Nearest = 5th-closest forward distance among returns in a lane straight ahead, |sideways| < --lane
(0.4 m), so chairs and desks beside the lane don't count (ignores a few stray points).
  nearest < --near (2.0 m) for 3 scans in a row  -> send --near-cfg (D_NEAR = the near-range configuration with its own tag)
  nearest > --far  (2.6 m) for 10 scans (~1 s)   -> send --far-cfg  (D_FAR = the far-range configuration with its own tag)
Gap between 2.0 and 2.6 m = hysteresis, so it can't flap. Switch latency is ~1.2 s (Day 1), so the near config lands
when a walker at ~1 m/s is at ~1 m. Sends go through `m30_cfg.sh set <cfg> <run>`, so they land in configs.log like a
sweep's (m30_scene.py / latency analysis work unchanged). Decisions are logged to runs/<run>/auto.log.
Sets --far-cfg at start. Ctrl-C stops and puts the sensor back on DEFAULT.
"""
import argparse
import subprocess
import threading
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
NEAR_N, FAR_N = 3, 10


class Rule:
    def __init__(self, a, send):
        self.a, self.send = a, send
        self.state = "far"
        self.cnt = 0
        self.log = open(HERE / "runs" / a.run / "auto.log", "a")

    def nearest(self, ranges, amin, ainc):
        r = np.asarray(ranges, float)
        ang = amin + ainc * np.arange(len(r))
        x, y = r * np.cos(ang), r * np.sin(ang)
        ok = np.isfinite(r) & (r > 0.35) & (np.abs(y) < self.a.lane) & (x > 0)
        x = np.sort(x[ok])
        return float(x[4]) if len(x) >= 5 else float("inf")

    def update(self, t, ranges, amin, ainc):
        d = self.nearest(ranges, amin, ainc)
        want = self.state
        if self.state == "far":
            self.cnt = self.cnt + 1 if d < self.a.near else 0
            if self.cnt >= NEAR_N:
                want = "near"
        else:
            self.cnt = self.cnt + 1 if d > self.a.far else 0
            if self.cnt >= FAR_N:
                want = "far"
        if want != self.state:
            self.state, self.cnt = want, 0
            cfg = self.a.near_cfg if want == "near" else self.a.far_cfg
            msg = f"{t:.3f} nearest={d:.2f} m -> {want} ({cfg})"
            print(msg, flush=True)
            self.log.write(msg + "\n")
            self.log.flush()
            self.send(cfg)
        return d


class Sender:
    """One send at a time in the background; if the wanted config changed while a send was running, send it after."""
    def __init__(self, run):
        self.run, self.want, self.sent, self.busy = run, None, None, False
        self.lock = threading.Lock()

    def __call__(self, cfg):
        with self.lock:
            self.want = cfg
            if self.busy:
                return
            self.busy = True
        threading.Thread(target=self._loop, daemon=True).start()

    def _loop(self):
        while True:
            with self.lock:
                cfg = self.want
                if cfg == self.sent:
                    self.busy = False
                    return
            out = subprocess.run(["bash", str(HERE / "m30_cfg.sh"), "set", cfg, self.run],
                                 capture_output=True, text=True).stdout.strip().splitlines()
            print("   ", out[-1] if out else "(no output)", flush=True)
            self.sent = cfg


def offline(a):
    from rosbags.highlevel import AnyReader
    from rosbags.typesys import Stores, get_typestore
    sent = []
    rule = Rule(a, lambda c: sent.append(c))
    ds = []
    with AnyReader([Path(a.bag)], default_typestore=get_typestore(Stores.ROS2_JAZZY)) as r:
        conns = [c for c in r.connections if c.topic == "/m30/scan"]
        for c, t, raw in r.messages(connections=conns):
            m = r.deserialize(raw, c.msgtype)
            ds.append(rule.update(t / 1e9, m.ranges, m.angle_min, m.angle_increment))
    ds = np.array(ds)
    print(f"{len(ds)} scans; nearest ahead: median {np.median(ds):.2f} m, min {ds.min():.2f} m; sends: {sent}")


def live(a):
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan
    send = Sender(a.run)
    rule = Rule(a, send)
    send(a.far_cfg)
    rclpy.init()
    node = rclpy.create_node("m30_auto")
    last = [0.0]

    def cb(m):
        d = rule.update(time.time(), m.ranges, m.angle_min, m.angle_increment)
        if time.time() - last[0] > 1.0:
            print(f"  nearest {d:5.2f} m  [{rule.state}]", flush=True)
            last[0] = time.time()

    node.create_subscription(LaserScan, "/m30/scan", cb, qos_profile_sensor_data)
    print(f"watching /m30/scan: near < {a.near} m -> {a.near_cfg}, far > {a.far} m -> {a.far_cfg}. Ctrl-C to stop.")
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        print("stopping: sensor back to DEFAULT")
        subprocess.run(["bash", str(HERE / "m30_cfg.sh"), "set", "DEFAULT", a.run])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("run")
    ap.add_argument("--near", type=float, default=2.0)
    ap.add_argument("--far", type=float, default=2.6)
    ap.add_argument("--lane", type=float, default=0.4, help="half-width (m) of the walking lane straight ahead")
    ap.add_argument("--near-cfg", default="D_NEAR")
    ap.add_argument("--far-cfg", default="D_FAR")
    ap.add_argument("--bag", help="offline: replay this laptop bag's /m30/scan through the rule, send nothing")
    a = ap.parse_args()
    (HERE / "runs" / a.run).mkdir(parents=True, exist_ok=True)
    offline(a) if a.bag else live(a)


if __name__ == "__main__":
    main()
