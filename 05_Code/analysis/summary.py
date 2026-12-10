# Run summary from a drive.sh run dir: duration, battery, path length, and the return-to-X error.
# The robot starts and ends on the taped X, so the end pose minus the start pose is the drift.
"""Run summary for a mapping run folder: duration, battery, path length and the return-to-start error.

    python summary.py <run folder>

The robot starts and ends on the taped X, so the end pose minus the start pose is the drift. Prints to the terminal."""
import math, sys
from pathlib import Path
from bagread import messages, Poses

def ang(a):
    return math.degrees(math.atan2(math.sin(a), math.cos(a)))

def main(run):
    run = Path(run)
    poses = Poses()
    first = {}
    last = {}
    batt = []
    path, prev = 0.0, None
    t0 = t1 = None
    for topic, m, t in messages(str(run / 'bag'), {'/tf', '/battery_state'}):
        t0 = t if t0 is None else t0
        t1 = t
        if topic == '/battery_state':
            batt.append(m.percentage)
        else:
            poses.feed(m)
            for frame, p in (('map', poses.map), ('odom', poses.odom)):
                if p is not None:
                    first.setdefault(frame, p)
                    last[frame] = p
            if poses.odom is not None:
                if prev is not None:
                    path += math.dist(prev[:2], poses.odom[:2])
                prev = poses.odom
    print(f'run           {run.name}')
    print(f'duration      {(t1 - t0) / 60:.1f} min' if t0 is not None else 'duration      ? (empty bag)')
    if batt:
        print(f'battery       {batt[0] * 100:.0f}% -> {batt[-1] * 100:.0f}%')
    print(f'path (odom)   {path:.1f} m')
    for frame, label in (('map', 'SLAM (map)'), ('odom', 'wheel odom')):
        if frame in first:
            a, b = first[frame], last[frame]
            print(f'X error {label:12s} {math.dist(a[:2], b[:2]) * 100:5.1f} cm, heading {ang(b[2] - a[2]):+5.1f} deg')
        else:
            print(f'X error {label:12s} no {frame} pose in the bag')
    print(f"map           {'saved' if (run / 'map.yaml').exists() else 'MISSING'}")

if __name__ == '__main__':
    main(sys.argv[1])
