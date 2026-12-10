# Runs ON THE PI (drive_m30.sh copies it there): M30 cloud -> 2D LaserScan for slam_toolbox, and a 10 cm voxel
# cloud (/m30/cloud) for RTAB-Map.
# The full cloud is too large to cross the hotspot, so it is flattened here and only the scan (~1 KB) goes to the laptop.
# Same idea as pointcloud_to_laserscan (not installed on the Pi, no internet): keep points in a height band above the floor,
# then take the nearest one per bearing bin. Output frame = the cloud frame (m30_0); drive_m30.sh publishes base_link -> it.
#   python3 m30_scan.py [height above floor m, default 0.391 = 11-17 floor fit on tb8]
import math, sys
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2, PointField, LaserScan

CLOUD = '/m30/points_0'
SCAN = '/m30/scan'
SENSOR_H = float(sys.argv[1]) if len(sys.argv) > 1 else 0.391
BAND = (0.20, 0.70)               # m above the floor. 0.15-1.5 took the nearest of tables, chairs and walls at
                                  # different heights, so consecutive scans disagreed: 11-23 replays, 0.20-0.70 + true height
                                  # turned a 4.8 m loop error (mapping_run2 live) into a clean map with stock slam params
HALF_FOV = math.radians(60.0)     # horizontal FOV measured 116 deg; a little margin
STEP = math.radians(0.5)          # ~320 columns over 116 deg = 0.36 deg; 0.5 deg bins never come out empty from sparsity
RANGE = (0.20, 12.0)              # 12 m = stock slam.yaml max_laser_range
CLOUD_DS = '/m30/cloud'           # downsampled 3D cloud for RTAB-Map on the laptop
VOXEL = 0.10                      # m; = RTAB-Map's Icp/VoxelSize, so RTAB-Map loses nothing it would have kept
DS_RANGE = (0.20, 10.0)           # 10 m = RTAB-Map's Icp/RangeMax


def downsample(x, y, z):
    """One point (the first) per VOXEL cube within DS_RANGE -> (N, 3) float32. Also used by the replay bag builder."""
    r = np.hypot(x, y)
    ok = np.isfinite(r) & np.isfinite(z) & (r > DS_RANGE[0]) & (r < DS_RANGE[1])
    p = np.stack([x[ok], y[ok], z[ok]], 1)
    k = np.floor(p / VOXEL).astype(np.int64) + (1 << 20)
    _, first = np.unique((k[:, 0] << 42) | (k[:, 1] << 21) | k[:, 2], return_index=True)
    return p[first].astype(np.float32)


def cloud_msg(header, p):
    c = PointCloud2(header=header, height=1, width=len(p), is_bigendian=False, point_step=12, row_step=12 * len(p),
                    is_dense=True, fields=[PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                                           for i, n in enumerate('xyz')])
    c.data = p.tobytes()
    return c


class CloudToScan(Node):
    def __init__(self):
        super().__init__('m30_scan')
        self.n_bins = int(round(2 * HALF_FOV / STEP))
        self.dtype = None
        self.pub = self.create_publisher(LaserScan, SCAN, 10)   # reliable: matches slam_toolbox and best-effort subscribers
        self.pub_ds = self.create_publisher(PointCloud2, CLOUD_DS, 5)
        # reliable: a 1.5 MB cloud is many UDP fragments, and best effort dropped ~85 % of clouds (1.3 of 9.2 Hz, 11-23);
        # the driver publishes reliable, and the 11-17 bag (reliable) lost none
        self.create_subscription(PointCloud2, CLOUD, self.on_cloud,
                                 QoSProfile(depth=2, reliability=ReliabilityPolicy.RELIABLE))

    def on_cloud(self, m):
        if self.dtype is None:
            off = {f.name: f.offset for f in m.fields}
            self.dtype = np.dtype({'names': ['x', 'y', 'z'], 'formats': ['<f4'] * 3,
                                   'offsets': [off['x'], off['y'], off['z']], 'itemsize': m.point_step})
            self.get_logger().info(f'cloud {m.width}x{m.height}, frame {m.header.frame_id}, sensor {SENSOR_H} m up')
        p = np.frombuffer(bytes(m.data), dtype=self.dtype, count=m.width * m.height)
        x, y, h = p['x'], p['y'], p['z'] + SENSOR_H
        self.pub_ds.publish(cloud_msg(m.header, downsample(x, y, p['z'])))
        r = np.hypot(x, y)
        a = np.arctan2(y, x)
        ok = np.isfinite(r) & (h > BAND[0]) & (h < BAND[1]) & (r > RANGE[0]) & (r < RANGE[1]) & (np.abs(a) < HALF_FOV)
        b = ((a[ok] + HALF_FOV) / STEP).astype(np.int64).clip(0, self.n_bins - 1)
        ranges = np.full(self.n_bins, np.inf, dtype=np.float32)
        np.minimum.at(ranges, b, r[ok].astype(np.float32))

        s = LaserScan()
        s.header = m.header
        s.angle_min, s.angle_increment = -HALF_FOV, STEP
        s.angle_max = -HALF_FOV + STEP * (self.n_bins - 1)
        s.scan_time = 1 / 9.24    # measured cloud rate 11-17
        s.range_min, s.range_max = RANGE
        s.ranges = ranges.tolist()
        self.pub.publish(s)

def main():
    rclpy.init()
    try:
        rclpy.spin(CloudToScan())
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass

if __name__ == '__main__':
    main()
