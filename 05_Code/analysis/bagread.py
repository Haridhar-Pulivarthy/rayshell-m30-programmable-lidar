# Bag helpers for summary.py and make_video.py: message stream, and the robot's 2D pose in map and odom.
"""Bag helpers: read messages from a ROS 2 bag and track the robot's 2D pose in the map and odom frames.

Uses rosbag2_py when ROS 2 is installed and the pure-Python rosbags package otherwise, with the same interface.
Used by summary.py and metrics.py."""
import math
try:
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    def messages(bag_dir, topics):
        """(topic, msg, t_sec) in record order, for the given topics."""
        r = rosbag2_py.SequentialReader()
        r.open(rosbag2_py.StorageOptions(uri=bag_dir), rosbag2_py.ConverterOptions('', ''))
        types = {t.name: get_message(t.type) for t in r.get_all_topics_and_types() if t.name in topics}
        r.set_filter(rosbag2_py.StorageFilter(topics=list(types)))
        while r.has_next():
            topic, data, t = r.read_next()
            yield topic, deserialize_message(data, types[topic]), t * 1e-9
except ImportError:  # no ROS install (e.g. Windows): same interface via the pure-Python `rosbags` package
    from pathlib import Path
    from rosbags.highlevel import AnyReader
    from rosbags.typesys import Stores, get_typestore
    _TS = get_typestore(Stores.ROS2_JAZZY)

    def messages(bag_dir, topics):
        """(topic, msg, t_sec) in record order, for the given topics."""
        with AnyReader([Path(bag_dir)], default_typestore=_TS) as r:
            conns = [c for c in r.connections if c.topic in topics]
            for c, t, raw in r.messages(connections=conns):
                yield c.topic, r.deserialize(raw, c.msgtype), t * 1e-9

def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))

def compose(a, b):
    """2D pose a * b, poses as (x, y, yaw)."""
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], a[2] + b[2])

class Poses:
    """Feed /tf messages; .map and .odom give base_link in those frames once known."""
    def __init__(self):
        self.map_odom = None
        self.odom = None

    def feed(self, tf_msg):
        for t in tf_msg.transforms:
            p = (t.transform.translation.x, t.transform.translation.y, yaw(t.transform.rotation))
            if t.header.frame_id == 'map' and t.child_frame_id == 'odom':
                self.map_odom = p
            elif t.header.frame_id == 'odom' and t.child_frame_id == 'base_link':
                self.odom = p

    @property
    def map(self):
        if self.map_odom is None or self.odom is None:
            return None
        return compose(self.map_odom, self.odom)
