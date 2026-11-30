"""Exercise command/stop branches with fake ROS messages; no robot connection.

These tests are not a substitute for testing the real driver and transport.
"""
import importlib.util
from pathlib import Path
import sys
import tempfile
import time
from types import ModuleType, SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from core import load_config


class FakeTwist:
    def __init__(self):
        self.linear = SimpleNamespace(x=0., y=0., z=0.)
        self.angular = SimpleNamespace(x=0., y=0., z=0.)


class FakePublisher:
    def __init__(self):
        self.messages = []

    def publish(self, msg):
        self.messages.append(msg)


class FakeNode:
    def __init__(self, name):
        self.publishers = []

    def create_publisher(self, *args):
        pub = FakePublisher()
        self.publishers.append(pub)
        return pub

    def create_subscription(self, *args):
        return None

    def create_timer(self, *args):
        return None

    def get_logger(self):
        return SimpleNamespace(info=lambda _: None, warning=lambda _: None)

    def get_clock(self):
        return SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=int(time.time()*1e9)))


def load_adapter():
    modules = {}
    definitions = {
        "rclpy": dict(ok=lambda: True),
        "rclpy.node": dict(Node=FakeNode),
        "rclpy.qos": dict(qos_profile_sensor_data=None),
        "geometry_msgs.msg": dict(Twist=FakeTwist),
        "nav_msgs.msg": dict(Odometry=object),
        "sensor_msgs.msg": dict(CameraInfo=object, Image=object, Range=object),
        "vision": dict(TagDetector=lambda _: None, image_array=lambda _: None),
    }
    for name, attrs in definitions.items():
        modules[name] = ModuleType(name)
        modules[name].__dict__.update(attrs)
    spec = importlib.util.spec_from_file_location("ros_adapter_under_test", ROOT/"run_ros2.py")
    module = importlib.util.module_from_spec(spec)
    with patch.dict(sys.modules, modules):
        spec.loader.exec_module(module)
    return module


ADAPTER = load_adapter()


class AdapterTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.nodes = []

    def tearDown(self):
        for node in self.nodes:
            node.rec.close(node.state)

    def make(self, motion=False):
        cfg = load_config(ROOT/"config.json")
        args = SimpleNamespace(output=self.temp.name, run="run01" if motion else "preview",
                               enable_motion=motion, preview_seconds=20.)
        node = ADAPTER.Experiment(args, cfg)
        self.nodes.append(node)
        return node

    def ready(self, node):
        now = time.monotonic()
        node.raw = np.zeros(3)
        node.last_odom_stamp = time.time()
        node.odom_time = node.tof_time = node.tag_time = now
        node.tof = 2.
        h, _ = node.ekf.bearing_model()
        node.latest_detection = (now, h, time.time(), 2.)
        node.tick()

    def test_preview_creates_no_publisher(self):
        node = self.make()
        self.ready(node)
        node.tick()
        self.assertEqual(node.publishers, [])
        self.assertEqual(node.state, "MONITOR")
        np.testing.assert_array_equal(node.cmd, [0, 0, 0])
        self.assertEqual(node.active, 0)

    def test_tag_loss_stops_then_aborts(self):
        node = self.make(True)
        self.ready(node)
        node.tag_time = time.monotonic()-1.
        node.tick()
        self.assertEqual(node.state, "PAUSE_TAG")
        np.testing.assert_array_equal(node.cmd, [0, 0, 0])
        node.pause_since = time.monotonic()-3.
        node.tick()
        self.assertTrue(node.done)
        self.assertEqual(node.state, "ABORT_TAG_LOST")

    def test_range_abort_publishes_zero_immediately(self):
        node = self.make(True)
        self.ready(node)
        node.command([.1, 0, 0])
        ts = time.time()
        msg = SimpleNamespace(range=.09, min_range=.02, max_range=4.,
                              header=SimpleNamespace(stamp=SimpleNamespace(sec=int(ts), nanosec=int((ts-int(ts))*1e9))))
        node.on_range(msg)
        self.assertTrue(node.done)
        self.assertEqual(node.state, "ABORT_TOF")
        self.assertEqual(node.pub.messages[-1].linear.x, 0)

    def test_old_and_zero_timestamps_rejected(self):
        node = self.make()
        self.assertFalse(node.fresh_stamp(0, .5))
        self.assertFalse(node.fresh_stamp(time.time()-3, .5))
        self.assertTrue(node.fresh_stamp(time.time(), .5))

    def test_control_delay_aborts(self):
        node = self.make(True)
        self.ready(node)
        node.state = "TRACKING"
        node.last_tick = time.monotonic()-1
        node.tick()
        self.assertTrue(node.done)
        self.assertEqual(node.state, "ABORT_CONTROL_DELAY")
        np.testing.assert_array_equal(node.cmd, [0, 0, 0])


if __name__ == "__main__":
    unittest.main()
