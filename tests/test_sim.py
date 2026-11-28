import json
import math
import subprocess
import sys
import unittest

from sim.engine import Simulator, WATCHDOG_TICKS
from sim.protocol import Bridge
from sim.world import Box, LIDAR


class RuntimeEntryPointTests(unittest.TestCase):
    def test_fixed_step_report_without_site_packages(self):
        command = [sys.executable, "-S", "-m", "sim", "--steps", "10"]

        def report():
            result = subprocess.run(command, check=True, capture_output=True, text=True, timeout=5)
            return json.loads(result.stdout)

        first = report()
        self.assertEqual(first, report())
        self.assertEqual(first["steps"], 10)
        self.assertEqual(first["sim_time_ns"], 200_000_000)
        self.assertEqual(first["state"]["layout"], "warehouse")
        self.assertIn("/map", first["sampled_topics"])
        self.assertIn("/scan", first["sampled_topics"])


class EngineTests(unittest.TestCase):
    def test_ray_box_parallel_and_outside(self):
        box = Box(2, 0, 1, 1)
        self.assertEqual(box.distance(0, 0, 1, 0), 1.5)
        self.assertEqual(box.distance(0, 1, 1, 0), math.inf)
        self.assertEqual(box.distance(0, 0, -1, 0), math.inf)

    def test_motion_and_timeout(self):
        sim = Simulator()
        x = sim.truth.x
        sim.drive({"linear": {"x": 0.5}}, "peer")
        for _ in range(WATCHDOG_TICKS):
            sim.advance()
        self.assertGreater(sim.truth.x, x)
        self.assertAlmostEqual(sim.truth.x, sim.odom.x)
        x = sim.truth.x
        sim.advance()
        self.assertEqual(sim.truth.x, x)
        self.assertFalse(sim.state()["active"])

    def test_odom_variation_and_deterministic_sensor_restart(self):
        sim = Simulator()
        sim.configure({"preset": "noisy"})
        scan = sim.scan(0)
        self.assertIn(None, scan["ranges"])
        sim.drive({"linear": {"x": 0.5}}, "peer")
        for _ in range(20):
            sim.advance()
        self.assertGreater(sim.state()["error"], 0.01)
        sim.reset()
        self.assertEqual(sim.scan(0), scan)

    def test_corridor_wall_blocks_motion(self):
        sim = Simulator()
        sim.configure({"layout": "corridor"})
        for _ in range(200):
            sim.drive({"linear": {"y": 0.65}}, "peer")
            sim.advance()
        self.assertTrue(sim.collision)
        self.assertAlmostEqual(sim.truth.y, 0.45 - 0.16 - 0.62, delta=0.015)

    def test_samples_share_timestamp_and_grid_has_observations(self):
        sim = Simulator()
        for _ in range(5):
            sim.advance()
        msgs = sim.samples(5_120_000_001)
        scan, odom, static = msgs["/scan"], msgs["/odom"], sim.static_transforms(0)
        self.assertEqual(len(scan["ranges"]), LIDAR["count"])
        self.assertAlmostEqual(scan["angle_min"] + (len(scan["ranges"]) - 1) * scan["angle_increment"], scan["angle_max"])
        self.assertEqual(scan["header"]["stamp"], {"sec": 5, "nanosec": 120_000_001})
        self.assertEqual(odom["header"]["stamp"], scan["header"]["stamp"])
        self.assertEqual(msgs["/tf"]["transforms"][0]["header"]["stamp"], scan["header"]["stamp"])
        self.assertEqual(static["transforms"][0]["child_frame_id"], scan["header"]["frame_id"])
        occupancy = msgs["/sim/map"]
        self.assertEqual(len(occupancy["data"]), occupancy["info"]["width"] * occupancy["info"]["height"])
        self.assertIn(-1, occupancy["data"])
        self.assertTrue(any(value > 70 for value in occupancy["data"]))


class BridgeTests(unittest.TestCase):
    def setUp(self):
        self.sim = Simulator()
        self.bridge = Bridge(self.sim)
        self.response = []
        self.peer = self.bridge.attach(lambda frame: self.response.append(json.loads(frame)))

    def send(self, **msg):
        self.bridge.receive(self.peer, json.dumps(msg))

    def test_discovery_and_static_tf_replay(self):
        self.send(op="call_service", service="/rosapi/topics", id="discovery")
        self.assertIn("/scan", self.response[-1]["values"]["topics"])
        self.assertEqual(self.response[-1]["id"], "discovery")
        self.bridge.emit("/tf_static", self.sim.static_transforms(0))
        self.send(op="subscribe", topic="/tf_static", type="tf2_msgs/TFMessage", id="static")
        self.assertEqual(self.response[-1]["topic"], "/tf_static")
        self.send(op="unsubscribe", topic="/tf_static", id="static")
        count = len(self.response)
        self.bridge.emit("/tf_static", self.sim.static_transforms(1))
        self.assertEqual(len(self.response), count)

    def test_publish_validation_and_latest_controller_disconnect(self):
        self.send(op="publish", topic="/scan", msg={})
        self.assertEqual(self.response[-1]["level"], "error")
        self.send(op="publish", topic="/cmd_vel", msg={"linear": "not a vector"}, id="invalid")
        self.assertEqual(self.response[-1]["id"], "invalid")
        self.send(op="publish", topic="/cmd_vel_nav", msg={"linear": {"x": 0.4}})
        self.assertTrue(self.sim.state()["active"])
        other = self.bridge.attach(lambda _: None)
        self.bridge.receive(other, '{"op":"publish","topic":"/cmd_vel","msg":{"linear":{"x":0.3}}}')
        self.bridge.detach(self.peer)
        self.assertTrue(self.sim.state()["active"])
        self.bridge.detach(other)
        self.assertFalse(self.sim.state()["active"])

    def test_failed_configuration_is_atomic_and_reset_clears_latched_map(self):
        self.send(op="call_service", service="/sim/configure", args={"preset": "noisy", "noise": 2})
        self.assertFalse(self.response[-1]["result"])
        self.assertEqual(self.sim.settings["dropout"], 0)
        self.bridge.emit("/map", {"example": True})
        self.send(op="call_service", service="/sim/reset")
        self.assertTrue(self.response[-1]["result"])
        self.assertNotIn("/map", self.bridge.latest)
        self.assertEqual(self.sim.run, 2)

    def test_throttling_and_multiple_ids(self):
        self.send(op="subscribe", topic="/scan", id="slow", throttle_rate=2000)
        self.send(op="subscribe", topic="/scan", id="fast")
        self.send(op="unsubscribe", topic="/scan", id="fast")
        self.bridge.emit("/scan", {"sample": 1})
        self.bridge.emit("/scan", {"sample": 2})
        self.assertEqual(len(self.response), 1)
        self.assertEqual(self.response[0]["msg"]["sample"], 1)


if __name__ == "__main__":
    unittest.main()
