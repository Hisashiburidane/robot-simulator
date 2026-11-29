import json
import unittest

from sim.engine import BASE_COLLISION_RADIUS, Planar
from sim.fleet import FleetRuntime, RobotSpawn


SCENARIO = {
    "version": 1, "layout": "corridor", "seed": 4,
    "initial_pose": {"x": 0, "y": 0, "yaw": 0},
    "sensor": {"noise": 0, "dropout": 0, "drift": 0}, "fixtures": [],
}


class FleetRuntimeTests(unittest.TestCase):
    def make_fleet(self, left=-1, right=1):
        fleet = FleetRuntime()
        fleet.reset(SCENARIO, (RobotSpawn("alpha", Planar(x=left, y=-1)), RobotSpawn("beta", Planar(x=right, y=-1))))
        return fleet

    def test_namespaced_publish_isolated_and_output_is_namespaced(self):
        fleet = self.make_fleet(-2, 2)
        output = []
        peer = fleet.attach("alpha", output.append)
        fleet.receive("alpha", peer, json.dumps({
            "op": "subscribe", "topic": "/alpha/scan", "id": "scan",
        }))
        fleet.receive("alpha", peer, json.dumps({
            "op": "publish", "topic": "/alpha/cmd_vel",
            "msg": {"linear": {"x": 0.5}},
        }))
        for _ in range(10):
            fleet.advance()
        alpha, beta = fleet.robots["alpha"][0], fleet.robots["beta"][0]
        self.assertGreater(alpha.truth.x, -2)
        self.assertEqual(beta.truth.x, 2)
        self.assertTrue(any(json.loads(item).get("topic") == "/alpha/scan" for item in output))

    def test_robots_collide_and_are_visible_to_each_others_lidar(self):
        fleet = self.make_fleet()
        peers = {}
        outputs = {"alpha": [], "beta": []}
        for name, speed in (("alpha", 0.9), ("beta", -0.9)):
            peers[name] = fleet.attach(name, outputs[name].append)
            fleet.receive(name, peers[name], json.dumps({
                "op": "subscribe", "topic": f"/{name}/scan", "id": "scan",
            }))
            fleet.receive(name, peers[name], json.dumps({
                "op": "publish", "topic": f"/{name}/cmd_vel",
                "msg": {"linear": {"x": speed}},
            }))
        for tick in range(40):
            if tick == 20:
                for name, speed in (("alpha", 0.9), ("beta", -0.9)):
                    fleet.receive(name, peers[name], json.dumps({
                        "op": "publish", "topic": f"/{name}/cmd_vel",
                        "msg": {"linear": {"x": speed}},
                    }))
            fleet.advance()
        left, right = fleet.robots["alpha"][0], fleet.robots["beta"][0]
        self.assertTrue(left.collision or right.collision)
        self.assertGreaterEqual(right.truth.x - left.truth.x, 1.2)
        expected_range = right.truth.x - left.truth.x - BASE_COLLISION_RADIUS
        for name in ("alpha", "beta"):
            scans = [packet["msg"]["ranges"] for raw in outputs[name]
                     if (packet := json.loads(raw)).get("topic") == f"/{name}/scan"]
            self.assertTrue(scans)
            # Both robots face +x. Check the ray pointing at the other robot's near face.
            ray = len(scans[-1]) // 2 if name == "alpha" else 0
            self.assertAlmostEqual(scans[-1][ray], expected_range, places=3)

    def test_rejects_duplicate_or_invalid_namespaces(self):
        fleet = FleetRuntime()
        with self.assertRaisesRegex(ValueError, "unique"):
            fleet.reset(SCENARIO, (RobotSpawn("bot", Planar()), RobotSpawn("bot", Planar(x=2))))
        with self.assertRaisesRegex(ValueError, "namespace"):
            RobotSpawn("bad/name", Planar())


if __name__ == "__main__":
    unittest.main()
