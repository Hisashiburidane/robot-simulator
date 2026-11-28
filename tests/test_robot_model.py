import importlib.util
import math
import unittest

from sim.engine import Planar
from sim.robot_model import GaitJointController, JOINT_NAMES, PyBulletBackend, PyBulletLidar


class GaitJointControllerTests(unittest.TestCase):
    def test_maps_velocity_to_all_limited_joint_targets_and_feedback(self):
        controller = GaitJointController()
        targets = controller.targets(Planar(x=0.4, y=0.1), 0.02)
        self.assertEqual(set(targets), set(JOINT_NAMES))
        self.assertTrue(all(-1.8 <= target <= 0.9 for target in targets.values()))
        controller.observe(targets, 123)
        self.assertEqual(controller.last_stamp_ns, 123)
        self.assertEqual(controller.last_feedback, targets)


@unittest.skipUnless(importlib.util.find_spec("pybullet"), "install the optional physics extra")
class PyBulletBackendTests(unittest.TestCase):
    def test_direct_backend_loads_model_steps_and_samples_lidar(self):
        with PyBulletBackend() as physics:
            targets = GaitJointController().targets(Planar(), 0.02)
            physics.step(targets, 0.02)
            truth = physics.ground_truth()
            self.assertEqual(set(truth["joints"]), set(JOINT_NAMES))
            self.assertEqual(set(truth["foot_contacts"]), {"fl_foot", "fr_foot", "rl_foot", "rr_foot"})
            self.assertTrue(all(math.isfinite(value) for value in truth["position"]))
            scan = PyBulletLidar(rays=16).sample(physics)
            self.assertEqual(len(scan), 16)
            self.assertTrue(all(math.isinf(value) or 0.12 <= value <= 6.0 for value in scan))

    def test_stairs_and_slope_courses_build(self):
        for terrain in ("stairs", "slope"):
            with self.subTest(terrain=terrain), PyBulletBackend(terrain=terrain) as physics:
                for _ in range(100):
                    physics.step({}, 0.02)
                self.assertGreater(physics.ground_truth()["contact_count"], 0)


if __name__ == "__main__":
    unittest.main()
