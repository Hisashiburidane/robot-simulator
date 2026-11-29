import base64
import importlib.util
import math
import unittest

from sim.engine import Planar
from sim.robot_model import (
    FourLegRuntime, GaitJointController, JOINT_NAMES, PyBulletBackend, SensorErrorProfile, SensorMount,
    PyBulletDeviceSuite, PyBulletLidar,
)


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
    def test_four_leg_runtime_connects_command_controller_and_joint_feedback(self):
        with FourLegRuntime() as runtime:
            runtime.command(Planar(x=0.2, yaw=0.1))
            state = runtime.advance()
            self.assertEqual(state["stamp_ns"], 20_000_000)
            self.assertEqual(set(state["joint_targets_rad"]), set(JOINT_NAMES))
            self.assertEqual(set(state["joint_feedback_rad"]), set(JOINT_NAMES))
            self.assertEqual(runtime.controller.last_feedback, state["joint_feedback_rad"])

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
            devices = PyBulletDeviceSuite(width=64, height=48).sample(40_000_000, physics)
            self.assertEqual(len(devices["/scan"]["ranges"]), 360)
            self.assertIn("linear_acceleration", devices["/imu/data"])
            self.assertIn("range", devices["/ultrasonic"])
            image = base64.b64decode(devices["/image_raw"]["data"])
            self.assertEqual(len(image), 64 * 48 * 3)
            self.assertEqual(devices["/camera_info"]["width"], 64)

    def test_sensor_errors_are_seeded_clamped_and_reported_in_covariance(self):
        errors = SensorErrorProfile(lidar_std_m=0.015, imu_gyro_bias_rad_s=(0.1, 0, 0),
            imu_gyro_std_rad_s=0.02, imu_acceleration_bias_m_s2=(0, 0, 0.3),
            imu_acceleration_std_m_s2=0.1, ultrasonic_bias_m=0.04, ultrasonic_std_m=0.01)
        with PyBulletBackend() as physics:
            clean = PyBulletDeviceSuite(width=32, height=32, seed=11).sample(20_000_000, physics, camera=False)
            first_suite = PyBulletDeviceSuite(width=32, height=32, seed=11, errors=errors)
            second_suite = PyBulletDeviceSuite(width=32, height=32, seed=11, errors=errors)
            first = first_suite.sample(20_000_000, physics, camera=False)
            second = second_suite.sample(20_000_000, physics, camera=False)
            self.assertEqual(first, second)
            self.assertAlmostEqual(first["/imu/data"]["angular_velocity"]["x"]
                - clean["/imu/data"]["angular_velocity"]["x"], 0.1, delta=0.08)
            self.assertEqual(first["/imu/data"]["angular_velocity_covariance"][0], 0.0004)
            self.assertAlmostEqual(first["/imu/data"]["linear_acceleration_covariance"][0], 0.01)
            self.assertTrue(0.02 <= first["/ultrasonic"]["range"] <= 4.0)
            self.assertTrue(all(0.12 <= value <= 6.0 or math.isinf(value)
                                for value in first["/scan"]["ranges"]))
            dropout = PyBulletLidar(rays=8, errors=SensorErrorProfile(lidar_dropout_probability=1.0))
            self.assertTrue(all(math.isinf(value) for value in dropout.sample(physics)))

    def test_sensor_error_profile_rejects_invalid_values(self):
        with self.assertRaises(ValueError):
            SensorErrorProfile(lidar_dropout_probability=1.1)
        with self.assertRaises(ValueError):
            SensorErrorProfile(imu_gyro_std_rad_s=-0.1)

    def test_sensor_mount_changes_ultrasonic_ray_and_invalid_mounts_are_rejected(self):
        with PyBulletBackend() as physics:
            shape = physics.bullet.createCollisionShape(physics.bullet.GEOM_BOX,
                halfExtents=(0.1, 0.1, 0.3), physicsClientId=physics.client)
            physics.bullet.createMultiBody(baseMass=0, baseCollisionShapeIndex=shape,
                basePosition=(0.33, 1.0, 0.59), physicsClientId=physics.client)
            default = PyBulletDeviceSuite(width=32, height=32).sample(
                20_000_000, physics, camera=False)["/ultrasonic"]["range"]
            rotated = PyBulletDeviceSuite(width=32, height=32,
                mounts={"ultrasonic": SensorMount((0.33, 0.0, 0.29), (0, 0, math.pi / 2))})
            mounted = rotated.sample(20_000_000, physics, camera=False)["/ultrasonic"]["range"]
            self.assertEqual(default, 4.0)
            self.assertAlmostEqual(mounted, 0.9, delta=0.03)
        with self.assertRaises(ValueError):
            SensorMount((0.0, 0.0), (0.0, 0.0, 0.0))

    def test_stairs_and_slope_courses_build(self):
        for terrain in ("stairs", "slope"):
            with self.subTest(terrain=terrain), PyBulletBackend(terrain=terrain) as physics:
                for _ in range(100):
                    physics.step({}, 0.02)
                self.assertGreater(physics.ground_truth()["contact_count"], 0)


if __name__ == "__main__":
    unittest.main()
