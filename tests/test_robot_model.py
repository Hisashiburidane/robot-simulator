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


class SensorConfigurationTests(unittest.TestCase):
    def test_sensor_error_profile_rejects_invalid_values(self):
        with self.assertRaises(ValueError):
            SensorErrorProfile(lidar_dropout_probability=1.1)
        with self.assertRaises(ValueError):
            SensorErrorProfile(imu_gyro_std_rad_s=-0.1)

    def test_static_tf_export_has_expected_frames_and_normalized_camera_rotation(self):
        suite = PyBulletDeviceSuite(seed=29)
        frames = suite.static_transforms()["transforms"]
        self.assertEqual({item["child_frame_id"] for item in frames},
            {"laser", "imu_link", "ultrasonic_link", "camera_optical_frame"})
        camera_q = frames[-1]["transform"]["rotation"]
        norm = sum(camera_q[axis] ** 2 for axis in ("x", "y", "z", "w"))
        self.assertAlmostEqual(norm, 1.0)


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

    def test_static_tf_export_and_random_walk_are_repeatable(self):
        profile = SensorErrorProfile(imu_gyro_bias_walk_rad_s_sqrt_s=0.3,
            imu_acceleration_bias_walk_m_s2_sqrt_s=0.7, ultrasonic_bias_walk_m_sqrt_s=0.1)
        first = PyBulletDeviceSuite(seed=29, errors=profile)
        second = PyBulletDeviceSuite(seed=29, errors=profile)
        self.assertEqual(first.static_transforms(), second.static_transforms())
        with PyBulletBackend(gravity=0) as physics:
            a1 = first.sample(20_000_000, physics, camera=False)["/imu/data"]["angular_velocity"]
            b1 = second.sample(20_000_000, physics, camera=False)["/imu/data"]["angular_velocity"]
            a2 = first.sample(40_000_000, physics, camera=False)["/imu/data"]["angular_velocity"]
            b2 = second.sample(40_000_000, physics, camera=False)["/imu/data"]["angular_velocity"]
            self.assertEqual(a1, b1)
            self.assertEqual(a2, b2)
            self.assertNotEqual(a1, a2)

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

    def test_imu_offset_measures_tangential_acceleration(self):
        with PyBulletBackend(gravity=0) as physics:
            centered = PyBulletDeviceSuite(mounts={"imu": SensorMount((0, 0, 0))})
            offset = PyBulletDeviceSuite(mounts={"imu": SensorMount((0.2, 0, 0))})
            for suite in (centered, offset):
                suite.sample(20_000_000, physics, camera=False)
            physics.bullet.resetBaseVelocity(physics.robot_id, angularVelocity=(0, 0, 1),
                                             physicsClientId=physics.client)
            center_imu = centered.sample(40_000_000, physics, camera=False)["/imu/data"]
            offset_imu = offset.sample(40_000_000, physics, camera=False)["/imu/data"]
            self.assertAlmostEqual(center_imu["linear_acceleration"]["y"], 0)
            self.assertAlmostEqual(offset_imu["linear_acceleration"]["y"], 10, places=4)

    def test_camera_noise_is_repeatable_and_scene_geometry_occludes_view(self):
        with PyBulletBackend(gravity=0) as physics:
            clean_suite = PyBulletDeviceSuite(width=48, height=40, seed=17)
            clear = base64.b64decode(clean_suite.sample(20_000_000, physics)["/image_raw"]["data"])
            noisy_a = PyBulletDeviceSuite(width=48, height=40, seed=17,
                errors=SensorErrorProfile(camera_pixel_std=9))
            noisy_b = PyBulletDeviceSuite(width=48, height=40, seed=17,
                errors=SensorErrorProfile(camera_pixel_std=9))
            first = noisy_a.sample(20_000_000, physics)["/image_raw"]["data"]
            second = noisy_b.sample(20_000_000, physics)["/image_raw"]["data"]
            self.assertEqual(first, second)
            self.assertNotEqual(base64.b64decode(first), clear)
            before_occlusion = base64.b64decode(clean_suite.sample(40_000_000, physics)["/image_raw"]["data"])
            bullet = physics.bullet
            collision = bullet.createCollisionShape(bullet.GEOM_BOX, halfExtents=(0.12, 0.18, 0.18),
                physicsClientId=physics.client)
            visual = bullet.createVisualShape(bullet.GEOM_BOX, halfExtents=(0.12, 0.18, 0.18),
                rgbaColor=(0.9, 0.1, 0.1, 1), physicsClientId=physics.client)
            bullet.createMultiBody(baseMass=0, baseCollisionShapeIndex=collision,
                baseVisualShapeIndex=visual, basePosition=(1.0, 0, 0.79), physicsClientId=physics.client)
            after_occlusion = base64.b64decode(clean_suite.sample(60_000_000, physics)["/image_raw"]["data"])
            self.assertNotEqual(before_occlusion, after_occlusion)
            dropout = PyBulletDeviceSuite(width=48, height=40, seed=17,
                errors=SensorErrorProfile(camera_dropout_probability=1))
            self.assertEqual(dropout.sample(20_000_000, physics),
                             dropout.sample(20_000_000, physics, camera=False))

    def test_touch_tracks_bumper_contact_and_ignores_feet(self):
        with FourLegRuntime(backend=PyBulletBackend(with_bumper=True)) as runtime:
            for _ in range(60):
                truth = runtime.advance()["ground_truth"]
            physics = runtime.backend
            suite = PyBulletDeviceSuite()
            self.assertTrue(any(truth["foot_contacts"].values()))
            self.assertFalse(suite.sample(runtime.stamp_ns, physics, camera=False)["/touch"]["data"])
            bullet = physics.bullet
            bounds = bullet.getAABB(physics.robot_id, physics.touch_link_index, physicsClientId=physics.client)
            center_y, center_z = ((bounds[0][i] + bounds[1][i]) / 2 for i in (1, 2))
            wall_shape = bullet.createCollisionShape(bullet.GEOM_BOX,
                halfExtents=(0.02, 0.03, 0.02), physicsClientId=physics.client)
            wall = bullet.createMultiBody(baseMass=0, baseCollisionShapeIndex=wall_shape,
                basePosition=(bounds[1][0] + 0.015, center_y, center_z), physicsClientId=physics.client)
            # Observe collision detection before the solver can push the robot away.
            bullet.performCollisionDetection(physicsClientId=physics.client)
            self.assertTrue(suite.sample(runtime.stamp_ns, physics, camera=False)["/touch"]["data"])
            bullet.removeBody(wall, physicsClientId=physics.client)
            bullet.performCollisionDetection(physicsClientId=physics.client)
            self.assertFalse(suite.sample(runtime.stamp_ns, physics, camera=False)["/touch"]["data"])

    def test_arm_gripper_contacts_carries_and_releases_payload(self):
        with PyBulletBackend(with_arm=True, fixed_base=True, gravity=0) as physics:
            bullet = physics.bullet
            targets = physics.arm_target(0.38, 0.04, 0.0)
            self.assertEqual(set(targets), {"arm_base_joint", "arm_shoulder_joint", "arm_elbow_joint"})
            for _ in range(100):
                physics.step(targets, 0.02)
            arm_state = physics.ground_truth()["arm_joints"]
            for name, target in targets.items():
                self.assertAlmostEqual(arm_state[name][0], target, delta=0.08)
            grip_link = bullet.getLinkState(physics.robot_id, physics.gripper_base_index,
                computeForwardKinematics=True, physicsClientId=physics.client)
            payload_position = bullet.multiplyTransforms(grip_link[4], grip_link[5],
                (0.07, 0, 0), (0, 0, 0, 1))[0]
            self.assertLess(math.dist(payload_position, (0.38, 0.04, 0.30)), 0.005)
            payload = physics.create_payload(tuple(payload_position), size=0.04)
            physics.step(targets)
            self.assertIsNone(physics.grasped_body)
            physics.set_gripper_opening(0.004)
            for _ in range(80):
                physics.step(targets, 0.02)
            self.assertEqual(physics.grasped_body, payload)
            held_before = bullet.getBasePositionAndOrientation(payload,
                physicsClientId=physics.client)[0]
            moved = {**targets, "arm_base_joint": targets["arm_base_joint"] - 0.2}
            for _ in range(80):
                physics.step(moved, 0.02)
            held_after = bullet.getBasePositionAndOrientation(payload,
                physicsClientId=physics.client)[0]
            self.assertGreater(math.dist(held_before, held_after), 0.03)
            physics.set_gripper_opening(0.074)
            bullet.setGravity(0, 0, -9.81, physicsClientId=physics.client)
            for _ in range(30):
                physics.step(moved)
            self.assertIsNone(physics.grasped_body)
            released, _ = bullet.getBasePositionAndOrientation(payload, physicsClientId=physics.client)
            self.assertLess(released[2], held_after[2] - 0.05)
            with self.assertRaises(ValueError):
                physics.arm_target(1.0, 0.0, 0.0)

    def test_stairs_and_slope_courses_build(self):
        for terrain in ("stairs", "slope"):
            with self.subTest(terrain=terrain), PyBulletBackend(terrain=terrain) as physics:
                for _ in range(100):
                    physics.step({}, 0.02)
                self.assertGreater(physics.ground_truth()["contact_count"], 0)


if __name__ == "__main__":
    unittest.main()
