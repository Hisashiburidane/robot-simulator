"""Optional PyBullet four-legged model and deterministic device adapters."""

import base64
from dataclasses import dataclass
from math import acos, atan2, ceil, cos, isfinite, pi, sin, tan
from pathlib import Path
from typing import Mapping

from sim.engine import Planar, header

MODEL_PATH = Path(__file__).resolve().parents[1] / "models/puppypi/puppypi.urdf"
LEGS = ("fl", "fr", "rl", "rr")
JOINT_NAMES = tuple(f"{leg}_{joint}" for leg in LEGS for joint in ("hip", "knee"))


@dataclass(frozen=True)
class RobotDescription:
    urdf: Path = MODEL_PATH
    root_link: str = "base_link"


class PyBulletBackend:
    """CPU-only rigid-body backend. It deliberately does not start a GUI."""

    def __init__(self, *, time_step: float = 0.02, gravity: float = -9.81, terrain: str = "flat"):
        try:
            import pybullet as bullet
            import pybullet_data
        except ImportError as error:
            raise RuntimeError("PyBullet is optional; install with `uv sync --extra physics`") from error
        self.bullet = bullet
        self.data_path = pybullet_data.getDataPath()
        self.client = bullet.connect(bullet.DIRECT)
        if self.client < 0:
            raise RuntimeError("could not create a PyBullet DIRECT client")
        self.time_step = time_step
        self.gravity = gravity
        self.terrain = terrain
        self.robot_id = None
        self.joint_indices: dict[str, int] = {}
        self.reset(RobotDescription(), Planar())

    def reset(self, description: RobotDescription, initial_pose: Planar) -> None:
        b, client = self.bullet, self.client
        b.resetSimulation(physicsClientId=client)
        b.setAdditionalSearchPath(self.data_path, physicsClientId=client)
        b.setGravity(0, 0, self.gravity, physicsClientId=client)
        self._set_time_step(self.time_step)
        b.setPhysicsEngineParameter(numSolverIterations=80, physicsClientId=client)
        b.loadURDF("plane.urdf", physicsClientId=client)
        self._add_terrain()
        pose = b.getQuaternionFromEuler((0, 0, initial_pose.yaw))
        self.robot_id = b.loadURDF(str(description.urdf), (initial_pose.x, initial_pose.y, 0.30), pose,
                                   useFixedBase=False, flags=b.URDF_USE_INERTIA_FROM_FILE,
                                   physicsClientId=client)
        self.joint_indices = {}
        for index in range(b.getNumJoints(self.robot_id, physicsClientId=client)):
            info = b.getJointInfo(self.robot_id, index, physicsClientId=client)
            name = info[1].decode("utf-8")
            if name in JOINT_NAMES:
                self.joint_indices[name] = index
        missing = set(JOINT_NAMES) - self.joint_indices.keys()
        if missing:
            raise ValueError(f"robot description is missing joints: {', '.join(sorted(missing))}")

    def _add_terrain(self) -> None:
        b, client = self.bullet, self.client
        if self.terrain == "flat":
            return
        if self.terrain == "slope":
            shape = b.createCollisionShape(b.GEOM_BOX, halfExtents=(1.8, 1.0, 0.08), physicsClientId=client)
            b.createMultiBody(baseMass=0, baseCollisionShapeIndex=shape, basePosition=(2.2, 0, 0.22),
                              baseOrientation=b.getQuaternionFromEuler((0, 0.14, 0)), physicsClientId=client)
            return
        if self.terrain == "stairs":
            for index in range(4):
                height = 0.06 * (index + 1)
                shape = b.createCollisionShape(b.GEOM_BOX, halfExtents=(0.22, 0.8, height / 2), physicsClientId=client)
                b.createMultiBody(baseMass=0, baseCollisionShapeIndex=shape,
                                  basePosition=(1.3 + 0.44 * index, 0, height / 2), physicsClientId=client)
            return
        raise ValueError("terrain must be flat, slope, or stairs")

    def _set_time_step(self, seconds: float) -> None:
        self.time_step = seconds
        self.bullet.setPhysicsEngineParameter(fixedTimeStep=seconds, numSubSteps=ceil(seconds * 240),
                                              physicsClientId=self.client)

    def step(self, joint_targets_rad: Mapping[str, float], step_seconds: float | None = None) -> None:
        if step_seconds is not None and abs(step_seconds - self.time_step) > 1e-9:
            self._set_time_step(step_seconds)
        for name, index in self.joint_indices.items():
            target = float(joint_targets_rad.get(name, 0.0))
            self.bullet.setJointMotorControl2(self.robot_id, index, self.bullet.POSITION_CONTROL,
                targetPosition=target, force=4.0, maxVelocity=8.0, physicsClientId=self.client)
        self.bullet.stepSimulation(physicsClientId=self.client)

    def raycast(self, origins: list[tuple[float, float, float]], ends: list[tuple[float, float, float]]) -> list[dict]:
        hits = self.bullet.rayTestBatch(origins, ends, physicsClientId=self.client)
        return [{"hit": item[0] >= 0, "distance": item[2], "point": tuple(item[3]),
                 "normal": tuple(item[4])} for item in hits]

    def ground_truth(self) -> Mapping[str, object]:
        b = self.bullet
        position, orientation = b.getBasePositionAndOrientation(self.robot_id, physicsClientId=self.client)
        linear, angular = b.getBaseVelocity(self.robot_id, physicsClientId=self.client)
        roll, pitch, yaw = b.getEulerFromQuaternion(orientation)
        joints = {name: b.getJointState(self.robot_id, index, physicsClientId=self.client)[:2]
                  for name, index in self.joint_indices.items()}
        contacts = b.getContactPoints(bodyA=self.robot_id, physicsClientId=self.client)
        feet = {f"{leg}_foot": False for leg in LEGS}
        foot_indices = {}
        for index in range(b.getNumJoints(self.robot_id, physicsClientId=self.client)):
            child = b.getJointInfo(self.robot_id, index, physicsClientId=self.client)[12].decode("utf-8")
            if child.endswith("_foot"):
                foot_indices[index] = child
        for contact in contacts:
            if contact[3] in foot_indices:
                feet[foot_indices[contact[3]]] = True
        return {
            "position": tuple(position), "orientation": tuple(orientation),
            "rpy": (roll, pitch, yaw), "linear_velocity": tuple(linear),
            "angular_velocity": tuple(angular), "joints": joints,
            "foot_contacts": feet, "contact_count": len(contacts),
        }

    def close(self) -> None:
        if self.client >= 0:
            self.bullet.disconnect(physicsClientId=self.client)
            self.client = -1

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()


class GaitJointController:
    """Diagonal trot with sagittal foot trajectories for the two-joint model."""

    # TODO(L4-02): Calibrate timing, stride and loading against PuppyPi servo recordings.

    def __init__(self, *, stride: float = 0.32, lift: float = 0.28, frequency_hz: float = 2.0):
        if stride <= 0 or lift < 0 or frequency_hz <= 0:
            raise ValueError("stride/frequency must be positive and lift non-negative")
        self.stride, self.lift, self.frequency_hz = stride, lift, frequency_hz
        self.phase = 0.0

    def targets(self, velocity: Planar, step_seconds: float) -> Mapping[str, float]:
        if velocity.x or velocity.yaw:
            self.phase = (self.phase + 2 * pi * self.frequency_hz * step_seconds) % (2 * pi)
        else:
            self.phase = 0.0
        targets = {}
        for leg, offset in zip(LEGS, (0, pi, pi, 0)):
            phase = self.phase + offset
            # The hips sit 0.08 m either side of the base. The model has no lateral joint.
            side = 1 if leg.endswith("l") else -1
            # Flat-ground skid steering needs extra differential travel because the
            # fore and hind feet also resist lateral motion during a turn.
            speed = velocity.x - side * 0.08 * 4.0 * velocity.yaw
            amplitude = max(-0.035, min(0.035, speed * self.stride / self.frequency_hz))
            x = amplitude * sin(phase)
            clearance = min(0.025, self.lift * abs(amplitude) * 3)
            down = 0.20 - clearance * max(0, cos(phase)) ** 2

            # Sagittal inverse kinematics for the URDF's 0.10 and 0.12 m links.
            upper, lower = 0.10, 0.12
            cosine = (x**2 + down**2 - upper**2 - lower**2) / (2 * upper * lower)
            knee = -acos(max(-1.0, min(1.0, cosine)))
            hip = atan2(-x, down) - atan2(lower * sin(knee), upper + lower * cos(knee))
            targets[f"{leg}_hip"] = max(-0.9, min(0.9, hip))
            targets[f"{leg}_knee"] = max(-1.8, min(0.4, knee))
        return targets

    def observe(self, positions_rad: Mapping[str, float], stamp_ns: int) -> None:
        self.last_feedback = {name: float(value) for name, value in positions_rad.items()}
        self.last_stamp_ns = stamp_ns


class FourLegRuntime:
    """Connect velocity commands, gait targets, joint feedback and physics steps."""

    def __init__(self, backend: PyBulletBackend | None = None,
                 controller: GaitJointController | None = None):
        self.backend = backend or PyBulletBackend()
        self.controller = controller or GaitJointController()
        self.velocity = Planar()
        self.stamp_ns = 0

    def command(self, velocity: Planar) -> None:
        if any(type(value) not in (int, float) or not isfinite(value)
               for value in (velocity.x, velocity.y, velocity.yaw)):
            raise ValueError("velocity must contain finite x, y and yaw rates")
        self.velocity = velocity

    def advance(self, step_seconds: float | None = None) -> Mapping[str, object]:
        step_seconds = self.backend.time_step if step_seconds is None else step_seconds
        if not 0 < step_seconds <= 0.2:
            raise ValueError("physics step must be between 0 and 0.2 seconds")
        targets = self.controller.targets(self.velocity, step_seconds)
        self.backend.step(targets, step_seconds)
        truth = self.backend.ground_truth()
        feedback = {name: values[0] for name, values in truth["joints"].items()}
        self.stamp_ns += round(step_seconds * 1_000_000_000)
        self.controller.observe(feedback, self.stamp_ns)
        return {"stamp_ns": self.stamp_ns, "joint_targets_rad": targets,
                "joint_feedback_rad": feedback, "ground_truth": truth}

    def close(self) -> None:
        self.backend.close()

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()


class PyBulletLidar:
    """2D horizontal ray scan in the world frame, useful for sensor pipeline tests."""

    # TODO(L4-03): Add calibrated camera/IMU/ultrasonic and arm/gripper contact adapters.

    def __init__(self, *, rays: int = 360, range_min: float = 0.12, range_max: float = 6.0,
                 height: float = 0.62):
        if rays < 8 or range_min <= 0 or range_max <= range_min:
            raise ValueError("invalid lidar geometry")
        self.rays, self.range_min, self.range_max, self.height = rays, range_min, range_max, height

    def sample(self, physics: PyBulletBackend) -> tuple[float, ...]:
        truth = physics.ground_truth()["position"]
        x, y, z = truth
        start = (x, y, z + self.height)
        yaw = physics.ground_truth()["rpy"][2]
        angles = [yaw - pi + 2 * pi * index / self.rays for index in range(self.rays)]
        ends = [(x + self.range_max * cos(angle), y + self.range_max * sin(angle), z + self.height)
                for angle in angles]
        hits = physics.raycast([start] * self.rays, ends)
        return tuple(max(self.range_min, min(self.range_max, hit["distance"] * self.range_max))
                     if hit["hit"] else self.range_max for hit in hits)


class PyBulletDeviceSuite:
    """Ray-based lidar/ultrasonic, rigid-body IMU, contacts and rendered RGB camera."""

    def __init__(self, *, width=320, height=240, fov_degrees=60, seed=0):
        if not 32 <= width <= 1280 or not 32 <= height <= 960 or not 10 <= fov_degrees <= 120:
            raise ValueError("invalid camera resolution or field of view")
        self.width, self.height, self.fov = width, height, fov_degrees
        self.lidar = PyBulletLidar()
        self.last_linear_velocity = (0.0, 0.0, 0.0)
        self.seed = seed

    def reset(self, seed: int) -> None:
        self.seed = seed
        self.last_linear_velocity = (0.0, 0.0, 0.0)

    def sample(self, stamp_ns: int, physics: PyBulletBackend, *, camera=True) -> Mapping[str, dict]:
        b = physics.bullet
        truth = physics.ground_truth()
        position, orientation = truth["position"], truth["orientation"]
        roll, pitch, yaw = truth["rpy"]
        header_doc = header(stamp_ns, "laser")
        ranges = self.lidar.sample(physics)
        scan = {
            "header": header_doc, "angle_min": -pi, "angle_max": pi - 2 * pi / self.lidar.rays,
            "angle_increment": 2 * pi / self.lidar.rays, "time_increment": 0.0,
            "scan_time": physics.time_step, "range_min": self.lidar.range_min,
            "range_max": self.lidar.range_max, "ranges": list(ranges), "intensities": [],
        }
        ultrasonic_x = position[0] + 0.33 * cos(yaw)
        ultrasonic_y = position[1] + 0.33 * sin(yaw)
        ultrasonic_origin = (ultrasonic_x, ultrasonic_y, position[2] + 0.29)
        ultrasonic_end = (ultrasonic_x + 4.0 * cos(yaw), ultrasonic_y + 4.0 * sin(yaw), position[2] + 0.29)
        ultra = physics.raycast([ultrasonic_origin], [ultrasonic_end])[0]
        linear = truth["linear_velocity"]
        acceleration = tuple((linear[index] - self.last_linear_velocity[index]) / physics.time_step
                             for index in range(3))
        self.last_linear_velocity = linear
        specific_force_world = (acceleration[0], acceleration[1], acceleration[2] - physics.gravity)
        orientation_inverse = (-orientation[0], -orientation[1], -orientation[2], orientation[3])
        specific_force_body = b.rotateVector(orientation_inverse, specific_force_world)
        imu = {
            "header": header(stamp_ns, "imu_link"), "orientation": {"x": orientation[0], "y": orientation[1], "z": orientation[2], "w": orientation[3]},
            "orientation_covariance": [0.001, 0, 0, 0, 0.001, 0, 0, 0, 0.001],
            "angular_velocity": {"x": truth["angular_velocity"][0], "y": truth["angular_velocity"][1], "z": truth["angular_velocity"][2]},
            "angular_velocity_covariance": [0.001, 0, 0, 0, 0.001, 0, 0, 0, 0.001],
            "linear_acceleration": {"x": specific_force_body[0], "y": specific_force_body[1], "z": specific_force_body[2]},
            "linear_acceleration_covariance": [0.01, 0, 0, 0, 0.01, 0, 0, 0, 0.01],
        }
        ultrasonic = {
            "header": header(stamp_ns, "ultrasonic_link"), "radiation_type": 0,
            "field_of_view": 0.38, "min_range": 0.02, "max_range": 4.0,
            "range": max(0.02, min(4.0, ultra["distance"] * 4.0)) if ultra["hit"] else 4.0,
        }
        result = {"/scan": scan, "/imu/data": imu, "/ultrasonic": ultrasonic,
                  "/touch": {"data": any(truth["foot_contacts"].values())}}
        if camera:
            eye = (position[0] + 0.32 * cos(yaw), position[1] + 0.32 * sin(yaw), position[2] + 0.49)
            target = (eye[0] + cos(yaw), eye[1] + sin(yaw), eye[2] - 0.06 * sin(pitch))
            view = b.computeViewMatrix(eye, target, (0, 0, 1))
            projection = b.computeProjectionMatrixFOV(self.fov, self.width / self.height, 0.05, 8.0)
            image = b.getCameraImage(self.width, self.height, view, projection,
                                     renderer=b.ER_TINY_RENDERER, physicsClientId=physics.client)
            rgba = bytes(image[2])
            rgb = bytes(channel for index, channel in enumerate(rgba) if index % 4 != 3)
            stamp = header(stamp_ns, "camera_optical_frame")
            result["/image_raw"] = {
                "header": stamp, "height": self.height, "width": self.width,
                "encoding": "rgb8", "is_bigendian": 0, "step": self.width * 3,
                "data": base64.b64encode(rgb).decode("ascii"),
            }
            focal = self.height / (2 * tan(self.fov * pi / 360))
            cx, cy = (self.width - 1) / 2, (self.height - 1) / 2
            result["/camera_info"] = {
                "header": stamp, "height": self.height, "width": self.width,
                "distortion_model": "plumb_bob", "d": [0.0] * 5,
                "k": [focal, 0.0, cx, 0.0, focal, cy, 0.0, 0.0, 1.0],
                "r": [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
                "p": [focal, 0.0, cx, 0.0, 0.0, focal, cy, 0.0, 0.0, 0.0, 1.0, 0.0],
            }
        return result


# TODO(L4-04): Verify accessory/action compatibility against documented PuppyPi firmware versions.
