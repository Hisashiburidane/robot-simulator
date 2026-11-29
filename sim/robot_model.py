"""Optional PyBullet four-legged model and deterministic device adapters."""

import base64
import random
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


@dataclass(frozen=True)
class SensorErrorProfile:
    """Repeatable additive sensor errors; all values use SI units."""

    lidar_std_m: float = 0.0
    lidar_dropout_probability: float = 0.0
    imu_gyro_bias_rad_s: tuple[float, float, float] = (0.0, 0.0, 0.0)
    imu_acceleration_bias_m_s2: tuple[float, float, float] = (0.0, 0.0, 0.0)
    imu_gyro_std_rad_s: float = 0.0
    imu_acceleration_std_m_s2: float = 0.0
    ultrasonic_bias_m: float = 0.0
    ultrasonic_std_m: float = 0.0

    def __post_init__(self):
        scalars = (self.lidar_std_m, self.lidar_dropout_probability, self.imu_gyro_std_rad_s,
                   self.imu_acceleration_std_m_s2, self.ultrasonic_std_m)
        vectors = (*self.imu_gyro_bias_rad_s, *self.imu_acceleration_bias_m_s2)
        if any(not isfinite(value) for value in (*scalars, *vectors, self.ultrasonic_bias_m)):
            raise ValueError("sensor error profile values must be finite")
        if any(value < 0 for value in (self.lidar_std_m, self.imu_gyro_std_rad_s,
                                       self.imu_acceleration_std_m_s2, self.ultrasonic_std_m)):
            raise ValueError("sensor noise standard deviations cannot be negative")
        if not 0 <= self.lidar_dropout_probability <= 1:
            raise ValueError("lidar dropout probability must be between 0 and 1")
        if len(self.imu_gyro_bias_rad_s) != 3 or len(self.imu_acceleration_bias_m_s2) != 3:
            raise ValueError("IMU bias vectors must contain x, y and z")


@dataclass(frozen=True)
class SensorMount:
    """Sensor pose relative to base_link: xyz metres and fixed-axis roll/pitch/yaw."""

    xyz: tuple[float, float, float]
    rpy: tuple[float, float, float] = (0.0, 0.0, 0.0)

    def __post_init__(self):
        if len(self.xyz) != 3 or len(self.rpy) != 3 or any(
            not isfinite(value) for value in (*self.xyz, *self.rpy)
        ):
            raise ValueError("sensor mount xyz and rpy must contain three finite values")


DEFAULT_SENSOR_MOUNTS = {
    "lidar": SensorMount((0.0, 0.0, 0.62)),
    "imu": SensorMount((0.0, 0.0, 0.48)),
    "ultrasonic": SensorMount((0.33, 0.0, 0.29)),
    "camera": SensorMount((0.32, 0.0, 0.49)),
}


def _sensor_world_pose(physics: "PyBulletBackend", mount: SensorMount):
    """Compose a base_link-relative mount with the simulated body pose."""
    b = physics.bullet
    truth = physics.ground_truth()
    base_position, base_orientation = truth["position"], truth["orientation"]
    local_orientation = b.getQuaternionFromEuler(mount.rpy)
    return b.multiplyTransforms(base_position, base_orientation, mount.xyz, local_orientation)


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

    def __init__(self, *, rays: int = 360, range_min: float = 0.12, range_max: float = 6.0,
                 height: float = 0.62, errors: SensorErrorProfile | None = None,
                 rng: random.Random | None = None, mount: SensorMount | None = None):
        if rays < 8 or range_min <= 0 or range_max <= range_min:
            raise ValueError("invalid lidar geometry")
        self.rays, self.range_min, self.range_max, self.height = rays, range_min, range_max, height
        self.errors = errors or SensorErrorProfile()
        self.rng = rng or random.Random(0)
        self.mount = mount or SensorMount((0.0, 0.0, height))

    def sample(self, physics: PyBulletBackend) -> tuple[float, ...]:
        b = physics.bullet
        position, orientation = _sensor_world_pose(physics, self.mount)
        local_angles = [-pi + 2 * pi * index / self.rays for index in range(self.rays)]
        local_ends = [(self.range_max * cos(angle), self.range_max * sin(angle), 0.0)
                      for angle in local_angles]
        # Apply the mount rotation to each ray endpoint while keeping one shared origin.
        origin = tuple(position)
        ends = [b.multiplyTransforms((0, 0, 0), orientation, endpoint, (0, 0, 0, 1))[0]
                for endpoint in local_ends]
        ends = [tuple(origin[axis] + endpoint[axis] for axis in range(3)) for endpoint in ends]
        hits = physics.raycast([origin] * self.rays, ends)
        ranges = []
        for hit in hits:
            if self.rng.random() < self.errors.lidar_dropout_probability:
                ranges.append(float("inf"))
            elif hit["hit"]:
                distance = hit["distance"] * self.range_max
                ranges.append(max(self.range_min, min(self.range_max,
                    distance + self.rng.gauss(0, self.errors.lidar_std_m))))
            else:
                ranges.append(self.range_max)
        return tuple(ranges)


class PyBulletDeviceSuite:
    """Ray-based lidar/ultrasonic, rigid-body IMU, contacts and rendered RGB camera."""

    # TODO(L4-03): Model camera image interference, touch hardware, and arm/gripper contact.

    def __init__(self, *, width=320, height=240, fov_degrees=60, seed=0,
                 errors: SensorErrorProfile | None = None,
                 mounts: Mapping[str, SensorMount] | None = None):
        if not 32 <= width <= 1280 or not 32 <= height <= 960 or not 10 <= fov_degrees <= 120:
            raise ValueError("invalid camera resolution or field of view")
        self.width, self.height, self.fov = width, height, fov_degrees
        self.errors = errors or SensorErrorProfile()
        self.rng = random.Random(seed)
        self.mounts = {**DEFAULT_SENSOR_MOUNTS, **(mounts or {})}
        unknown_mounts = set(self.mounts) - DEFAULT_SENSOR_MOUNTS.keys()
        if unknown_mounts:
            raise ValueError(f"unknown sensor mounts: {', '.join(sorted(unknown_mounts))}")
        self.lidar = PyBulletLidar(errors=self.errors, rng=self.rng, mount=self.mounts["lidar"])
        self.last_linear_velocity = (0.0, 0.0, 0.0)
        self.seed = seed

    def reset(self, seed: int) -> None:
        self.seed = seed
        self.rng.seed(seed)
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
        ultrasonic_origin, ultrasonic_orientation = _sensor_world_pose(physics, self.mounts["ultrasonic"])
        ultrasonic_end = b.multiplyTransforms(ultrasonic_origin, ultrasonic_orientation,
            (4.0, 0.0, 0.0), (0, 0, 0, 1))[0]
        ultra = physics.raycast([ultrasonic_origin], [ultrasonic_end])[0]
        linear = truth["linear_velocity"]
        acceleration = tuple((linear[index] - self.last_linear_velocity[index]) / physics.time_step
                             for index in range(3))
        self.last_linear_velocity = linear
        specific_force_world = (acceleration[0], acceleration[1], acceleration[2] - physics.gravity)
        _, imu_orientation = _sensor_world_pose(physics, self.mounts["imu"])
        imu_orientation_inverse = (-imu_orientation[0], -imu_orientation[1],
                                   -imu_orientation[2], imu_orientation[3])
        specific_force_sensor = b.rotateVector(imu_orientation_inverse, specific_force_world)
        angular_velocity_sensor = b.rotateVector(imu_orientation_inverse, truth["angular_velocity"])
        noisy_gyro = tuple(angular_velocity_sensor[axis]
            + self.errors.imu_gyro_bias_rad_s[axis]
            + self.rng.gauss(0, self.errors.imu_gyro_std_rad_s) for axis in range(3))
        noisy_acceleration = tuple(specific_force_sensor[axis]
            + self.errors.imu_acceleration_bias_m_s2[axis]
            + self.rng.gauss(0, self.errors.imu_acceleration_std_m_s2) for axis in range(3))
        gyro_variance = self.errors.imu_gyro_std_rad_s ** 2
        acceleration_variance = self.errors.imu_acceleration_std_m_s2 ** 2
        imu = {
            "header": header(stamp_ns, "imu_link"), "orientation": {"x": imu_orientation[0], "y": imu_orientation[1], "z": imu_orientation[2], "w": imu_orientation[3]},
            "orientation_covariance": [0.001, 0, 0, 0, 0.001, 0, 0, 0, 0.001],
            "angular_velocity": dict(zip(("x", "y", "z"), noisy_gyro)),
            "angular_velocity_covariance": [gyro_variance, 0, 0, 0, gyro_variance, 0, 0, 0, gyro_variance],
            "linear_acceleration": dict(zip(("x", "y", "z"), noisy_acceleration)),
            "linear_acceleration_covariance": [acceleration_variance, 0, 0, 0, acceleration_variance, 0, 0, 0, acceleration_variance],
        }
        ultrasonic_range = ultra["distance"] * 4.0 if ultra["hit"] else 4.0
        ultrasonic_range += self.errors.ultrasonic_bias_m + self.rng.gauss(0, self.errors.ultrasonic_std_m)
        ultrasonic = {
            "header": header(stamp_ns, "ultrasonic_link"), "radiation_type": 0,
            "field_of_view": 0.38, "min_range": 0.02, "max_range": 4.0,
            "range": max(0.02, min(4.0, ultrasonic_range)),
        }
        result = {"/scan": scan, "/imu/data": imu, "/ultrasonic": ultrasonic,
                  "/touch": {"data": any(truth["foot_contacts"].values())}}
        if camera:
            eye, camera_orientation = _sensor_world_pose(physics, self.mounts["camera"])
            forward = b.rotateVector(camera_orientation, (1, 0, 0))
            camera_up = b.rotateVector(camera_orientation, (0, 0, 1))
            target = tuple(eye[axis] + forward[axis] for axis in range(3))
            view = b.computeViewMatrix(eye, target, camera_up)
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
