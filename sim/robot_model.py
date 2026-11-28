"""Optional PyBullet four-legged model and deterministic device adapters."""

from dataclasses import dataclass
from math import cos, pi, sin
from pathlib import Path
from typing import Mapping

from sim.engine import Planar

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
        except ImportError as error:
            raise RuntimeError("PyBullet is optional; install with `uv sync --extra physics`") from error
        self.bullet = bullet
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
        b.setGravity(0, 0, self.gravity, physicsClientId=client)
        b.setTimeStep(self.time_step, physicsClientId=client)
        b.setPhysicsEngineParameter(fixedTimeStep=self.time_step, numSolverIterations=80, physicsClientId=client)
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

    def step(self, joint_targets_rad: Mapping[str, float], step_seconds: float | None = None) -> None:
        if step_seconds is not None and abs(step_seconds - self.time_step) > 1e-9:
            self.time_step = step_seconds
            self.bullet.setTimeStep(step_seconds, physicsClientId=self.client)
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
    """Simple velocity-to-joint gait for exercising actuator plumbing, not calibrated gait."""

    # TODO(L4-02): Calibrate timing, stride and loading against PuppyPi servo recordings.

    def __init__(self, *, stride: float = 0.32, lift: float = 0.28, frequency_hz: float = 1.5):
        if stride <= 0 or lift < 0 or frequency_hz <= 0:
            raise ValueError("stride/frequency must be positive and lift non-negative")
        self.stride, self.lift, self.frequency_hz = stride, lift, frequency_hz
        self.phase = 0.0

    def targets(self, velocity: Planar, step_seconds: float) -> Mapping[str, float]:
        self.phase = (self.phase + 2 * pi * self.frequency_hz * step_seconds) % (2 * pi)
        targets = {}
        for leg, offset in zip(LEGS, (0, pi, pi, 0)):
            phase = self.phase + offset
            swing = sin(phase)
            hip = max(-0.9, min(0.9, -velocity.x * self.stride * swing - velocity.y * 0.18))
            knee = max(-1.8, min(0.4, -0.8 + self.lift * max(0, cos(phase))))
            targets[f"{leg}_hip"] = hip
            targets[f"{leg}_knee"] = knee
        return targets

    def observe(self, positions_rad: Mapping[str, float], stamp_ns: int) -> None:
        self.last_feedback = {name: float(value) for name, value in positions_rad.items()}
        self.last_stamp_ns = stamp_ns


class PyBulletLidar:
    """2D horizontal ray scan in the world frame, useful for sensor pipeline tests."""

    # TODO(L4-03): Add calibrated camera/IMU/ultrasonic and arm/gripper contact adapters.

    def __init__(self, *, rays: int = 360, range_min: float = 0.12, range_max: float = 6.0,
                 height: float = 0.36):
        if rays < 8 or range_min <= 0 or range_max <= range_min:
            raise ValueError("invalid lidar geometry")
        self.rays, self.range_min, self.range_max, self.height = rays, range_min, range_max, height

    def sample(self, physics: PyBulletBackend) -> tuple[float, ...]:
        truth = physics.ground_truth()["position"]
        x, y, z = truth
        start = (x, y, z + self.height)
        angles = [2 * pi * index / self.rays for index in range(self.rays)]
        ends = [(x + self.range_max * cos(angle), y + self.range_max * sin(angle), z + self.height)
                for angle in angles]
        hits = physics.raycast([start] * self.rays, ends)
        return tuple(max(self.range_min, min(self.range_max, hit["distance"] * self.range_max))
                     if hit["hit"] else float("inf") for hit in hits)


# TODO(L4-04): Verify accessory/action compatibility against documented PuppyPi firmware versions.
