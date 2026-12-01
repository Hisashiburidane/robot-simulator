"""PuppyPi course interfaces and their simulated devices."""

from dataclasses import asdict
from math import acos, atan2, ceil, cos, hypot, pi, radians, sin

from sim.action_groups import COORDINATE_LESSONS, LEG_ORDER, ServoAction, action_name
from sim.engine import Planar, TICK, clamp, header, number, vector, velocity_axis
from sim.kinematics import solve_leg_xz
from sim.mapping import ScanMapper
from sim.mech import (
    CANCEL_FOLD, DISPLAY_CLIPS, FORM_SERVICES, MECH_LIGHT_STEPS, MECH_SERVICES, MECH_STATE, MECH_TOPICS, MOUNT_SERVICES,
    RESET_SUPER, SET_SUPER, START_FOLD, TORNADO_ANGLES, TORNADO_SYNC, MechAccessories,
    telemetry_samples, tornado_transforms,
)
from sim.mech_devices import (
    ARMOR_JAM, ARMOR_OPEN, RVF_DEPLOY, RVF_ENABLE, RVF_PERIOD, RVF_SCAN, SPEAKER_CONFIG,
    SPEAKER_MOUNT, SPEAKER_TESTS, radar_transforms,
)
from sim.model_io import parse_detection_report
from sim.navigation import Navigator, goal_pose
from sim.perception import COLORS, Camera, Fixture, fixtures, line_bearing, ultrasonic
from sim.world import Box, obstacles

MSG = "puppy_control_msgs/msg/"
SRV = "puppy_control_msgs/srv/"
TRIGGER = "std_srvs/srv/Trigger"
SET_BOOL = "std_srvs/srv/SetBool"
STRING = "std_msgs/msg/String"
RGB = "std_msgs/msg/ColorRGBA"
MATRIX = "std_msgs/msg/UInt8MultiArray"
FREQUENCY = "std_msgs/msg/UInt16"
MODULES = {
    "/color_tracking": "color_track",
    "/kick_ball_demo": "ball_track",
    "/visual_patrol_demo": "line_follow",
    "/lidar_app": "lidar",
}
MODES = {
    "idle", "lidar_avoid", "lidar_follow", "lidar_guard", "ultrasonic_avoid",
    "color_detect", "color_track", "tag_detect", "tag_track", "ar",
    "line_follow", "stairs", "ball_track", "face_track", "gesture", "segment",
    "color_grab", "line_grab", "gesture_grab",
}
POSE = {"stance_x": 0.0, "stance_y": 0.0, "x_shift": 0.0, "height": -10.0, "roll": 0.0, "pitch": 0.0, "yaw": 0.0}
GAIT = {"overlap_time": 0.1, "swing_time": 0.2, "clearance_time": 0.0, "z_clearance": 3.0}
ACTIONS = {
    "stand": (0.6, {"height": -10.0}), "sit": (0.8, {"height": -7.0, "pitch": 0.22}),
    "lie_down": (0.8, {"height": -5.5}), "look_down": (0.7, {"pitch": -0.32}),
    "look_up": (0.7, {"pitch": 0.27}), "shake_head": (1.0, {"yaw": 0.35}),
    "wave": (1.3, {"roll": -0.25}), "dance": (2.0, {"roll": 0.2, "yaw": -0.18}),
    "grab": (1.1, {"pitch": -0.25}), "place": (0.9, {"pitch": -0.17}),
    "climb_stairs": (1.4, {"pitch": 0.27}), "kick_ball": (0.7, {"roll": 0.13}),
}
POSE_LIMITS = {"stance_x": (-10, 10), "stance_y": (-10, 10), "x_shift": (-10, 10), "height": (-18, -4),
               "roll": (-0.6, 0.6), "pitch": (-0.6, 0.6), "yaw": (-0.7, 0.7)}
CHOREOGRAPHY = {
    "dance": [(0.35, {"roll": -0.24}), (0.72, {"roll": 0.25}), (1.1, {"roll": -0.24}), (1.48, {"roll": 0.20})],
    "shake_head": [(0.26, {"yaw": -0.35}), (0.54, {"yaw": 0.32}), (0.78, {"yaw": -0.13})],
    "wave": [(0.30, {"roll": 0.12}), (0.65, {"roll": -0.27}), (0.95, {"roll": 0.12})],
}
COURSE_TOPICS = {
    "/puppy_control/pose": MSG + "Pose",
    "/puppy_control/gait": MSG + "Gait",
    "/puppy_control/velocity": MSG + "Velocity",
    "/ros_robot_controller/set_buzzer": "ros_robot_controller_msgs/msg/BuzzerState",
    "/tts_node/tts_text": STRING,
    "/agent_process/result": STRING,
    "/sim/voice": STRING,
    "/sim/gesture": STRING,
    "/sim/gesture/recognized": STRING,
    "/sim/torch": "std_msgs/msg/Bool",
    "/goal_pose": "geometry_msgs/msg/PoseStamped",
    "/initialpose": "geometry_msgs/msg/PoseWithCovarianceStamped",
    "/joint_states": "sensor_msgs/msg/JointState",
    "/image_raw": "sensor_msgs/msg/Image",
    "/usb_cam/image_raw": "sensor_msgs/msg/Image",
    "/image_raw/compressed": "sensor_msgs/msg/CompressedImage",
    "/camera_info": "sensor_msgs/msg/CameraInfo",
    "/sim/vision/mask": "sensor_msgs/msg/Image",
    "/ultrasonic": "sensor_msgs/msg/Range",
    "/touch": "std_msgs/msg/Bool",
    "/amcl_pose": "geometry_msgs/msg/PoseWithCovarianceStamped",
    "/plan": "nav_msgs/msg/Path",
    "/sim/puppy": "puppypi_lab/msg/RobotState",
    "/sim/ground_truth": "nav_msgs/msg/Odometry",
    "/sim/vision": "puppypi_lab/msg/Detections",
    "/sim/vision/model_result": STRING,
    "/sim/vision/external_result": STRING,
    "/sim/speech": STRING,
    "/sim/speech/say": STRING,
    "/sim/speech/asr_result": STRING,
    "/sim/speech/heard": STRING,
    "/sim/speech/tts_request": STRING,
    "/sim/led/set_color": RGB,
    "/sim/matrix/set_columns": MATRIX,
    "/sim/matrix/columns": MATRIX,
    "/sim/buzzer/beep": FREQUENCY,
    "/sim/buzzer/frequency": FREQUENCY,
    "/sim/actions/run": STRING,
    "/sim/actions/state": STRING,
    "/sim/temperature": "sensor_msgs/msg/Temperature",
    "/sim/humidity": "sensor_msgs/msg/RelativeHumidity",
    "/sim/led/color": RGB,
    "/sim/mech/bay/opening": "std_msgs/msg/Float64",
    "/sim/mech/light/pulse": "std_msgs/msg/Bool",
    "/sim/mech/light/active": "std_msgs/msg/Bool",
    **MECH_TOPICS,
    "/sim/environment/set_temperature": "std_msgs/msg/Float64",
    "/sim/environment/set_humidity": "std_msgs/msg/Float64",
}
COURSE_WRITES = {
    "/puppy_control/pose", "/puppy_control/gait", "/puppy_control/velocity", "/ros_robot_controller/set_buzzer",
    "/tts_node/tts_text", "/agent_process/result", "/sim/voice", "/sim/gesture", "/sim/torch",
    "/goal_pose", "/initialpose", "/sim/environment/set_temperature", "/sim/environment/set_humidity",
    "/sim/led/set_color", "/sim/matrix/set_columns", "/sim/buzzer/beep", "/sim/speech/say",
    "/sim/actions/run",
    "/sim/vision/model_result", "/sim/speech/asr_result",
    "/sim/mech/light/pulse",
}
COURSE_SERVICES = {
    "/puppy_control/go_home": TRIGGER,
    "/puppy_control/runActionGroup": SRV + "SetRunActionName",
    "/lidar_app/set_running": SRV + "SetInt64",
    "/lidar_app/adjust_parameters": SRV + "SetFloat64List",
    "/color_tracking/enable_color_tracking": SET_BOOL,
    "/color_tracking/set_color": SRV + "SetColor",
    "/color_tracking/stop": TRIGGER,
    "/vocal_detect/enable_wakeup": SET_BOOL,
    "/sim/skills": "puppypi_lab/srv/SetSkill",
    "/sim/fixtures": "puppypi_lab/srv/SetFixture",
    "/sim/accessories": "puppypi_lab/srv/SetAccessories",
    "/sim/mech/bay/set_open": SET_BOOL,
    **MECH_SERVICES,
    "/sim/actions": "puppypi_lab/srv/SetAction",
    "/sim/actions/cancel": TRIGGER,
    "/sim/arm": "puppypi_lab/srv/SetArm",
    "/sim/mapping": SET_BOOL,
    "/sim/localizer": SET_BOOL,
    "/sim/kinematics": "puppypi_lab/srv/SolveLegIK",
    "/sim/pose": "puppypi_lab/srv/SetPosePreset",
    "/sim/capabilities": "puppypi_lab/srv/Capabilities",
    "/sim/color_threshold": "puppypi_lab/srv/SetColorThreshold",
    "/sim/ai_scene": "puppypi_lab/srv/Scene",
}
for module in MODULES:
    for operation in ("enter", "exit"):
        COURSE_SERVICES[f"{module}/{operation}"] = TRIGGER
    COURSE_SERVICES[f"{module}/heartbeat"] = SET_BOOL

COURSE_ACTIONS = {
    "/navigate_to_pose": "nav2_msgs/action/NavigateToPose",
    "/navigate_through_poses": "nav2_msgs/action/NavigateThroughPoses",
    "/sim/run_action": "puppypi_lab/action/RunAction",
}

JOINTS = [f"{leg}_{joint}_joint" for leg in LEG_ORDER for joint in ("hip", "knee")]
ARM_JOINTS = ["arm_base_joint", "arm_shoulder_joint", "arm_elbow_joint", "gripper_joint"]


def bounded(value, minimum, maximum, label):
    result = number(value, minimum, maximum)
    if result is None:
        raise ValueError(f"{label} must be between {minimum} and {maximum}")
    return result


def flag(args, key="data", default=None):
    value = args.get(key, default)
    if type(value) is not bool:
        raise ValueError(f"{key} must be true or false")
    return value


def text(value, label, limit=240):
    if not isinstance(value, str) or len(value) > limit:
        raise ValueError(f"{label} must be a string of at most {limit} characters")
    return value


def normalize_color(value):
    if isinstance(value, str) and value in COLORS:
        return value
    raise ValueError("unknown color")


def pose_values(args):
    return {key: bounded(args[key], *limits, key) for key, limits in POSE_LIMITS.items() if key in args}


class PuppyPi:
    def __init__(self, simulator):
        self.sim = simulator
        self.camera = Camera(simulator)
        self.custom_actions = {}
        self.file_actions: dict[str, ServoAction] = {}
        self.reset()

    def reset(self):
        self.run = self.sim.run
        self.pose = POSE.copy()
        self.pose_target = POSE.copy()
        self.pose_rate = 8.0
        self.gait = GAIT.copy()
        self.gait_mode = "trot"
        self.phase = 0.0
        self.stance = 0.0
        self.action = None
        self.action_status = "idle"
        self.servo_action: ServoAction | None = None
        self.servo_action_initial: tuple[float, ...] = ()
        self.action_started = self.action_end = 0
        self.action_pose = self.pose_target.copy()
        self.action_serial = 0
        self.keyframes = []
        self.objects = fixtures(self.sim.layout)
        self.base_boxes = obstacles(self.sim.layout)
        self.mode = "idle"
        self.module = None
        self.timeout = None
        self.turn = 1
        self.target_color = "red"
        self.target_tag = "tag_0"
        self.lidar_parameters = (0.9, pi / 2, 0.32)
        self.latest_scan = None
        self.touch = False
        self.led = [50, 210, 235]
        self.display = ""
        self.matrix_columns = [0] * 16
        self.speech = ""
        self.heard = ""
        self.buzzer = {}
        self.buzzer_frequency = 0
        self.buzzer_end_tick = 0
        self.mech = MechAccessories()
        self.wakeup = True
        self.temperature = 23.5
        self.humidity = 0.5
        self.thresholds = {}
        self.gesture = ""
        self.recognized_gesture = ""
        self.external_detection_report = ""
        self.arm_angles = [0.0, 0.06, 1.15, 0.0]
        self.arm_point = {"x": 0.30, "y": 0.0, "z": 0.14}
        self.arm_visible = False
        self.holding = None
        self.mapping = True
        self.known_map = False
        self.mapper = ScanMapper(self.sim)
        self.nav = None
        self.nav_outcome = None
        self.base_z = 0.0

    def mode_set(self, mode):
        if not isinstance(mode, str) or mode not in MODES:
            raise ValueError("unknown skill")
        if mode != self.mode:
            self.gesture = ""
        self.mode = mode
        self.turn = 1
        self.sim.stop(self)
        if mode != "idle":
            self.nav = None

    def manual_override(self):
        self.mode_set("idle")
        self.nav = None

    def pose_set(self, args):
        update = pose_values(args)
        duration = bounded(args.get("run_time", 500), 0, 10000, "run_time")
        self.pose_target.update(update)
        self.pose_rate = 4000 / max(70, duration)
        return self.pose_target.copy()

    def gait_set(self, args):
        update = {
            name: bounded(args[name], 0 if name != "swing_time" else 0.03, 10 if name == "z_clearance" else 3, name)
            for name in self.gait if name in args
        }
        mode = args.get("mode", self.gait_mode)
        if mode not in ("trot", "walk", "amble", "march"):
            raise ValueError("gait mode must be trot, walk, amble or march")
        self.gait_mode = mode
        self.gait.update(update)
        return self.gait.copy()

    def action_definition(self, value):
        # TODO(L4-04): Verify model and action compatibility against PuppyPi hardware and firmware.
        name = action_name(text(value, "action name", 74))
        if name in self.file_actions and (value != name or name not in self.custom_actions):
            action = self.file_actions[name]
            return name, action.duration_seconds(), action
        if name in self.custom_actions:
            duration, frames = self.custom_actions[name]
        elif name in COORDINATE_LESSONS:
            action = COORDINATE_LESSONS[name]
            return name, action.duration_seconds(), action
        elif name in ACTIONS:
            duration, goal = ACTIONS[name]
            frames = [(0.0, goal), *CHOREOGRAPHY.get(name, [])]
        else:
            raise ValueError("unknown action group")
        return name, duration, frames

    def start_action(self, value):
        name, duration, frames = self.action_definition(value)
        self.cancel_action()
        self.action = name
        self.action_status = f"running: {name}"
        self.action_serial += 1
        self.action_started = self.sim.ticks
        self.action_pose = self.pose_target.copy()
        if isinstance(frames, ServoAction):
            self.action_end = self.sim.ticks + ceil(frames.frame_ends_ms[-1] / (TICK * 1000)) + 1
            self.servo_action_initial = tuple(self.gait_joint_positions())
            self.servo_action = frames
            return duration
        self.action_end = self.sim.ticks + max(1, round(duration / TICK))
        if name in ("grab", "place"):
            self.gripper(name == "grab")
        if name == "kick_ball":
            self.kick_ball()
        self.keyframes = list(frames)
        self.apply_keyframes()
        return duration

    def cancel_action(self, *, completed=False):
        if self.action is not None:
            self.action_status = f"{'completed' if completed else 'cancelled'}: {self.action}"
            self.pose_target = self.action_pose.copy()
            self.action = None
            self.keyframes = []
            self.servo_action = None

    def apply_keyframes(self):
        elapsed = (self.sim.ticks - self.action_started) * TICK
        while self.keyframes and self.keyframes[0][0] <= elapsed:
            _, target = self.keyframes.pop(0)
            self.pose_set({**target, "run_time": 240})

    @staticmethod
    def leg_ik(args):
        points = args.get("targets")
        if not isinstance(points, list) or len(points) != 4 or any(not isinstance(p, dict) for p in points):
            raise ValueError("provide four targets with x and z in metres")
        result = []
        for point in points:
            result.extend(solve_leg_xz(point.get("x"), point.get("z")))
        return result

    def arm_set(self, args):
        x = bounded(args.get("x", self.arm_point["x"]), 0.02, 0.48, "arm x")
        y = bounded(args.get("y", self.arm_point["y"]), -0.42, 0.42, "arm y")
        z = bounded(args.get("z", self.arm_point["z"]), -0.08, 0.45, "arm z")
        planar = hypot(x, y)
        link = 0.245
        distance = hypot(planar, z)
        if distance > link * 2:
            raise ValueError("arm target is outside its workspace")
        elbow = acos(clamp((distance * distance - 2 * link * link) / (2 * link * link), -1, 1))
        self.arm_visible = True
        self.arm_point = {"x": x, "y": y, "z": z}
        self.arm_angles[:3] = [atan2(y, x), atan2(z, planar) - elbow / 2, elbow]
        if "grip" in args:
            self.gripper(flag(args, "grip"))
        return self.arm_angles.copy()

    def gripper(self, close):
        self.arm_visible = True
        if close:
            self.arm_angles[-1] = 0.8
            if self.holding is None:
                candidates = [
                    item for item in self.objects.values() if item.kind == "block"
                    and hypot(item.x - self.sim.truth.x, item.y - self.sim.truth.y) < 0.91
                ]
                if candidates:
                    self.holding = min(candidates, key=lambda item: hypot(item.x - self.sim.truth.x, item.y - self.sim.truth.y)).id
        else:
            self.arm_angles[-1] = 0.0
            if self.holding is not None:
                self.objects[self.holding].z = 0.0
                self.holding = None

    def kick_ball(self):
        robot = self.sim.truth
        ball = next((item for item in self.objects.values() if item.kind == "ball" and hypot(robot.x - item.x, robot.y - item.y) < 0.9), None)
        if ball:
            ball.x = clamp(ball.x + cos(robot.yaw) * 1.4, -6.5, 6.5)
            ball.y = clamp(ball.y + sin(robot.yaw) * 1.4, -4.5, 4.5)

    def fixture(self, args):
        if ("temperature" in args or "humidity" in args) and "id" not in args:
            temperature = bounded(args.get("temperature", self.temperature), -60.0, 120.0, "temperature")
            humidity = bounded(args.get("humidity", self.humidity), 0.0, 1.0, "humidity")
            self.temperature, self.humidity = temperature, humidity
            return
        if "touch" in args:
            self.touch = flag(args, "touch")
            return
        identity = text(args.get("id"), "fixture id", 64)
        if args.get("remove") is True:
            old = self.objects.pop(identity, None)
            if self.holding == identity:
                self.holding = None
            if old and old.kind == "obstacle":
                self.update_collision_objects()
            return
        if len(self.objects) >= 24 and identity not in self.objects:
            raise ValueError("maximum of 24 scene fixtures")
        old = self.objects.get(identity)
        kind = args.get("kind", old.kind if old else "block")
        if kind not in ("block", "ball", "tag", "stairs", "face", "person", "obstacle"):
            raise ValueError("unknown fixture kind")
        self.objects[identity] = Fixture(
            identity, kind, normalize_color(args.get("color", old.color if old else "red")),
            bounded(args.get("x", old.x if old else 0), -6.5, 6.5, "x"),
            bounded(args.get("y", old.y if old else 0), -4.5, 4.5, "y"),
            bounded(args.get("size", old.size if old else 0.32), 0.08, 1.4, "size"),
            bounded(args.get("z", old.z if old else 0.0), 0, 1.5, "z"),
        )
        if kind == "obstacle" or old and old.kind == "obstacle":
            self.update_collision_objects()

    def update_collision_objects(self):
        self.sim.boxes = self.base_boxes + [
            Box(item.x, item.y, item.size, item.size) for item in self.objects.values() if item.kind == "obstacle"
        ]

    def load_scenario_fixtures(self, items):
        self.objects = {item["id"]: Fixture(**item) for item in items}
        self.holding = None
        self.update_collision_objects()

    def accessories(self, args):
        led = args.get("led", self.led)
        if not isinstance(led, list) or len(led) != 3:
            raise ValueError("led requires [r,g,b]")
        channels = [round(bounded(n, 0, 255, "LED channel")) for n in led]
        display = text(args.get("display", self.display), "display text", 24)
        self.led, self.display = channels, display

    def detect(self):
        objects = []
        for item in self.objects.values():
            if item.id == self.holding or (sample := item.detection(self.sim.truth, self.sim.boxes)) is None:
                continue
            threshold = self.thresholds.get(item.color)
            if threshold is not None and not all(lo <= value <= hi for lo, value, hi in zip(threshold[0], sample["lab"], threshold[1])):
                continue
            objects.append(sample)
        return objects

    def drive(self, motion):
        self.sim.drive(motion.twist(), self)

    def start_nav(self, poses):
        if not isinstance(poses, list) or not 1 <= len(poses) <= 24:
            raise ValueError("provide 1 to 24 poses")
        nav = Navigator(self.sim, [goal_pose(pose) for pose in poses])
        self.mode_set("idle")
        self.nav = nav
        self.nav_outcome = None

    def stop_nav(self):
        self.sim.stop(self)
        self.nav = None

    def speak(self, sentence, *, voice=False, echo_recognition=False):
        """Update the transcript and return an optional new request to the synthesizer."""
        sentence = text(sentence, "text")
        if not voice:
            self.speech = sentence
            return sentence or None
        self.heard = sentence
        if echo_recognition:
            self.speech = sentence
        if not self.wakeup:
            return
        for words, action in ((("坐", "sit"), "sit"), (("趴", "lie"), "lie_down"), (("跳舞", "dance"), "dance"), (("站", "stand"), "stand")):
            if any(word in sentence.casefold() for word in words):
                self.start_action(action)
                return
        if "停止" in sentence or "stop" in sentence.casefold():
            self.manual_override()
            self.sim.stop()
        elif any(word in sentence for word in ("温度", "temperature")):
            self.speech = f"当前温度 {self.temperature:.1f} °C"
            return self.speech
        elif any(word in sentence for word in ("巡线", "巡航")):
            self.mode_set("line_follow")
        elif "找球" in sentence:
            self.mode_set("ball_track")
        elif "警戒" in sentence:
            self.mode_set("lidar_guard")

    def publish(self, topic, msg, owner):
        if topic == "/puppy_control/velocity":
            x = velocity_axis(msg.get("x"), 35) / 100
            y = velocity_axis(msg.get("y"), 35) / 100
            yaw = radians(velocity_axis(msg.get("yaw_rate"), 100))
            self.sim.drive(Planar(x, y, yaw).twist(), owner)
        elif topic == "/puppy_control/pose":
            self.pose_set(msg)
        elif topic == "/puppy_control/gait":
            self.gait_set(msg)
        elif topic == "/ros_robot_controller/set_buzzer":
            self.buzzer = msg.copy()
        elif topic in ("/tts_node/tts_text", "/agent_process/result", "/sim/speech/say",
                       "/sim/voice", "/sim/speech/asr_result"):
            return self.speak(msg.get("data"), voice=topic in ("/sim/voice", "/sim/speech/asr_result"),
                              echo_recognition=topic == "/sim/voice")
        elif topic == "/sim/led/set_color":
            self.led = [round(255 * bounded(msg.get(channel), 0, 1, channel)) for channel in "rgb"]
        elif topic == "/sim/matrix/set_columns":
            columns = msg.get("data")
            if not isinstance(columns, list) or len(columns) != 16 or any(
                type(value) is not int or not 0 <= value <= 255 for value in columns
            ):
                raise ValueError("matrix requires 16 column bytes")
            self.matrix_columns = columns.copy()
        elif topic == "/sim/buzzer/beep":
            frequency = msg.get("data")
            if type(frequency) is not int or (frequency != 0 and not 100 <= frequency <= 4000):
                raise ValueError("buzzer frequency must be 0 or between 100 and 4000 Hz")
            self.buzzer_frequency = frequency
            self.buzzer_end_tick = self.sim.ticks + round(1.0 / TICK)
        elif topic == "/sim/mech/light/pulse":
            self.mech.light_until = self.sim.ticks + MECH_LIGHT_STEPS if flag(msg) else 0
        elif topic == "/sim/actions/run":
            self.start_action(msg.get("data"))
        elif topic == "/sim/gesture":
            self.gesture = text(msg.get("data"), "gesture", 32)
            self.recognized_gesture = self.gesture
        elif topic == "/sim/vision/model_result":
            self.external_detection_report = parse_detection_report(msg.get("data"))
        elif topic == "/sim/environment/set_temperature":
            self.fixture({"temperature": msg.get("data")})
        elif topic == "/sim/environment/set_humidity":
            self.fixture({"humidity": msg.get("data")})
        elif topic == "/sim/torch":
            enabled = flag(msg)
            self.led = [255] * 3 if enabled else [0] * 3
        elif topic == "/goal_pose":
            self.start_nav([msg])
        elif topic == "/initialpose":
            payload = msg.get("pose", {})
            if not isinstance(payload, dict):
                raise ValueError("pose must be an object")
            self.mapper.pose = goal_pose({"header": msg.get("header", {}), "pose": payload.get("pose", payload)})

    def service(self, name, args):
        if name == "/puppy_control/go_home":
            self.cancel_action()
            self.pose_set(POSE)
            self.gait_set({**GAIT, "mode": "trot"})
            self.manual_override()
            self.sim.stop()
        elif name == "/puppy_control/runActionGroup":
            if "wait" in args:
                flag(args, "wait")
            secs = self.start_action(args.get("name"))
            return {"success": True, "message": "action started", "duration": secs}
        elif name == "/sim/skills":
            mode = args.get("mode")
            color = self.target_color if "color" not in args else normalize_color(args["color"])
            self.mode_set(mode)
            self.target_color = color
        elif name == "/sim/pose":
            preset = args.get("name")
            heights = {"high": -13.0, "stand": -10.0, "low": -7.0}
            if not isinstance(preset, str) or preset not in heights:
                raise ValueError("pose preset must be high, stand or low")
            self.pose_set({**POSE, "height": heights[preset]})
        elif name == "/sim/fixtures":
            self.fixture(args)
        elif name == "/sim/accessories":
            self.accessories(args)
        elif name == "/sim/mech/bay/set_open":
            self.mech.bay_target = flag(args)
            return {"success": True, "message": "bay target is open" if self.mech.bay_target else "bay target is closed"}
        elif name in MOUNT_SERVICES:
            enabled = flag(args)
            pack = MOUNT_SERVICES[name]
            self.mech.mount(pack, enabled)
            return {"success": True, "message": f"{pack} is {'mounted' if enabled else 'unmounted'}"}
        elif name == RESET_SUPER:
            return {"success": True, "message": self.mech.reset_fault()}
        elif name in FORM_SERVICES:
            self.mech.form = FORM_SERVICES[name]
            return {"success": True, "message": self.mech.form}
        elif name in DISPLAY_CLIPS:
            self.mech.play_display(name, self.sim.ticks)
            return {"success": True, "message": f"playing display clip: {self.mech.display_clip}"}
        elif name == SET_SUPER:
            self.mech.set_power(args.get("power"))
        elif name == START_FOLD:
            self.mech.start_fold(args.get("goal"), args.get("charge_seconds"))
        elif name == CANCEL_FOLD:
            self.mech.cancel_fold(args.get("goal"))
        elif name == TORNADO_SYNC:
            enabled = flag(args)
            self.mech.set_tornado_sync(enabled)
            return {"success": True, "message": "synchronized" if enabled else "independent"}
        elif name == TORNADO_ANGLES:
            self.mech.set_tornado_angles(args.get("left"), args.get("right"))
            return {"success": True, "message": "nacelle targets accepted; observe joint_states for arrival"}
        elif name == ARMOR_OPEN:
            self.mech.armor_panel(args.get("channel")).set_open(flag(args, "enabled"))
        elif name == ARMOR_JAM:
            self.mech.armor_panel(args.get("channel")).set_jammed(flag(args, "enabled"))
        elif name == SPEAKER_MOUNT:
            self.mech.mount_speaker(args.get("channel"), flag(args, "enabled"))
        elif name == SPEAKER_CONFIG:
            self.mech.speaker(args.get("channel")).configure(args.get("gain"), flag(args, "mute"))
        elif name in SPEAKER_TESTS:
            self.mech.speaker(SPEAKER_TESTS[name]).test()
        elif name == RVF_DEPLOY:
            self.mech.recon_radar().deploy(flag(args))
        elif name == RVF_ENABLE:
            self.mech.recon_radar().start(flag(args))
        elif name == RVF_PERIOD:
            self.mech.recon_radar().set_period(args.get("period_ms"))
        elif name == "/sim/arm":
            return {"success": True, "joints": self.arm_set(args)}
        elif name == "/sim/actions":
            identity = text(args.get("name"), "action name", 40)
            if not identity.isidentifier():
                raise ValueError("an action name is required")
            duration = bounded(args.get("duration"), 0.15, 20, "duration")
            keyframes = args.get("keyframes", [{"time": 0, "pose": args.get("pose")}])
            if not isinstance(keyframes, list) or not 1 <= len(keyframes) <= 60:
                raise ValueError("provide up to 60 keyframes")
            frames = []
            for frame in keyframes:
                if not isinstance(frame, dict) or not isinstance(frame.get("pose"), dict):
                    raise ValueError("keyframes require time and pose")
                offset = bounded(frame.get("time"), 0, duration - TICK, "keyframe time")
                frames.append((offset, pose_values(frame["pose"])))
            self.custom_actions[identity] = duration, sorted(frames, key=lambda item: item[0])
        elif name == "/sim/actions/cancel":
            self.cancel_action()
        elif name == "/sim/mapping":
            self.mapping = flag(args)
            self.known_map = False
            self.mapper = ScanMapper(self.sim)
        elif name == "/sim/localizer":
            self.known_map = flag(args)
            self.mapping = True
            self.mapper = ScanMapper(self.sim, known_map=self.known_map)
        elif name == "/sim/kinematics":
            return {"success": True, "positions": self.leg_ik(args)}
        elif name == "/sim/capabilities":
            return {"skills": sorted(MODES),
                    "actions": sorted(ACTIONS.keys() | COORDINATE_LESSONS.keys()
                                      | self.custom_actions.keys() | self.file_actions.keys()),
                    "action_files": sorted(self.file_actions),
                    "layouts": ["warehouse", "corridor", "training"],
                    "perception": "synthetic_camera_and_geometric_fixtures", "speech": "text_fixture"}
        elif name == "/sim/color_threshold":
            color = normalize_color(args.get("color"))
            limits = []
            for label in ("min", "max"):
                values = args.get(label)
                if not isinstance(values, list) or len(values) != 3:
                    raise ValueError(f"{label} must be an [L,A,B] triplet")
                limits.append([bounded(value, 0, 255, label) for value in values])
            if any(low > high for low, high in zip(*limits)):
                raise ValueError("LAB minimum cannot exceed maximum")
            self.thresholds[color] = limits
        elif name == "/sim/ai_scene":
            return {"success": True, "objects": self.detect(), "temperature": self.temperature, "speech": self.speech}
        elif name == "/vocal_detect/enable_wakeup":
            self.wakeup = flag(args)
        elif name == "/color_tracking/set_color":
            self.target_color = normalize_color(args.get("color", args.get("data")))
        elif name == "/color_tracking/enable_color_tracking":
            self.mode_set("color_track" if flag(args) else "idle")
        elif name == "/color_tracking/stop":
            self.mode_set("idle")
        elif name == "/lidar_app/set_running":
            modes = {0: "idle", 1: "lidar_avoid", 2: "lidar_follow", 3: "lidar_guard"}
            value = args.get("data")
            if type(value) is not int or value not in modes:
                raise ValueError("lidar mode is 0 (stop), 1 (avoid), 2 (follow) or 3 (guard)")
            self.mode_set(modes[value])
        elif name == "/lidar_app/adjust_parameters":
            params = args.get("data")
            if not isinstance(params, list) or len(params) != 3:
                raise ValueError("expected [distance in m, scan width in degrees, speed in m/s]")
            distance = bounded(params[0], 0.25, 5, "distance")
            width = radians(bounded(params[1], 10, 180, "scan width"))
            speed = bounded(params[2], 0.03, 0.75, "speed")
            self.lidar_parameters = distance, width, speed
        else:
            module, operation = name.rsplit("/", 1)
            if operation == "enter":
                self.module = module
                self.timeout = None
                self.mode_set("idle" if module == "/lidar_app" else MODULES[module])
            elif operation == "exit":
                self.module = self.timeout = None
                self.mode_set("idle")
            else:
                self.timeout = self.sim.ticks + 250 if flag(args) else None
        return {"success": True, "message": ""}

    def lidar_move(self):
        scan = self.latest_scan
        if not scan:
            return Planar()
        threshold, width, speed = self.lidar_parameters
        known = [(scan["angle_min"] + i * scan["angle_increment"], dist)
                 for i, dist in enumerate(scan["ranges"]) if dist is not None
                 and abs(scan["angle_min"] + i * scan["angle_increment"]) < width / 2]
        if not known:
            return Planar()
        angle, distance = min(known, key=lambda item: item[1])
        if self.mode == "lidar_avoid":
            if distance > threshold:
                return Planar(x=speed)
            left = sum(dist for angle, dist in known if angle > 0)
            right = sum(dist for angle, dist in known if angle < 0)
            return Planar(yaw=0.8 if left >= right else -0.8)
        if distance >= min(scan["range_max"] - 0.01, threshold * 2.2):
            return Planar()
        return Planar(
            x=clamp((distance - threshold) * 0.7, -speed, speed) if self.mode == "lidar_follow" and abs(angle) < 0.45 else 0,
            yaw=clamp(angle * 1.5, -0.95, 0.95),
        )

    def vision_move(self):
        if self.mode == "gesture_grab":
            if self.gesture in ("open", "close"):
                self.gripper(self.gesture == "close")
                self.gesture = ""
            return Planar()
        if self.mode in ("gesture", "segment", "color_detect", "tag_detect", "ar"):
            if self.mode == "gesture" and self.gesture == "wave":
                if self.action != "wave":
                    self.start_action("wave")
                self.gesture = ""
            return Planar()
        if self.mode in ("line_follow", "line_grab"):
            if self.sim.layout != "training":
                return Planar()
            angle = line_bearing(self.sim.truth)
            if self.mode == "line_grab":
                close = any(item.kind == "block" and item.color == self.target_color
                            and hypot(item.x - self.sim.truth.x, item.y - self.sim.truth.y) < 0.85 for item in self.objects.values())
                if close and self.holding is None:
                    self.gripper(True)
            return Planar(x=0.21, yaw=clamp(angle * 2.2, -1.35, 1.35)) if angle is not None else Planar()
        kinds = {
            "color_track": "block", "color_grab": "block", "tag_track": "tag", "ball_track": "ball",
            "face_track": "face", "stairs": "stairs",
        }
        visible = [
            item for item in self.detect() if item["kind"] == kinds.get(self.mode)
            and (item["kind"] != "block" or item["color"] == self.target_color)
            and (item["kind"] != "tag" or item["id"] == self.target_tag)
        ]
        if not visible or self.mode == "color_grab" and self.holding:
            return Planar()
        target = min(visible, key=lambda item: item["distance"])
        angle, distance = target["bearing"], target["distance"]
        if distance < 0.87 and abs(angle) < 0.35 and self.action is None:
            if self.mode == "color_grab":
                self.start_action("grab")
            elif self.mode == "ball_track":
                self.start_action("kick_ball")
            elif self.mode == "stairs":
                self.start_action("climb_stairs")
                return Planar(x=0.25)
        if self.mode == "stairs" and self.action == "climb_stairs":
            return Planar(x=0.25)
        return Planar(x=clamp((distance - 0.75) * 0.7, -0.15, 0.38) if abs(angle) < 0.6 else 0, yaw=clamp(angle * 2.1, -1, 1))

    def update(self):
        sim = self.sim
        if self.run != sim.run:
            self.reset()
        self.mech.advance()
        if self.timeout is not None and sim.ticks >= self.timeout:
            self.mode_set("idle")
            self.timeout = None
        if self.action is not None and sim.ticks >= self.action_end:
            self.cancel_action(completed=True)
        if self.action is not None:
            self.apply_keyframes()
        for key in self.pose:
            self.pose[key] += (self.pose_target[key] - self.pose[key]) * min(1, self.pose_rate * TICK)
        if self.nav is not None:
            try:
                motion, done = self.nav.update()
                self.drive(motion)
                if done:
                    self.nav_outcome = (4, "goal reached")
                    self.stop_nav()
            except ValueError as error:
                self.nav_outcome = (6, str(error))
                self.stop_nav()
        elif self.mode != "idle" and sim.ticks % 5 == 0:
            if self.mode.startswith("lidar_"):
                motion = self.lidar_move()
            elif self.mode == "ultrasonic_avoid":
                distance = ultrasonic(sim.truth, sim.boxes)
                motion = Planar(yaw=0.75) if distance < 0.85 else Planar(x=0.25)
            else:
                motion = self.vision_move()
            self.drive(motion)
        speed = hypot(sim.velocity.x, sim.velocity.y) + abs(sim.velocity.yaw) * 0.22
        cycle = self.gait["overlap_time"] + self.gait["swing_time"] + self.gait["clearance_time"]
        cycle = max(0.12, cycle)
        if self.gait_mode == "march" or speed > 0.015:
            self.phase += TICK * 2 * pi / cycle
        self.stance += ((0.2 if self.gait_mode == "march" else min(speed, 0.8)) - self.stance) * 0.19
        self.base_z = 0.0
        if self.action == "climb_stairs" and self.servo_action is None:
            span = max(1, self.action_end - self.action_started)
            progress = clamp((sim.ticks - self.action_started) / span, 0, 1)
            self.base_z = 0.24 * sin(pi * progress)
        if self.holding in self.objects:
            item = self.objects[self.holding]
            robot = sim.truth
            reach = 0.25 + self.arm_point["x"]
            item.x = robot.x + reach * cos(robot.yaw) - self.arm_point["y"] * sin(robot.yaw)
            item.y = robot.y + reach * sin(robot.yaw) + self.arm_point["y"] * cos(robot.yaw)
            item.z = max(0.12, 0.32 + self.arm_point["z"])

    def gait_joint_positions(self):
        offsets = {
            "walk": (0, pi, pi / 2, pi * 1.5), "amble": (0, pi, 0, pi),
            "trot": (0, pi, pi, 0), "march": (0, pi, pi, 0),
        }
        stride = self.stance * 0.57
        positions = []
        for offset in offsets[self.gait_mode]:
            wave = sin(self.phase + offset)
            positions.extend([stride * wave, max(0, wave) * stride * self.gait["z_clearance"] * 0.43])
        return positions

    def joint_state(self, stamp):
        if self.servo_action is None:
            positions = self.gait_joint_positions()
        else:
            elapsed_ms = round((self.sim.ticks - self.action_started) * TICK * 1000)
            positions = list(self.servo_action.position_at(elapsed_ms, self.servo_action_initial))
        return {
            "header": header(stamp, "base_link"), "name": JOINTS + ARM_JOINTS,
            "position": positions + self.arm_angles, "velocity": [], "effort": [],
        }

    def samples(self, stamp, messages, wanted, external_map):
        scan = messages["/scan"]
        self.latest_scan = scan
        if self.mapping and not external_map:
            self.mapper.observe(self.sim.odom, scan)
            messages["/tf"]["transforms"].insert(0, self.mapper.tf(stamp, self.sim.odom))
            if self.sim.ticks % 20 == 5:
                messages["/map"] = self.mapper.map(stamp)
            messages["/sim/localization"] = {"header": header(stamp, "map"), "pose": self.mapper.pose.pose()}
            if self.known_map:
                messages["/amcl_pose"] = {"header": header(stamp, "map"),
                                         "pose": {"pose": self.mapper.pose.pose(), "covariance": [0.0] * 36}}
        joints = self.joint_state(stamp)
        front = min(4.0, max(0.02, ultrasonic(self.sim.truth, self.sim.boxes)))
        truth = self.sim.truth.pose()
        truth["position"]["z"] = self.base_z
        mech = self.mech.snapshot(self.sim.ticks, stamp)
        messages["/tf"]["transforms"].extend(tornado_transforms(stamp, mech["tornado"]))
        messages["/tf"]["transforms"].extend(radar_transforms(stamp, mech["rvf"]))
        if RVF_SCAN in wanted and (scan := self.mech.radar.scan(self.sim.ticks, stamp)) is not None:
            messages[RVF_SCAN] = scan
        messages.update({
            MECH_STATE: mech,
            **dict(telemetry_samples(mech)),
            "/joint_states": joints,
            "/ultrasonic": {
                "header": header(stamp, "ultrasonic_link"), "radiation_type": 0, "field_of_view": 0.38,
                "min_range": 0.02, "max_range": 4.0, "range": front,
            },
            "/touch": {"data": self.touch or self.sim.collision},
            "/sim/humidity": {"header": header(stamp, "base_link"), "relative_humidity": self.humidity, "variance": 0.0},
            "/sim/led/color": dict(zip("rgba", [channel / 255 for channel in self.led] + [1.0])),
            "/sim/matrix/columns": {"data": self.matrix_columns.copy()},
            "/sim/buzzer/frequency": {"data": self.buzzer_frequency if self.sim.ticks < self.buzzer_end_tick else 0},
            "/sim/mech/bay/opening": {"data": mech["bay_opening"]},
            "/sim/mech/light/active": {"data": mech["light_active"]},
            "/sim/speech": {"data": self.speech},
            "/sim/speech/heard": {"data": self.heard},
            "/sim/gesture/recognized": {"data": self.recognized_gesture},
            "/sim/vision/external_result": {"data": self.external_detection_report},
            "/sim/actions/state": {"data": self.action_status},
            "/sim/temperature": {"header": header(stamp, "base_link"), "temperature": self.temperature, "variance": 0.0},
            "/sim/ground_truth": {"header": header(stamp, "world"), "child_frame_id": "base_link",
                                   "pose": {"pose": truth, "covariance": [0.0] * 36},
                                   "twist": {"twist": self.sim.velocity.twist(), "covariance": [0.0] * 36}},
            "/sim/puppy": {
                "pose": self.pose.copy(), "gait": self.gait_mode, "action": self.action, "skill": self.mode,
                "joints": joints["position"], "arm": self.arm_angles.copy(), "arm_point": self.arm_point.copy(),
                "arm_visible": self.arm_visible, "holding": self.holding, "led": self.led.copy(), "display": self.display,
                "speech": self.speech, "buzzer": self.buzzer.copy(), "touch": self.touch or self.sim.collision, "range": front,
                "mech": mech,
                "objects": [asdict(item) for item in self.objects.values()], "base_z": self.base_z,
                "navigating": self.nav is not None, "mapping": "external" if external_map else
                "known_map" if self.known_map else "scan_match" if self.mapping else "off",
            },
            "/sim/vision": {
                "header": header(stamp, "camera_optical_frame"), "objects": self.detect(),
                "gesture": self.gesture, "line_bearing": line_bearing(self.sim.truth) if self.sim.layout == "training" else None,
            },
        })
        if self.nav is not None and self.sim.ticks % 20 == 5:
            messages["/plan"] = self.nav.path_message(header(stamp, "map"))
        if self.sim.ticks % 10 == 5:
            messages.update(self.camera.frames(stamp, self.objects, self.pose, wanted))
        return messages
