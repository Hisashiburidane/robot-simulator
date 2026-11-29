"""Runtime catalog and interfaces for the ROS learning workbench. Wire field names are shared with TypeScript.

The simulator owns device state. The catalog describes how a learner can observe or
change it. ROS topic and service discovery remains the authority on availability.
"""

from typing import Literal, Protocol, TypedDict


class Endpoint(TypedDict):
    # Absolute graph name, or a parameter key relative to the owning node.
    name: str
    kind: Literal["topic", "service", "action", "parameter"]
    # Fully qualified ROS interface type, or the ROS parameter type such as "double".
    ros_type: str
    # Operation available to the learner. A control and its feedback are separate entries.
    operation: Literal["subscribe", "publish", "call", "send_goal", "get", "set"]
    # Parameters belong to a node. Null for other endpoint kinds.
    node: str | None
    # Unit of the observed or controlled value. Null for composite/non-numeric interfaces.
    unit: str | None


class DeviceDescription(TypedDict):
    id: str
    label: str
    endpoints: list[Endpoint]


class LessonOperation(TypedDict):
    label: str
    # Exact argv including "ros2". One item per argument, without shell quoting.
    argv: list[str]


class FeedbackBinding(TypedDict):
    # Use the matching source on the same simulator instance. Only "ros2" names receive
    # a native robot namespace. "virtual" names follow the current rosbridge contract.
    source: Literal["ros2", "virtual"]
    topic: str
    # Path into the received message, e.g. ["temperature"]. Empty means the whole message.
    field_path: list[str]
    view: Literal["number", "color", "image", "trajectory", "scan", "objects", "text"]
    label: str
    unit: str | None


class LessonScene(TypedDict):
    id: str
    label: str
    device_ids: list[str]
    # These names must resolve in the active profile. Populate from profile bindings.
    operations: list[LessonOperation]
    feedback: list[FeedbackBinding]


class LearningCatalog(TypedDict):
    version: Literal[1]
    profile: str
    devices: list[DeviceDescription]
    scenes: list[LessonScene]


class CatalogProvider(Protocol):
    def catalog(self, profile: str, namespace: str) -> LearningCatalog: ...


class LearningSession(Protocol):
    """One learning terminal connection. All requests below concern this session only."""

    async def execute(self, request_id: str, command: str) -> None:
        """Parse once, emit started with resolved argv, then stdout/stderr and one exit."""
        ...

    async def interrupt(self, request_id: str) -> None:
        """Interrupt the named foreground command. Repeated interrupts are idempotent."""
        ...

    async def close(self) -> None:
        """Release CLI processes and subscriptions when the browser disconnects."""
        ...


def endpoint(name, ros_type, operation="subscribe", unit=None) -> Endpoint:
    return {"name": name, "kind": "service" if operation == "call" else "topic",
            "ros_type": ros_type, "operation": operation, "node": None, "unit": unit}


def feedback(topic, label, view, *path, unit=None) -> FeedbackBinding:
    return {"source": "virtual", "topic": topic, "label": label, "view": view,
            "field_path": list(path), "unit": unit}


class DeviceCatalog:
    def catalog(self, profile: str, namespace: str) -> LearningCatalog:
        if profile not in ("puppypi", "environment"):
            raise ValueError(f"unknown learning profile {profile}")
        namespace = namespace.strip("/")
        if namespace and any(not part.isascii() or not part.isidentifier() for part in namespace.split("/")):
            raise ValueError("invalid ROS namespace")
        prefix = f"/{namespace}" if namespace else ""
        devices: dict[str, DeviceDescription] = {}

        def register(identity, label, **interfaces):
            for item in interfaces.values():
                item["name"] = prefix + item["name"]
            devices[identity] = {"id": identity, "label": label, "endpoints": list(interfaces.values())}
            return interfaces

        def read(label, item) -> LessonOperation:
            return {"label": label, "argv": ["ros2", "topic", "echo", "--once", item["name"]]}

        def write(label, item, payload) -> LessonOperation:
            command = ["service", "call"] if item["kind"] == "service" else ["topic", "pub", "--once"]
            return {"label": label, "argv": ["ros2", *command, item["name"], item["ros_type"], payload]}

        def scene(identity, label, device_ids, operations, *bindings) -> LessonScene:
            return {"id": identity, "label": label, "device_ids": device_ids, "operations": operations, "feedback": list(bindings)}

        temperature = register("temperature", "温度计",
                               sample=endpoint("/sim/temperature", "sensor_msgs/msg/Temperature", unit="°C"),
                               setting=endpoint("/sim/environment/set_temperature", "std_msgs/msg/Float64", "publish", "°C"))
        humidity = register("humidity", "湿度计",
                            sample=endpoint("/sim/humidity", "sensor_msgs/msg/RelativeHumidity", unit="0–1"),
                            setting=endpoint("/sim/environment/set_humidity", "std_msgs/msg/Float64", "publish", "0–1"))
        scenes = [
            scene("discover", "发现接口", [], [
                {"label": "列出节点", "argv": ["ros2", "node", "list"]},
                {"label": "列出话题和类型", "argv": ["ros2", "topic", "list", "-t"]},
                {"label": "查看温度话题", "argv": ["ros2", "topic", "info", temperature["sample"]["name"]]},
                {"label": "列出服务", "argv": ["ros2", "service", "list"]},
            ]),
            scene("environment", "温湿度", ["temperature", "humidity"], [
                read("读取一次温度", temperature["sample"]), read("读取一次湿度", humidity["sample"]),
                write("温度设为 30 °C", temperature["setting"], "{data: 30.0}"),
                write("湿度设为 65%", humidity["setting"], "{data: 0.65}"),
                {"label": "测量温度发布频率", "argv": ["ros2", "topic", "hz", temperature["sample"]["name"]]},
            ], feedback("/sim/temperature", "温度", "number", "temperature", unit="°C"),
               feedback("/sim/humidity", "相对湿度", "number", "relative_humidity", unit="%")),
        ]
        if profile == "environment":
            return {"version": 1, "profile": profile, "devices": list(devices.values()), "scenes": scenes}

        light = register("light", "灯光",
                         command=endpoint("/sim/torch", "std_msgs/msg/Bool", "publish"),
                         sample=endpoint("/sim/led/color", "std_msgs/msg/ColorRGBA"))
        motion = register("motion", "底盘与里程计", odom=endpoint("/odom", "nav_msgs/msg/Odometry"),
                          velocity=endpoint("/cmd_vel", "geometry_msgs/msg/Twist", "publish", "m/s"),
                          training=endpoint("/sim/training/load", "std_srvs/srv/Trigger", "call"),
                          patrol=endpoint("/sim/patrol/enable", "std_srvs/srv/SetBool", "call"))
        lidar = register("lidar", "激光雷达", scan=endpoint("/scan", "sensor_msgs/msg/LaserScan", unit="m"))
        ultrasonic = register("ultrasonic", "超声波", sample=endpoint("/ultrasonic", "sensor_msgs/msg/Range", unit="m"))
        imu = register("imu", "惯性传感器", sample=endpoint("/imu/data", "sensor_msgs/msg/Imu"))
        camera = register("camera", "相机", image=endpoint("/image_raw/compressed", "sensor_msgs/msg/CompressedImage"),
                          info=endpoint("/camera_info", "sensor_msgs/msg/CameraInfo"),
                          recognition=endpoint("/sim/vision/enable_color_detection", "std_srvs/srv/SetBool", "call"))
        scenes.extend([
            scene("light", "灯光", ["light"], [
                write("开灯", light["command"], "{data: true}"), write("关灯", light["command"], "{data: false}"),
                read("读回灯光颜色", light["sample"]),
            ], feedback("/sim/led/color", "设备实际颜色", "color")),
            scene("patrol", "巡线", ["motion"], [
                write("加载训练场", motion["training"], "{}"),
                write("开始巡线", motion["patrol"], "{data: true}"),
                write("停止巡线", motion["patrol"], "{data: false}"),
                read("读回里程计", motion["odom"]),
            ], feedback("/odom", "里程计轨迹", "trajectory", "pose", "pose", "position"),
               feedback("/sim/puppy", "当前技能", "text", "skill"),
               feedback("/sim/state", "纵向速度", "number", "velocity", "x", unit="m/s")),
            scene("range", "雷达与测距", ["lidar", "ultrasonic", "imu"], [
                read("读取扫描", lidar["scan"]), read("读取超声波", ultrasonic["sample"]),
                read("读取 IMU", imu["sample"]),
            ], feedback("/scan", "激光扫描", "scan"),
               feedback("/ultrasonic", "前方距离", "number", "range", unit="m")),
            scene("vision", "相机与识别", ["camera", "motion"], [
                write("加载视觉训练场", motion["training"], "{}"),
                read("读取相机标定", camera["info"]),
                write("开启颜色识别", camera["recognition"], "{data: true}"),
                write("关闭颜色识别", camera["recognition"], "{data: false}"),
            ], feedback("/image_raw/compressed", "相机画面", "image"),
               feedback("/sim/puppy", "当前技能", "text", "skill"),
               feedback("/sim/vision", "合成场景目标", "objects", "objects")),
        ])
        return {"version": 1, "profile": profile, "devices": list(devices.values()), "scenes": scenes}
