"""Runtime catalog and interfaces for the ROS learning workbench. Wire field names are shared with TypeScript.

The simulator owns device state. The catalog describes how a learner can observe or
change it. ROS topic and service discovery remains the authority on availability.
"""

from typing import Literal, Protocol, TypedDict

from sim.mech import (
    ADAPTER_NODE, FOLD_ACTION, FOLD_TYPE, FORM_SERVICES, MECH, MECH_STATE, MECH_TELEMETRY,
    NACELLE_SERVICE_TYPE, RESET_SUPER, SUPER_POWER, TORNADO_ANGLES, TORNADO_SYNC,
)
from sim.mech_devices import (
    ARMOR_DIAGNOSTICS, ARMOR_JAM, ARMOR_OPEN, CHANNEL_SWITCH_TYPE, RVF_DEPLOY, RVF_ENABLE,
    RVF_PERIOD, RVF_PERIOD_TYPE, RVF_SCAN, SPEAKER_CONFIG, SPEAKER_CONFIG_TYPE, SPEAKER_MOUNT,
)
from sim.ros_names import RosNames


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
    view: Literal["number", "switch", "color", "matrix", "image", "trajectory", "scan", "objects", "detections", "text"]
    label: str
    unit: str | None
    scale: int


class LessonSection(TypedDict):
    id: str
    label: str
    device_ids: list[str]
    # These names must resolve in the active profile. Populate from profile bindings.
    operations: list[LessonOperation]
    feedback: list[FeedbackBinding]


class LessonScene(LessonSection, total=False):
    sections: list[LessonSection]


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
    kind = {"call": "service", "send_goal": "action"}.get(operation, "topic")
    return {"name": name, "kind": kind,
            "ros_type": ros_type, "operation": operation, "node": None, "unit": unit}


def feedback(topic, label, view, *path, unit=None, scale=1) -> FeedbackBinding:
    return {"source": "virtual", "topic": topic, "label": label, "view": view,
            "field_path": list(path), "unit": unit, "scale": scale}


class DeviceCatalog:
    def catalog(self, profile: str, namespace: str, *, remaps: dict[str, str] | None = None) -> LearningCatalog:
        if profile not in ("puppypi", "environment"):
            raise ValueError(f"unknown learning profile {profile}")
        names = RosNames(namespace, remaps)
        devices: dict[str, DeviceDescription] = {}
        registered: set[str] = set()

        def register(identity, label, **interfaces):
            for item in interfaces.values():
                if item["kind"] == "parameter":
                    item["node"] = names.prefix + item["node"]
                else:
                    registered.add(item["name"])
                    item["name"] = names.resolve(item["name"])
            devices[identity] = {"id": identity, "label": label, "endpoints": list(interfaces.values())}
            return interfaces

        def read(label, item) -> LessonOperation:
            return {"label": label, "argv": ["ros2", "topic", "echo", "--once", item["name"]]}

        def write(label, item, payload) -> LessonOperation:
            command = ["service", "call"] if item["kind"] == "service" else ["topic", "pub", "--once"]
            return {"label": label, "argv": ["ros2", *command, item["name"], item["ros_type"], payload]}

        def scene(identity, label, device_ids, operations, *bindings) -> LessonScene:
            return {"id": identity, "label": label, "device_ids": device_ids, "operations": operations, "feedback": list(bindings)}

        def set_parameter(label, item, payload) -> LessonOperation:
            return {"label": label, "argv": ["ros2", "param", "set", item["node"], item["name"], payload]}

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
               feedback("/sim/humidity", "相对湿度", "number", "relative_humidity", unit="%", scale=100)),
        ]
        if profile == "environment":
            names.validate_endpoints(registered, require_known=False)
            return {"version": 1, "profile": profile, "devices": list(devices.values()), "scenes": scenes}

        light = register("light", "灯光",
                         command=endpoint("/sim/torch", "std_msgs/msg/Bool", "publish"),
                         rgb=endpoint("/sim/led/set_color", "std_msgs/msg/ColorRGBA", "publish"),
                         sample=endpoint("/sim/led/color", "std_msgs/msg/ColorRGBA"))
        matrix = register("matrix", "16×8 点阵",
                          command=endpoint("/sim/matrix/set_columns", "std_msgs/msg/UInt8MultiArray", "publish"),
                          sample=endpoint("/sim/matrix/columns", "std_msgs/msg/UInt8MultiArray"))
        buzzer = register("buzzer", "蜂鸣器",
                           command=endpoint("/sim/buzzer/beep", "std_msgs/msg/UInt16", "publish", "Hz"),
                           sample=endpoint("/sim/buzzer/frequency", "std_msgs/msg/UInt16", unit="Hz"))
        bay = register("mech_bay", "机甲舱门",
                       command=endpoint("/sim/mech/bay/set_open", "std_srvs/srv/SetBool", "call"),
                       sample=endpoint("/sim/mech/bay/opening", "std_msgs/msg/Float64", unit="0–1"))
        light_effect = register("mech_light", "镭射灯效",
                                command=endpoint("/sim/mech/light/pulse", "std_msgs/msg/Bool", "publish"),
                                sample=endpoint("/sim/mech/light/active", "std_msgs/msg/Bool"))
        def telemetry(path, unit=None):
            name = f"{MECH}/{path}"
            return endpoint(name, MECH_TELEMETRY[name][0], unit=unit)

        forms = register("mech_form", "变形系统", state=telemetry("form"),
                         **{form: endpoint(path, "std_srvs/srv/Trigger", "call") for path, form in FORM_SERVICES.items()})
        packs = register("mech_mount", "附件挂架", sample=telemetry("packs"))
        display = register("mech_display", "模型动画",
                           salvo=endpoint(f"{MECH}/display/play_super_salvo", "std_srvs/srv/Trigger", "call"),
                           armored_salvo=endpoint(f"{MECH}/display/play_armored_salvo", "std_srvs/srv/Trigger", "call"),
                           burst=endpoint(f"{MECH}/display/play_gunpod_burst", "std_srvs/srv/Trigger", "call"),
                           clip=telemetry("display/clip"), progress=telemetry("display/progress", "0–1"))
        clip_feedback = (feedback(f"{MECH}/display/clip", "最近播放", "text", "data"),
                         feedback(f"{MECH}/display/progress", "动画进度", "number", "data", unit="%", scale=100))
        super_pack = register("mech_super", "Super Pack",
                              mount=endpoint(f"{MECH}/super/set_mounted", "std_srvs/srv/SetBool", "call"),
                              setting={"kind": "parameter", "name": SUPER_POWER, "node": ADAPTER_NODE,
                                       "ros_type": "integer", "operation": "set", "unit": "%"},
                              power=telemetry("super/power", "%"),
                              temperature=telemetry("super/temperature", "°C"),
                              speed=telemetry("super/rpm", "rpm"), state=telemetry("super/state"),
                              reset=endpoint(RESET_SUPER, "std_srvs/srv/Trigger", "call"))
        fold_pack = register("mech_fold", "Fold Booster",
                             mount=endpoint(f"{MECH}/fold/set_mounted", "std_srvs/srv/SetBool", "call"),
                             goal=endpoint(FOLD_ACTION, FOLD_TYPE, "send_goal"),
                             phase=telemetry("fold/phase"), progress=telemetry("fold/progress", "0–1"))
        tornado = register("mech_tornado", "Tornado Pack",
                           mount=endpoint(f"{MECH}/tornado/set_mounted", "std_srvs/srv/SetBool", "call"),
                           sync=endpoint(TORNADO_SYNC, "std_srvs/srv/SetBool", "call"),
                           angles=endpoint(TORNADO_ANGLES, NACELLE_SERVICE_TYPE, "call", "rad"),
                           joints=telemetry("tornado/joint_states", "rad"),
                           mode=telemetry("tornado/mode"), state=telemetry("tornado/state"),
                           frames=endpoint("/tf", "tf2_msgs/msg/TFMessage"))
        armored = register("mech_armored", "Armored Pack",
                           mount=endpoint(f"{MECH}/armored/set_mounted", "std_srvs/srv/SetBool", "call"),
                           panels=endpoint(ARMOR_OPEN, CHANNEL_SWITCH_TYPE, "call"),
                           jam=endpoint(ARMOR_JAM, CHANNEL_SWITCH_TYPE, "call"),
                           status=telemetry("armored/diagnostics"))
        speakers = register("mech_speakers", "Fold Speakers",
                            mount=endpoint(f"{MECH}/speakers/set_mounted", "std_srvs/srv/SetBool", "call"),
                            channel=endpoint(SPEAKER_MOUNT, CHANNEL_SWITCH_TYPE, "call"),
                            config=endpoint(SPEAKER_CONFIG, SPEAKER_CONFIG_TYPE, "call"),
                            left=endpoint(f"{MECH}/speakers/test_left", "std_srvs/srv/Trigger", "call"),
                            right=endpoint(f"{MECH}/speakers/test_right", "std_srvs/srv/Trigger", "call"),
                            left_level=telemetry("speakers/left/level", "0–1"),
                            right_level=telemetry("speakers/right/level", "0–1"))
        rvf = register("mech_rvf", "RVF‑25 侦察套件",
                       mount=endpoint(f"{MECH}/rvf/set_mounted", "std_srvs/srv/SetBool", "call"),
                       deploy=endpoint(RVF_DEPLOY, "std_srvs/srv/SetBool", "call"),
                       scan=endpoint(RVF_ENABLE, "std_srvs/srv/SetBool", "call"),
                       period=endpoint(RVF_PERIOD, RVF_PERIOD_TYPE, "call", "ms"),
                       sample=endpoint(RVF_SCAN, "sensor_msgs/msg/LaserScan", unit="m"),
                       status=telemetry("rvf/state"), interval=telemetry("rvf/period", "ms"),
                       frames=endpoint("/tf", "tf2_msgs/msg/TFMessage"))
        voice = register("voice", "模拟语音",
                         input=endpoint("/sim/voice", "std_msgs/msg/String", "publish"),
                         asr=endpoint("/sim/speech/asr_result", "std_msgs/msg/String", "publish"),
                         heard=endpoint("/sim/speech/heard", "std_msgs/msg/String"),
                         tts=endpoint("/sim/speech/tts_request", "std_msgs/msg/String"),
                         say=endpoint("/sim/speech/say", "std_msgs/msg/String", "publish"),
                         sample=endpoint("/sim/speech", "std_msgs/msg/String"),
                         wakeup=endpoint("/vocal_detect/enable_wakeup", "std_srvs/srv/SetBool", "call"))
        actions = register("actions", "动作组",
                           start=endpoint("/sim/actions/run", "std_msgs/msg/String", "publish"),
                           status=endpoint("/sim/actions/state", "std_msgs/msg/String"),
                           list=endpoint("/sim/actions/list", "std_srvs/srv/Trigger", "call"),
                           cancel=endpoint("/sim/actions/cancel", "std_srvs/srv/Trigger", "call"),
                           joints=endpoint("/joint_states", "sensor_msgs/msg/JointState", unit="rad"))
        motion = register("motion", "底盘与里程计", odom=endpoint("/odom", "nav_msgs/msg/Odometry"),
                          velocity=endpoint("/cmd_vel", "geometry_msgs/msg/Twist", "publish", "m/s"),
                          training=endpoint("/sim/training/load", "std_srvs/srv/Trigger", "call"),
                          patrol=endpoint("/sim/patrol/enable", "std_srvs/srv/SetBool", "call"))
        lidar = register("lidar", "激光雷达", scan=endpoint("/scan", "sensor_msgs/msg/LaserScan", unit="m"))
        ultrasonic = register("ultrasonic", "超声波", sample=endpoint("/ultrasonic", "sensor_msgs/msg/Range", unit="m"))
        imu = register("imu", "惯性传感器", sample=endpoint("/imu/data", "sensor_msgs/msg/Imu"))
        camera = register("camera", "相机", image=endpoint("/image_raw/compressed", "sensor_msgs/msg/CompressedImage"),
                          raw=endpoint("/image_raw", "sensor_msgs/msg/Image"),
                          info=endpoint("/camera_info", "sensor_msgs/msg/CameraInfo"),
                          recognition=endpoint("/sim/vision/enable_color_detection", "std_srvs/srv/SetBool", "call"))
        model = register("vision_model", "外部视觉模型",
                         report=endpoint("/sim/vision/model_result", "std_msgs/msg/String", "publish"),
                         sample=endpoint("/sim/vision/external_result", "std_msgs/msg/String"))
        gesture = register("gesture", "手势识别",
                           input=endpoint("/sim/gesture", "std_msgs/msg/String", "publish"),
                           sample=endpoint("/sim/gesture/recognized", "std_msgs/msg/String"),
                           toggle=endpoint("/sim/vision/enable_gesture", "std_srvs/srv/SetBool", "call"))
        scenes.extend([
            scene("light", "灯光", ["light"], [
                write("开灯", light["command"], "{data: true}"), write("关灯", light["command"], "{data: false}"),
                write("设为橙色", light["rgb"], "{r: 1.0, g: 0.4, b: 0.0, a: 1.0}"),
                read("读回灯光颜色", light["sample"]),
            ], feedback("/sim/led/color", "设备实际颜色", "color")),
            scene("accessories", "点阵与蜂鸣", ["matrix", "buzzer"], [
                write("点阵显示图案", matrix["command"],
                      "{data: [0, 0, 0, 0, 6, 9, 17, 34, 34, 17, 9, 6, 0, 0, 0, 0]}"),
                write("清空点阵", matrix["command"],
                      "{data: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0]}"),
                read("读回点阵列数据", matrix["sample"]),
                write("蜂鸣 1 秒", buzzer["command"], "{data: 880}"),
                read("读取当前蜂鸣频率", buzzer["sample"]),
            ], feedback("/sim/matrix/columns", "点阵", "matrix", "data"),
               feedback("/sim/buzzer/frequency", "当前蜂鸣频率（0 表示静音）", "number", "data", unit="Hz")),
            {**scene("mech", "机甲附件", ["mech_mount", "mech_form"], [read("查询已装附件", packs["sample"]),
                        *(write(f"切换到 {form}", forms[form], "{}") for form in FORM_SERVICES.values()),
                        read("读取机体形态", forms["state"])],
                     feedback(f"{MECH}/form", "机体形态", "text", "data"),
                     feedback(f"{MECH}/packs", "已装附件", "text", "data")),
             "sections": [
                scene("super", "Super Pack", ["mech_super", "mech_display"], [
                    write("装上 Super Pack", super_pack["mount"], "{data: true}"),
                    set_parameter("低功率测试（40%）", super_pack["setting"], "40"),
                    set_parameter("过热实验（100%）", super_pack["setting"], "100"),
                    set_parameter("关闭推进器", super_pack["setting"], "0"),
                    write("清除过热保护", super_pack["reset"], "{}"),
                    write("拆下 Super Pack", super_pack["mount"], "{data: false}"),
                    {"label": "读取设定功率",
                     "argv": ["ros2", "param", "get", super_pack["setting"]["node"], SUPER_POWER]},
                    write("播放16枚微型导弹齐射", display["salvo"], "{}"),
                ], *clip_feedback, feedback(f"{MECH}/super/state", "推进器状态", "text", "data"),
                   feedback(f"{MECH}/super/power", "设定功率", "number", "data", unit="%"),
                   feedback(f"{MECH}/super/rpm", "转速", "number", "data", unit="rpm"),
                   feedback(f"{MECH}/super/temperature", "温度", "number", "temperature", unit="°C")),
                scene("fold", "Fold Booster", ["mech_fold"], [
                    write("装上 Fold Booster", fold_pack["mount"], "{data: true}"),
                    {"label": "发起折跃（充能 8 秒）",
                     "argv": ["ros2", "action", "send_goal", fold_pack["goal"]["name"], FOLD_TYPE,
                              "{charge_seconds: 8.0}", "--feedback"]},
                    write("拆下 Fold Booster", fold_pack["mount"], "{data: false}"),
                    {"label": "列出 Action 接口", "argv": ["ros2", "action", "list", "-t"]},
                ], feedback(f"{MECH}/fold/phase", "折跃阶段", "text", "data"),
                   feedback(f"{MECH}/fold/progress", "充能进度", "number", "data", unit="%", scale=100)),
                scene("tornado", "Tornado Pack", ["mech_tornado"], [
                    write("装上 Tornado Pack", tornado["mount"], "{data: true}"),
                    write("切到独立模式", tornado["sync"], "{data: false}"),
                    write("左右分别转动", tornado["angles"], "{left: 0.50, right: -0.35}"),
                    write("切到同步模式", tornado["sync"], "{data: true}"),
                    write("两侧转到同一角度", tornado["angles"], "{left: 0.30, right: 0.30}"),
                    write("两侧回到中位", tornado["angles"], "{left: 0.0, right: 0.0}"),
                    read("读取吊舱关节角", tornado["joints"]),
                    read("读取 TF 坐标关系", tornado["frames"]),
                    write("拆下 Tornado Pack", tornado["mount"], "{data: false}"),
                ], feedback(f"{MECH}/tornado/mode", "控制模式", "text", "data"),
                   feedback(f"{MECH}/tornado/state", "到位状态", "text", "data"),
                   feedback(MECH_STATE, "左侧目标", "number", "tornado", "target", "0", unit="rad"),
                   feedback(MECH_STATE, "右侧目标", "number", "tornado", "target", "1", unit="rad"),
                   feedback(f"{MECH}/tornado/joint_states", "左侧实测", "number", "position", "0", unit="rad"),
                   feedback(f"{MECH}/tornado/joint_states", "右侧实测", "number", "position", "1", unit="rad")),
                scene("armored", "Armored Pack", ["mech_armored", "mech_display"], [
                    write("装上 Armored Pack", armored["mount"], "{data: true}"),
                    write("播放64枚重装导弹齐射", display["armored_salvo"], "{}"),
                    write("打开左舱盖", armored["panels"], "{channel: left, enabled: true}"),
                    write("打开右舱盖", armored["panels"], "{channel: right, enabled: true}"),
                    write("注入左舱盖卡滞", armored["jam"], "{channel: left, enabled: true}"),
                    write("关闭左舱盖", armored["panels"], "{channel: left, enabled: false}"),
                    read("读取舱盖诊断", armored["status"]),
                    write("解除左舱盖卡滞", armored["jam"], "{channel: left, enabled: false}"),
                    write("关闭右舱盖", armored["panels"], "{channel: right, enabled: false}"),
                    write("拆下 Armored Pack", armored["mount"], "{data: false}"),
                ], *clip_feedback, feedback(ARMOR_DIAGNOSTICS, "左舱盖诊断", "text", "status", "0", "message"),
                   feedback(ARMOR_DIAGNOSTICS, "右舱盖诊断", "text", "status", "1", "message"),
                   feedback(MECH_STATE, "左舱盖开度", "number", "armored", "left", "opening", unit="%", scale=100),
                   feedback(MECH_STATE, "右舱盖开度", "number", "armored", "right", "opening", unit="%", scale=100)),
                scene("speakers", "Fold Speakers", ["mech_speakers"], [
                    write("装上左右扬声器", speakers["mount"], "{data: true}"),
                    write("测试左声道", speakers["left"], "{}"),
                    write("测试右声道", speakers["right"], "{}"),
                    write("左声道增益设为 25%", speakers["config"], "{channel: left, gain: 0.25, mute: false}"),
                    write("静音左声道", speakers["config"], "{channel: left, gain: 0.25, mute: true}"),
                    read("读取左声道电平", speakers["left_level"]),
                    write("拆下左扬声器", speakers["channel"], "{channel: left, enabled: false}"),
                    write("拆下左右扬声器", speakers["mount"], "{data: false}"),
                ], feedback(f"{MECH}/speakers/left/level", "左声道输出电平", "number", "data", unit="%", scale=100),
                   feedback(f"{MECH}/speakers/right/level", "右声道输出电平", "number", "data", unit="%", scale=100),
                   feedback(MECH_STATE, "左声道增益", "number", "speakers", "left", "gain", unit="%", scale=100),
                   feedback(MECH_STATE, "右声道增益", "number", "speakers", "right", "gain", unit="%", scale=100)),
                scene("rvf", "RVF‑25 侦察", ["mech_rvf"], [
                    write("装上 RVF‑25 侦察套件", rvf["mount"], "{data: true}"),
                    write("展开雷达罩", rvf["deploy"], "{data: true}"),
                    write("开始环境扫描", rvf["scan"], "{data: true}"),
                    write("扫描周期设为 200 ms", rvf["period"], "{period_ms: 200}"),
                    read("读取一次扫描", rvf["sample"]),
                    {"label": "测量扫描频率", "argv": ["ros2", "topic", "hz", rvf["sample"]["name"]]},
                    read("读取雷达 TF", rvf["frames"]),
                    write("停止扫描", rvf["scan"], "{data: false}"),
                    write("收起雷达罩", rvf["deploy"], "{data: false}"),
                    write("拆下 RVF‑25 侦察套件", rvf["mount"], "{data: false}"),
                ], feedback(f"{MECH}/rvf/state", "雷达状态", "text", "data"),
                   feedback(f"{MECH}/rvf/period", "扫描周期", "number", "data", unit="ms"),
                   feedback(RVF_SCAN, "校准室扫描（最后一帧）", "scan")),
                scene("effects", "发射演出与舱门", ["mech_bay", "mech_light", "mech_display"], [
                    write("播放机炮短点射", display["burst"], "{}"),
                    write("打开舱门", bay["command"], "{data: true}"),
                    write("关闭舱门", bay["command"], "{data: false}"),
                    read("读取舱门开度", bay["sample"]),
                    write("触发镭射灯效", light_effect["command"], "{data: true}"),
                    write("熄灭灯效", light_effect["command"], "{data: false}"),
                    read("读取灯效状态", light_effect["sample"]),
                ], feedback(f"{MECH}/bay/opening", "舱门开度", "number", "data", unit="%", scale=100),
                   feedback(f"{MECH}/light/active", "镭射灯效", "switch", "data"), *clip_feedback),
             ]},
            scene("voice", "语音文字模拟", ["voice"], [
                write("启用语音命令", voice["wakeup"], "{data: true}"),
                write("注入识别文本：查询温度", voice["input"], "{data: '温度'}"),
                write("提交播报文本", voice["say"], "{data: '你好，PuppyPi'}"),
                read("读回播报文本", voice["sample"]),
                read("读回识别文本", voice["heard"]),
            ], feedback("/sim/speech/heard", "识别文本", "text", "data"),
               feedback("/sim/speech", "播报文本", "text", "data")),
            scene("actions", "动作组", ["actions"], [
                write("列出可运行的动作", actions["list"], "{}"),
                write("播放挥手，可编辑动作名", actions["start"], "{data: wave}"),
                write("播放足端坐标示例", actions["start"], "{data: foot_reach}"),
                write("取消当前动作", actions["cancel"], "{}"),
                read("读回执行状态", actions["status"]),
                read("读回关节角", actions["joints"]),
            ], feedback("/sim/actions/state", "执行状态", "text", "data")),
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
            scene("vision", "相机与识别", ["camera", "motion", "vision_model"], [
                write("加载视觉训练场", motion["training"], "{}"),
                read("读取相机标定", camera["info"]),
                write("开启颜色识别", camera["recognition"], "{data: true}"),
                write("关闭颜色识别", camera["recognition"], "{data: false}"),
                read("读取外部模型结果", model["sample"]),
            ], feedback("/image_raw/compressed", "相机画面", "image"),
               feedback("/sim/puppy", "当前技能", "text", "skill"),
               feedback("/sim/vision", "合成场景目标", "objects", "objects"),
               feedback("/sim/vision/external_result", "外部模型检测", "detections", "data")),
            scene("gesture", "手势识别", ["gesture", "camera"], [
                write("启用挥手响应", gesture["toggle"], "{data: true}"),
                write("注入已识别的挥手", gesture["input"], "{data: wave}"),
                read("读回手势标签", gesture["sample"]),
                write("停用挥手响应", gesture["toggle"], "{data: false}"),
            ], feedback("/sim/gesture/recognized", "最近识别的手势", "text", "data"),
               feedback("/sim/actions/state", "动作状态", "text", "data")),
        ])
        names.validate_endpoints(registered, require_known=False)
        return {"version": 1, "profile": profile, "devices": list(devices.values()), "scenes": scenes}
