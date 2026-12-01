"""Exercise the browser's Vite-facing sockets against a native Humble graph."""

import json
from math import hypot
import os
import shlex
from time import monotonic, sleep
from urllib.request import urlopen

from websockets.exceptions import WebSocketException
from websockets.sync.client import connect

from sim.learning import DeviceCatalog
from sim.mech import MECH_STATE, MECH_TOPICS
from sim.mech_devices import ARMOR_JAM, RVF_ENABLE, SPEAKER_CONFIG
from sim.ros_names import REMAPS_ENV, RosNames, parse_remaps


WEB = os.environ.get("PUPPYPI_LEARNING_TEST_HOST", "learning-web:5173")
ORIGIN = "http://127.0.0.1:" + os.environ.get("PUPPYPI_LEARNING_WEB_PORT", "5175")
NAMESPACE = os.environ.get("PUPPYPI_LEARNING_NAMESPACE", "puppypi").strip("/")
native = RosNames(NAMESPACE, parse_remaps(os.getenv(REMAPS_ENV, ""))).resolve
SOURCE_STACK = "docker compose -f compose.yaml -f compose.dev.yaml up -d --no-build learning-web"


def send(socket, **packet):
    socket.send(json.dumps(packet))


def wait(socket, accept, seconds=10):
    deadline = monotonic() + seconds
    while monotonic() < deadline:
        packet = json.loads(socket.recv(timeout=max(0, deadline - monotonic())))
        if accept(packet):
            return packet
    raise TimeoutError("expected WebSocket message did not arrive")


def connect_web(path):
    deadline = monotonic() + 60
    while True:
        try:
            return connect(f"ws://{WEB}{path}", origin=ORIGIN, open_timeout=2)
        except (WebSocketException, OSError, TimeoutError):
            if monotonic() >= deadline:
                raise
            sleep(0.2)


def run_command(socket, identifier, command):
    send(socket, op="execute", id=identifier, command=command)
    events = []

    def finish(packet):
        assert packet["id"] == identifier, packet
        events.append(packet)
        return packet["op"] in ("error", "exit")
    final = wait(socket, finish, 18)
    assert events[0]["op"] == "started" and final["op"] == "exit" and final["code"] == 0, events
    return "".join(event["text"] for event in events if event["op"] == "output")


def observed(socket, topic, condition):
    packet = wait(socket, lambda packet: packet.get("topic") == topic and condition(packet["msg"]))
    return packet["msg"]


def virtual_call(socket, service, args):
    send(socket, op="call_service", service=service, args=args, id=service)
    packet = wait(socket, lambda packet: packet.get("id") == service)
    assert packet["result"], packet
    return packet["values"]


def require_source_features(expected, available, component):
    missing = sorted(set(expected) - set(available))
    if missing:
        raise AssertionError(
            f"{component} is missing {', '.join(missing)}. "
            f"It may be running older image-bundled code. Apply the source mounts with: {SOURCE_STACK}"
        )


def check_catalog(catalog):
    assert catalog["version"] == 1, f"Unsupported /learn catalog version: {catalog['version']}"
    expected = {"discover", "environment", "light", "accessories", "mech", "voice", "actions", "patrol", "range", "vision", "gesture"}
    scenes = {scene["id"]: scene for scene in catalog["scenes"]}
    require_source_features(expected, scenes, "/learn course catalog")
    mech = scenes["mech"]
    sections = mech.get("sections", [])
    require_source_features({"super", "fold", "tornado", "armored", "speakers", "rvf", "effects"},
                            {section["id"] for section in sections}, "/learn mech catalog")
    for namespace in ("alpha", "lab/bravo"):
        smaller = DeviceCatalog().catalog("environment", namespace)
        assert {device["id"] for device in smaller["devices"]} == {"temperature", "humidity"}
        assert all(endpoint["name"].startswith(f"/{namespace}/") for device in smaller["devices"] for endpoint in device["endpoints"])
    ids = {device["id"] for device in catalog["devices"]}
    assert all(set(scene["device_ids"]) <= ids for scene in [*scenes.values(), *sections])
    return mech


def check_packs(terminal, browser, mech):
    sections = {section["id"]: section["operations"] for section in mech["sections"]}

    def command(identifier, section, index):
        return run_command(terminal, identifier, shlex.join(sections[section][index]["argv"]))

    for form in ("GERWALK", "BATTROID", "FIGHTER"):
        operation = next(item for item in mech["operations"] if item["label"] == f"切换到 {form}")
        assert "success=True" in run_command(terminal, f"form-{form}", shlex.join(operation["argv"]))
        observed(browser, "/sim/mech/state", lambda msg: msg.get("form") == form)
    assert "success=True" in command("super-mount", "super", 0)
    observed(browser, "/sim/mech/state", lambda msg: msg["super"]["mounted"])
    for name, section, label in (("super_salvo", "super", "播放16枚微型导弹齐射"),
                                 ("gunpod_burst", "effects", "播放机炮短点射")):
        operation = next(item for item in sections[section] if item["label"] == label)
        assert "success=True" in run_command(terminal, name, shlex.join(operation["argv"]))
        observed(browser, "/sim/mech/state", lambda msg: msg["display"]["clip"] == name and msg["display"]["progress"] > 0)
    assert "Set parameter successful" in command("super-heat", "super", 2)
    observed(browser, "/sim/mech/state", lambda msg: msg["super"]["state"] == "overheated")
    assert "success=False" in command("super-early-reset", "super", 4)
    assert "Set parameter successful" in command("super-off", "super", 3)
    observed(browser, "/sim/mech/state", lambda msg: msg["super"]["temperature"] <= 45)
    assert "success=True" in command("super-reset", "super", 4)
    assert "Set parameter successful" in command("super-retry", "super", 1)
    observed(browser, "/sim/mech/state", lambda msg: msg["super"]["rpm"] >= 1000)
    rpm = run_command(terminal, "super-rpm", f"ros2 topic echo --once {native('/sim/mech/super/rpm')}")
    assert int(rpm.split("data: ")[1].splitlines()[0]) >= 1000, rpm
    command("super-retry-off", "super", 3)
    observed(browser, "/sim/mech/state", lambda msg: msg["super"]["rpm"] < 100)
    assert "success=True" in command("super-remove", "super", 5)

    assert "success=True" in command("fold-mount", "fold", 0)
    goal_args = sections["fold"][1]["argv"]
    assert native("/sim/mech/fold/run") in goal_args, goal_args
    send(terminal, op="execute", id="fold-cancel", command=shlex.join(goal_args))
    observed(browser, "/sim/mech/state", lambda msg: msg["fold"]["phase"] == "charging")
    virtual_call(browser, "/sim/pause", {})
    try:
        send(terminal, op="interrupt", id="fold-cancel")
        events = []

        def canceled(packet):
            assert packet["id"] == "fold-cancel", packet
            events.append(packet)
            return packet["op"] in ("exit", "error")

        final = wait(terminal, canceled)
        output = "".join(event["text"] for event in events if event["op"] == "output")
        assert final["op"] == "exit" and final["reason"] == "interrupted" and "CANCELED" in output, events
        observed(browser, "/sim/mech/state", lambda msg: msg["fold"]["phase"] == "standby")
    finally:
        virtual_call(browser, "/sim/resume", {})
    retry = [*goal_args[:5], "{charge_seconds: 2.0}", "--feedback"]
    result = run_command(terminal, "fold-retry", shlex.join(retry))
    assert "Feedback:" in result and "SUCCEEDED" in result, result
    observed(browser, "/sim/mech/state", lambda msg: msg["fold"]["progress"] == 1)
    assert "success=True" in command("fold-remove", "fold", 2)


def check_tornado(terminal, browser, mech):
    operations = next(section["operations"] for section in mech["sections"] if section["id"] == "tornado")
    commands = {operation["label"]: operation["argv"] for operation in operations}

    def run(identifier, label):
        return run_command(terminal, identifier, shlex.join(commands[label]))

    def arrival(left, right):
        observed(browser, "/sim/mech/state", lambda msg: msg["tornado"]["state"] == "at_target"
                 and msg["tornado"]["position"] == [left, right])

    # Preflight accepts the same syntax without invoking a service or taking a CLI slot.
    send(terminal, op="validate", id="preflight-mount", command=shlex.join(commands["装上 Tornado Pack"]))
    assert wait(terminal, lambda packet: packet.get("id") == "preflight-mount")["op"] == "validated"
    send(terminal, op="validate", id="preflight-invalid", command="ros2 topci list")
    assert wait(terminal, lambda packet: packet.get("id") == "preflight-invalid")["op"] == "error"
    observed(browser, MECH_STATE, lambda msg: not msg["tornado"]["mounted"])
    assert "success=True" in run("tornado-mount", "装上 Tornado Pack")
    virtual_call(browser, "/sim/pause", {})
    try:
        assert "success=True" in run("tornado-independent", "左右分别转动")
        moving = observed(browser, MECH_STATE, lambda msg: msg["tornado"]["state"] == "moving")
        assert moving["tornado"]["position"] == [0.0, 0.0]
    finally:
        virtual_call(browser, "/sim/resume", {})
    arrival(0.5, -0.35)
    joint_state = run("tornado-read", "读取吊舱关节角")
    assert "tornado_left_pitch" in joint_state and "tornado_right_pitch" in joint_state and "- -0.35" in joint_state, joint_state
    frames = run("tornado-tf", "读取 TF 坐标关系")
    frame_prefix = f"{NAMESPACE}/" if NAMESPACE else ""
    for frame in ("mech_fighter", "tornado_left_nacelle", "tornado_right_nacelle"):
        assert f"{frame_prefix}{frame}" in frames, frames
    assert "success=True" in run("tornado-sync", "切到同步模式")
    assert "success=False" in run("tornado-mismatch", "左右分别转动")
    assert "success=True" in run("tornado-same-angle", "两侧转到同一角度")
    arrival(0.3, 0.3)
    assert "success=False" in run("tornado-in-use", "拆下 Tornado Pack")
    assert "success=True" in run("tornado-neutral", "两侧回到中位")
    arrival(0.0, 0.0)
    assert "success=True" in run("tornado-remove", "拆下 Tornado Pack")


def check_maintenance_and_recon(terminal, browser, mech):
    commands = {operation["label"]: operation["argv"]
                for section in mech["sections"] for operation in section["operations"]}

    def run(identifier, label):
        return run_command(terminal, identifier, shlex.join(commands[label]))

    def state(check):
        return observed(browser, "/sim/mech/state", check)

    assert "success=True" in run("armored-mount", "装上 Armored Pack")
    assert "success=True" in run("armored-salvo", "播放64枚重装导弹齐射")
    state(lambda msg: msg["display"]["clip"] == "armored_salvo" and msg["display"]["progress"] > 0)
    assert "success=True" in run("armored-open", "打开左舱盖")
    state(lambda msg: msg["armored"]["left"]["opening"] == 1)
    assert "success=True" in run("armored-jam", "注入左舱盖卡滞")
    assert "success=False" in run("armored-blocked", "关闭左舱盖")
    status = run("armored-diagnostics", "读取舱盖诊断")
    assert "armored/left_panel" in status and "jammed" in status, status
    assert "success=True" in run("armored-release", "解除左舱盖卡滞")
    assert "success=True" in run("armored-close", "关闭左舱盖")
    state(lambda msg: msg["armored"]["left"]["state"] == "closed")
    assert "success=True" in run("armored-remove", "拆下 Armored Pack")

    assert "success=True" in run("speakers-mount", "装上左右扬声器")
    assert "success=True" in run("speakers-config", "左声道增益设为 25%")
    assert "success=True" in run("speakers-left", "测试左声道")
    state(lambda msg: msg["speakers"]["left"]["level"] == 0.25 and msg["speakers"]["right"]["level"] == 0)
    assert "success=True" in run("speakers-mute", "静音左声道")
    assert "success=True" in run("speakers-right", "测试右声道")
    state(lambda msg: msg["speakers"]["left"]["muted"] and msg["speakers"]["right"]["level"] == 0.6)
    level = run("speakers-level", "读取左声道电平")
    assert "data: 0.0" in level, level
    assert "success=True" in run("speakers-remove", "拆下左右扬声器")

    assert "success=True" in run("rvf-mount", "装上 RVF‑25 侦察套件")
    assert "success=False" in run("rvf-not-deployed", "开始环境扫描")
    assert "success=True" in run("rvf-deploy", "展开雷达罩")
    state(lambda msg: msg["rvf"]["state"] == "deployed")
    assert "success=True" in run("rvf-period", "扫描周期设为 200 ms")
    assert "success=True" in run("rvf-start", "开始环境扫描")
    scan = run("rvf-scan", "读取一次扫描")
    frame_prefix = f"{NAMESPACE}/" if NAMESPACE else ""
    assert f"{frame_prefix}rvf_radar" in scan and "ranges:" in scan, scan
    period = float(scan.split("scan_time: ", 1)[1].splitlines()[0])
    assert abs(period - 0.2) < 1e-5, scan
    frames = run("rvf-tf", "读取雷达 TF")
    assert f"{frame_prefix}rvf_mast" in frames and f"{frame_prefix}rvf_radar" in frames, frames
    assert "success=True" in run("rvf-stop", "停止扫描")
    assert "success=True" in run("rvf-stow", "收起雷达罩")
    state(lambda msg: msg["rvf"]["state"] == "stowed")
    assert "success=True" in run("rvf-remove", "拆下 RVF‑25 侦察套件")


def main():
    with connect_web("/learn") as terminal, connect_web("/rosbridge") as browser:
        with urlopen(f"http://{WEB}/", timeout=5) as page:
            assert '<div id="root">' in page.read().decode()
        send(terminal, op="catalog", id="catalog")
        catalog = wait(terminal, lambda packet: packet["op"] == "catalog")["catalog"]
        mech = check_catalog(catalog)
        virtual_topics = virtual_call(browser, "/rosapi/topics", {})["topics"]
        require_source_features(MECH_TOPICS, virtual_topics, "/rosbridge simulator topics")

        required = {native(service) for service in ("/sim/patrol/enable", ARMOR_JAM, SPEAKER_CONFIG, RVF_ENABLE)}
        for attempt in range(6):
            services = run_command(terminal, f"services-{attempt}", "ros2 service list")
            missing = required - set(services.splitlines())
            if not missing:
                break
            sleep(0.4)
        else:
            raise AssertionError(
                f"The native adapter is missing services: {', '.join(sorted(missing))}. "
                "Inspect the learning container logs for interface build or adapter startup errors."
            )

        # Keep the lesson repeatable in a stack that may already have an open browser.
        virtual_call(browser, "/sim/resume", {})
        virtual_call(browser, "/sim/configure", {"layout": "warehouse", "preset": "ideal"})
        virtual_call(browser, "/sim/reset", {})
        for topic in ("/sim/temperature", "/sim/humidity", "/sim/led/color", "/sim/state", "/sim/puppy", "/sim/vision",
                      "/sim/matrix/columns", "/sim/buzzer/frequency", "/sim/speech",
                      "/sim/actions/state", "/joint_states", "/sim/speech/heard", "/sim/speech/tts_request",
                      "/sim/vision/external_result", "/sim/gesture/recognized",
                      "/sim/mech/bay/opening", "/sim/mech/light/active", MECH_STATE):
            send(browser, op="subscribe", topic=topic, throttle_rate=100)

        prefix = ("/" + NAMESPACE) if NAMESPACE else ""
        assert f"{prefix}/puppypi_sim_adapter" in run_command(terminal, "nodes", "ros2 node list")
        topics = run_command(terminal, "topics", "ros2 topic list -t")
        assert f"{native('/sim/humidity')} [sensor_msgs/msg/RelativeHumidity]" in topics, topics
        assert "/clock [rosgraph_msgs/msg/Clock]" in topics.splitlines()
        assert "relative_humidity: 0.5" in run_command(terminal, "default", f"ros2 topic echo --once {native('/sim/humidity')}")
        run_command(terminal, "humidity", f"ros2 topic pub --once {native('/sim/environment/set_humidity')} std_msgs/msg/Float64 '{{data: 0.65}}'")
        observed(browser, "/sim/humidity", lambda msg: msg["relative_humidity"] == 0.65)
        virtual_call(browser, "/sim/fixtures", {"temperature": 30})
        send(browser, op="call_service", service="/sim/fixtures", args={"temperature": 26, "humidity": 2}, id="invalid")
        assert not wait(browser, lambda packet: packet.get("id") == "invalid")["result"]
        assert "temperature: 30.0" in run_command(terminal, "temperature", f"ros2 topic echo --once {native('/sim/temperature')}")
        run_command(terminal, "lamp", f"ros2 topic pub --once {native('/sim/torch')} std_msgs/msg/Bool '{{data: true}}'")
        observed(browser, "/sim/led/color", lambda msg: msg == {"r": 1, "g": 1, "b": 1, "a": 1})

        run_command(terminal, "rgb", f"ros2 topic pub --once {native('/sim/led/set_color')} std_msgs/msg/ColorRGBA "
                    "'{r: 1.0, g: 0.4, b: 0.0, a: 1.0}'")
        observed(browser, "/sim/led/color", lambda msg: msg == {"r": 1, "g": 0.4, "b": 0, "a": 1})
        columns = [0, 1, 128, 255] + [0] * 12
        matrix = f"ros2 topic pub --once {native('/sim/matrix/set_columns')} std_msgs/msg/UInt8MultiArray"
        run_command(terminal, "matrix", f"{matrix} '{{data: {columns}}}'")
        observed(browser, "/sim/matrix/columns", lambda msg: msg["data"] == columns)
        readback = run_command(terminal, "matrix-read", f"ros2 topic echo --once {native('/sim/matrix/columns')}")
        assert "- 128" in readback and "- 255" in readback, readback
        run_command(terminal, "beep", f"ros2 topic pub --once {native('/sim/buzzer/beep')} std_msgs/msg/UInt16 '{{data: 880}}'")
        observed(browser, "/sim/buzzer/frequency", lambda msg: msg["data"] == 880)
        observed(browser, "/sim/buzzer/frequency", lambda msg: msg["data"] == 0)
        effects = next(section["operations"] for section in mech["sections"] if section["id"] == "effects")
        open_bay = next(operation["argv"] for operation in effects if operation["label"] == "打开舱门")
        assert native("/sim/mech/bay/set_open") in open_bay, open_bay
        assert "success=True" in run_command(terminal, "bay-open", shlex.join(open_bay))
        observed(browser, "/sim/mech/bay/opening", lambda msg: msg["data"] == 1.0)
        observed(browser, "/sim/puppy", lambda msg: msg["mech"]["bay_opening"] == 1.0)
        opening = run_command(terminal, "bay-read", f"ros2 topic echo --once {native('/sim/mech/bay/opening')}")
        assert "data: 1.0" in opening, opening
        close_bay = f"ros2 service call {native('/sim/mech/bay/set_open')} std_srvs/srv/SetBool"
        assert "success=True" in run_command(terminal, "bay-close", f"{close_bay} '{{data: false}}'")
        observed(browser, "/sim/mech/bay/opening", lambda msg: msg["data"] == 0.0)
        pulse = next(operation["argv"] for operation in effects if operation["label"] == "触发镭射灯效")
        run_command(terminal, "light-effect", shlex.join(pulse))
        observed(browser, "/sim/mech/light/active", lambda msg: msg["data"])
        observed(browser, "/sim/puppy", lambda msg: msg["mech"]["light_active"])
        observed(browser, "/sim/mech/light/active", lambda msg: not msg["data"])
        check_packs(terminal, browser, mech)
        check_tornado(terminal, browser, mech)
        check_maintenance_and_recon(terminal, browser, mech)
        wakeup = f"ros2 service call {native('/vocal_detect/enable_wakeup')} std_srvs/srv/SetBool"
        assert "success=True" in run_command(terminal, "wakeup", f"{wakeup} '{{data: true}}'")
        run_command(terminal, "voice", f"ros2 topic pub --once {native('/sim/voice')} std_msgs/msg/String '{{data: temperature}}'")
        observed(browser, "/sim/speech", lambda msg: "30.0" in msg["data"])
        assert "30.0" in run_command(terminal, "speech", f"ros2 topic echo --once {native('/sim/speech')}")
        asr = f"ros2 topic pub --once {native('/sim/speech/asr_result')} std_msgs/msg/String"
        run_command(terminal, "asr", f"{asr} '{{data: 温度}}'")
        observed(browser, "/sim/speech/heard", lambda msg: msg["data"] == "温度")
        # A new direct speech command must reach synthesizers as an event.
        say = f"ros2 topic pub --once {native('/sim/speech/say')} std_msgs/msg/String"
        run_command(terminal, "say", f"{say} '{{data: model-adapter-check}}'")
        observed(browser, "/sim/speech/tts_request", lambda msg: msg["data"] == "model-adapter-check")

        file_action = os.environ.get("PUPPYPI_LEARNING_TEST_ACTION")
        expected_action = file_action or "foot_reach"
        list_actions = f"ros2 service call {native('/sim/actions/list')} std_srvs/srv/Trigger '{{}}'"
        assert expected_action in run_command(terminal, "list-actions", list_actions)
        start_action = f"ros2 topic pub --once {native('/sim/actions/run')} std_msgs/msg/String"
        run_command(terminal, "run-action", f"{start_action} '{{data: {expected_action}}}'")
        observed(browser, "/sim/actions/state", lambda msg: msg["data"] == f"running: {expected_action}")
        observed(browser, "/joint_states", lambda msg: abs(msg["position"][0]) > 0.1)
        observed(browser, "/sim/actions/state", lambda msg: msg["data"] == f"completed: {expected_action}")
        cancel_action = f"ros2 service call {native('/sim/actions/cancel')} std_srvs/srv/Trigger '{{}}'"
        if file_action:
            run_command(terminal, "restart-action", f"{start_action} '{{data: {file_action}}}'")
            observed(browser, "/sim/actions/state", lambda msg: msg["data"] == f"running: {file_action}")
        assert "success=True" in run_command(terminal, "cancel-action", cancel_action)
        if file_action:
            observed(browser, "/sim/actions/state", lambda msg: msg["data"] == f"cancelled: {file_action}")
            observed(browser, "/joint_states", lambda msg: abs(msg["position"][0]) < 0.01)

        initial = observed(browser, "/sim/state", lambda msg: msg["layout"] == "warehouse")["truth"]
        run_command(terminal, "move", f"ros2 topic pub --once {native('/cmd_vel')} geometry_msgs/msg/Twist '{{linear: {{x: 0.25}}}}'")
        observed(browser, "/sim/state", lambda msg: hypot(msg["truth"]["x"]-initial["x"], msg["truth"]["y"]-initial["y"]) > 0.025)

        patrol = f"ros2 service call {native('/sim/patrol/enable')} std_srvs/srv/SetBool"
        premature = run_command(terminal, "premature", f"{patrol} '{{data: true}}'")
        assert "success=False" in premature, premature
        loaded = run_command(terminal, "training", f"ros2 service call {native('/sim/training/load')} std_srvs/srv/Trigger '{{}}'")
        assert "success=True" in loaded, loaded
        start = observed(browser, "/sim/state", lambda msg: msg["layout"] == "training")["truth"]
        started = run_command(terminal, "patrol", f"{patrol} '{{data: true}}'")
        assert "success=True" in started, started
        observed(browser, "/sim/state", lambda msg: hypot(msg["truth"]["x"]-start["x"], msg["truth"]["y"]-start["y"]) > 0.08)
        run_command(terminal, "stop", f"{patrol} '{{data: false}}'")
        observed(browser, "/sim/puppy", lambda msg: msg["skill"] == "idle")
        observed(browser, "/sim/state", lambda msg: not any(msg["velocity"].values()))
        reloaded = run_command(terminal, "reload", f"ros2 service call {native('/sim/training/load')} std_srvs/srv/Trigger '{{}}'")
        assert "success=True" in reloaded, reloaded
        observed(browser, "/sim/state", lambda msg: msg["truth"] == start)
        assert "relative_humidity: 0.5" in run_command(terminal, "reset-humidity", f"ros2 topic echo --once {native('/sim/humidity')}")
        range_scene = next(entry for entry in catalog["scenes"] if entry["id"] == "range")
        scan_command = next(item["argv"] for item in range_scene["operations"] if item["label"] == "读取扫描")
        assert scan_command == ["ros2", "topic", "echo", "--once", native("/scan")], scan_command
        scan = run_command(terminal, "scan", shlex.join(scan_command))
        frame = f"{prefix.lstrip('/')}/laser" if prefix else "laser"
        assert "angle_min:" in scan and f"frame_id: {frame}" in scan, scan
        assert "distortion_model:" in run_command(terminal, "camera", f"ros2 topic echo --once {native('/camera_info')}")
        vision = f"ros2 service call {native('/sim/vision/enable_color_detection')} std_srvs/srv/SetBool"
        run_command(terminal, "vision", f"{vision} '{{data: true}}'")
        observed(browser, "/sim/puppy", lambda msg: msg["skill"] == "color_detect")
        send(browser, op="subscribe", topic="/image_raw/compressed")
        observed(browser, "/image_raw/compressed", lambda msg: msg["data"].startswith("iVBOR"))
        send(browser, op="unsubscribe", topic="/image_raw/compressed")
        run_command(terminal, "vision-stop", f"{vision} '{{data: false}}'")
        if os.getenv("PUPPYPI_LEARNING_TEST_DETECTOR") == "1":
            detection = observed(browser, "/sim/vision/external_result",
                                 lambda msg: msg["data"] and json.loads(msg["data"])["detections"])
            report = json.loads(detection["data"])
            assert report["model"] == "rgb_threshold" and report["detections"][0]["label"] == "red_region", report
            read_detection = run_command(terminal, "model-result",
                                         f"ros2 topic echo --once {native('/sim/vision/external_result')}")
            assert "rgb_threshold" in read_detection, read_detection
        gesture = f"ros2 service call {native('/sim/vision/enable_gesture')} std_srvs/srv/SetBool"
        assert "success=True" in run_command(terminal, "gesture-enable", f"{gesture} '{{data: true}}'")
        run_command(terminal, "gesture", f"ros2 topic pub --once {native('/sim/gesture')} std_msgs/msg/String '{{data: wave}}'")
        observed(browser, "/sim/gesture/recognized", lambda msg: msg["data"] == "wave")
        observed(browser, "/sim/actions/state", lambda msg: msg["data"] == "completed: wave")
        run_command(terminal, "gesture-disable", f"{gesture} '{{data: false}}'")

        send(terminal, op="execute", id="echo", command=f"ros2 topic echo {native('/sim/humidity')}")
        wait(terminal, lambda packet: packet["id"] == "echo" and packet["op"] == "output")
        send(terminal, op="interrupt", id="echo")
        assert wait(terminal, lambda packet: packet["id"] == "echo" and packet["op"] == "exit")["reason"] == "interrupted"
        send(terminal, op="execute", id="incomplete", command="ros2 topic pub --once")
        assert wait(terminal, lambda packet: packet["id"] == "incomplete")["op"] == "error"
        with connect_web("/learn") as other:
            send(other, op="execute", id="orphan", command=f"ros2 topic echo {native('/sim/humidity')}")
            wait(other, lambda packet: packet["id"] == "orphan" and packet["op"] == "output")
        for attempt in range(4):
            info = run_command(terminal, f"subscriber-{attempt}", f"ros2 topic info {native('/sim/humidity')}")
            if "Subscription count: 0" in info:
                break
        else:
            raise AssertionError(info)
        print("Passed catalog, Vite, native ROS 2 discovery, environment, accessories, Super thermal recovery, "
              "Fold cancellation and retry, Tornado joint control and TF, Armored recovery, stereo and RVF, voice, actions, patrol, sensors, "
              "and terminal lifecycle.")


if __name__ == "__main__":
    main()
