import asyncio
from base64 import b64decode
import json
from math import atan2, hypot
import socket
from time import monotonic
from time import time_ns
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from sim.engine import Simulator
from sim.protocol import Bridge
from sim.server import ClientOutbox, handle_client


class VirtualRosTests(unittest.TestCase):
    def setUp(self):
        self.sim = Simulator()
        self.bridge = Bridge(self.sim)
        self.events = []
        self.peer = self.bridge.attach(lambda raw: self.events.append(json.loads(raw)))

    def send(self, peer=None, **packet):
        self.bridge.receive(peer or self.peer, json.dumps(packet))

    def tick(self, n=5):
        for _ in range(n):
            self.bridge.tick(self.sim.ticks * 20_000_000)

    def subscribe(self, *topics):
        for topic in topics:
            self.send(op="subscribe", topic=topic)

    def test_clients_exchange_custom_topics_and_services(self):
        responses = []
        server = self.bridge.attach(lambda raw: responses.append(json.loads(raw)))
        self.send(server, op="advertise", topic="/experiment/value", type="std_msgs/String")
        self.subscribe("/experiment/value")
        self.send(server, op="publish", topic="/experiment/value", msg={"data": "sample"})
        self.assertEqual(self.events[-1]["msg"], {"data": "sample"})
        self.send(server, op="advertise_service", service="/experiment/compute", type="example_interfaces/srv/AddTwoInts")
        self.send(op="call_service", service="/experiment/compute", args={"a": 2, "b": 5}, id="from_client")
        request = responses[-1]
        self.assertEqual(request["args"], {"a": 2, "b": 5})
        self.send(server, op="service_response", service=request["service"], id=request["id"], values={"sum": 7})
        self.assertEqual(self.events[-1]["id"], "from_client")
        self.assertEqual(self.events[-1]["values"], {"sum": 7})
        self.bridge.detach(server)
        self.send(op="call_service", service="/rosapi/services")
        self.assertNotIn("/experiment/compute", self.events[-1]["values"]["services"])

    def test_parameters_and_external_action_echo(self):
        self.send(op="call_service", service="/rosapi/set_param", args={"name": "/gain", "value": "2.4"})
        self.send(op="call_service", service="/rosapi/get_param", args={"name": "/gain"})
        self.assertEqual(self.events[-1]["values"]["value"], "2.4")
        responses = []
        server = self.bridge.attach(lambda raw: responses.append(json.loads(raw)))
        self.send(server, op="advertise_action", action="/experiment/action", type="my_msgs/action/Trial")
        self.send(op="send_action_goal", action="/experiment/action", id="goal", feedback=True, args={"target": 3})
        request = responses[-1]
        self.send(server, op="action_feedback", action=request["action"], id=request["id"], values={"progress": 0.4})
        self.assertEqual(self.events[-1]["id"], "goal")
        self.send(op="cancel_action_goal", action=request["action"], id="goal")
        self.assertEqual(responses[-1]["op"], "cancel_action_goal")
        self.assertEqual(self.events[-1]["status"], 5)

    def test_action_id_validation_and_provider_timeout(self):
        responses = []
        provider = self.bridge.attach(lambda raw: responses.append(json.loads(raw)))
        self.send(provider, op="advertise_action", action="/experiment/slow", type="my_msgs/action/Trial")
        self.send(op="send_action_goal", action="/experiment/slow", id="trial", args={})
        request = responses[-1]
        token = request["id"]

        self.send(op="send_action_goal", action="/experiment/slow", id="trial", args={})
        self.assertEqual(self.events[-1]["level"], "error")
        self.send(provider, op="action_result", action="/experiment/slow", id=token, status=42, values={})
        self.assertEqual(responses[-1]["level"], "error")
        self.assertIn(token, self.bridge.action_calls)

        self.bridge.action_calls[token].deadline = monotonic() - 1
        self.bridge.action_updates(0)
        self.assertEqual(responses[-1]["op"], "cancel_action_goal")
        self.assertEqual(self.events[-1]["status"], 6)
        self.assertNotIn(token, self.bridge.action_calls)

    def test_forwarded_service_times_out_and_provider_disconnects(self):
        responses = []
        provider = self.bridge.attach(lambda raw: responses.append(json.loads(raw)))
        self.send(provider, op="advertise_service", service="/experiment/wait", type="example_interfaces/srv/Trigger")
        self.send(op="call_service", service="/experiment/wait", id="timeout")
        token = responses[-1]["id"]
        self.bridge.calls[token].deadline = monotonic() - 1
        self.bridge.tick()
        self.assertEqual(self.events[-1]["id"], "timeout")
        self.assertFalse(self.events[-1]["result"])
        self.assertIn("timed out", self.events[-1]["values"]["message"])

        self.send(op="call_service", service="/experiment/wait", id="disconnect")
        self.bridge.detach(provider)
        self.assertEqual(self.events[-1]["id"], "disconnect")
        self.assertFalse(self.events[-1]["result"])
        self.assertIn("disconnected", self.events[-1]["values"]["message"])

    def test_manual_velocity_preempts_navigation_goal(self):
        self.send(op="send_action_goal", action="/navigate_to_pose", id="nav",
                  args={"pose": {"position": {"x": 0.0, "y": -1.0}}})
        self.assertIsNotNone(self.bridge.puppy.nav)
        self.send(op="publish", topic="/cmd_vel", msg={"linear": {"x": 0.4}})
        result = next(item for item in self.events if item.get("op") == "action_result")
        self.assertEqual(result["status"], 5)
        self.assertIsNone(self.bridge.puppy.nav)
        self.assertEqual(self.sim.owner, self.peer)
        self.assertTrue(self.sim.state()["active"])

    def test_vendor_pose_gait_and_waiting_action(self):
        self.subscribe("/joint_states", "/sim/puppy")
        self.send(op="publish", topic="/puppy_control/velocity", msg={"x": 12.0, "y": 0.0, "yaw_rate": 30})
        self.assertAlmostEqual(self.sim.command.x, 0.12)
        self.assertAlmostEqual(self.sim.command.yaw, 0.5235988, places=6)
        self.send(op="publish", topic="/puppy_control/gait", msg={"mode": "march", "z_clearance": 4.0})
        self.tick(10)
        joints = next(item["msg"] for item in self.events if item.get("topic") == "/joint_states")
        self.assertEqual(len(joints["name"]), 12)
        self.assertTrue(any(joints["position"][:8]))
        self.send(op="call_service", service="/puppy_control/runActionGroup", id="sit", args={"name": "sit.d6a", "wait": True})
        self.assertFalse(any(item.get("id") == "sit" for item in self.events))
        self.tick(70)
        self.assertTrue(next(item for item in self.events if item.get("id") == "sit")["result"])

    def test_navigation_goal_reaches_destination_and_can_be_cancelled(self):
        self.send(op="send_action_goal", action="/navigate_to_pose", id="drive", feedback=True,
                  args={"pose": {"position": {"x": 0.0, "y": -1.0}}})
        self.tick(580)
        result = next(item for item in self.events if item["op"] == "action_result")
        self.assertEqual(result["status"], 4)
        self.assertLess(hypot(self.sim.truth.x, self.sim.truth.y + 1.0), 0.12)
        self.assertTrue(any(item["op"] == "action_feedback" for item in self.events))
        self.send(op="send_action_goal", action="/navigate_to_pose", id="cancel", args={"pose": {"position": {"x": 2.9, "y": -2}}})
        self.tick(10)
        self.send(op="cancel_action_goal", action="/navigate_to_pose", id="cancel")
        self.assertEqual(self.events[-1]["status"], 5)
        self.assertIsNone(self.bridge.puppy.nav)

    def test_camera_produces_raw_bytes_calibration_and_png(self):
        self.bridge.service("/sim/configure", {"layout": "training"})
        self.subscribe("/image_raw", "/image_raw/compressed", "/camera_info", "/sim/vision")
        self.tick()
        by_topic = {item["topic"]: item["msg"] for item in self.events if "topic" in item}
        image = by_topic["/image_raw"]
        rgb = b64decode(image["data"])
        self.assertEqual(len(rgb), image["height"] * image["step"])
        self.assertEqual(by_topic["/camera_info"]["width"], image["width"])
        self.assertEqual(image["header"], by_topic["/camera_info"]["header"])
        self.assertTrue(b64decode(by_topic["/image_raw/compressed"]["data"]).startswith(b"\x89PNG\r\n\x1a\n"))
        self.assertTrue(any(item["kind"] == "block" for item in by_topic["/sim/vision"]["objects"]))

    def test_mapper_takeover_and_fixture_interaction(self):
        self.subscribe("/tf", "/map", "/touch", "/sim/puppy")
        self.tick()
        self.assertTrue(any(item.get("topic") == "/map" and item["msg"]["header"]["frame_id"] == "map" for item in self.events))
        provider = self.bridge.attach(lambda _: None)
        self.send(provider, op="publish", topic="/map", msg={"external": True})
        self.tick(20)
        self.assertEqual(json.loads(self.bridge.latest["/map"])["msg"], {"external": True})
        self.bridge.detach(provider)
        self.tick(20)
        self.assertIn("info", json.loads(self.bridge.latest["/map"])["msg"])
        x, y = self.sim.truth.x, self.sim.truth.y
        self.bridge.service("/sim/fixtures", {"id": "block", "x": x + 0.6, "y": y})
        self.bridge.service("/sim/arm", {"grip": True})
        self.assertEqual(self.bridge.puppy.holding, "block")
        self.bridge.service("/sim/arm", {"grip": False})
        self.assertIsNone(self.bridge.puppy.holding)
        self.bridge.service("/sim/fixtures", {"touch": True})
        self.tick()
        self.assertTrue([item for item in self.events if item.get("topic") == "/touch"][-1]["msg"]["data"])

    def test_vision_fixture_mask_and_color_thresholds(self):
        self.bridge.service("/sim/configure", {"layout": "training"})
        self.bridge.service("/sim/fixtures", {"id": "person", "kind": "person", "x": 0.1, "y": -1.0, "size": 0.42})
        self.subscribe("/sim/vision", "/sim/vision/mask")
        self.tick()
        frame = next(item["msg"] for item in self.events if item.get("topic") == "/sim/vision/mask")
        self.assertIn(255, b64decode(frame["data"]))
        self.assertEqual(len(b64decode(frame["data"])), frame["height"] * frame["width"])
        self.assertTrue(any(item["kind"] == "block" and item["color"] == "red" for item in self.bridge.puppy.detect()))
        self.bridge.service("/sim/color_threshold", {"color": "red", "min": [0, 0, 0], "max": [1, 1, 1]})
        self.assertFalse(any(item["color"] == "red" for item in self.bridge.puppy.detect()))

    def test_model_reports_preserve_last_valid_result_and_reset(self):
        self.subscribe("/sim/vision/external_result")
        report = {"model": "example", "stamp": {"sec": 0, "nanosec": 20_000_000},
                  "detections": [{"label": "red", "score": 0.8, "bbox": [0.1, 0.2, 0.3, 0.4]}]}
        self.send(op="publish", topic="/sim/vision/model_result", msg={"data": json.dumps(report)})
        self.assertEqual(json.loads(self.events[-1]["msg"]["data"]), report)
        self.send(op="publish", topic="/sim/vision/model_result", msg={"data": '{"detections":[null]}'})
        self.assertEqual(self.events[-1]["level"], "error")
        self.assertEqual(json.loads(self.bridge.puppy.external_detection_report), report)
        self.bridge.service("/sim/reset", {})
        self.assertEqual(self.bridge.puppy.external_detection_report, "")

    def test_mech_accessories_follow_simulation_time_and_reset(self):
        self.subscribe("/sim/mech/bay/opening", "/sim/mech/light/active", "/sim/puppy")

        def latest(topic):
            return next(item["msg"] for item in reversed(self.events) if item.get("topic") == topic)

        self.bridge.service("/sim/mech/bay/set_open", {"data": True})
        self.tick(15)
        self.assertEqual(latest("/sim/mech/bay/opening")["data"], 0.5)
        self.assertEqual(latest("/sim/puppy")["mech"]["bay_opening"], 0.5)
        self.send(op="publish", topic="/sim/mech/light/pulse", msg={"data": True})
        self.tick(5)
        self.assertTrue(latest("/sim/mech/light/active")["data"])
        self.assertTrue(latest("/sim/puppy")["mech"]["light_active"])
        self.bridge.service("/sim/pause", {})
        tick = self.sim.ticks
        self.tick(60)
        self.assertEqual(self.sim.ticks, tick)
        self.assertTrue(latest("/sim/mech/light/active")["data"])
        self.bridge.service("/sim/resume", {})
        self.tick(55)
        self.assertEqual(latest("/sim/mech/bay/opening")["data"], 1)
        self.assertFalse(latest("/sim/mech/light/active")["data"])

        self.send(op="publish", topic="/sim/mech/light/pulse", msg={"data": True})
        self.bridge.service("/sim/reset", {})
        self.tick(5)
        self.assertEqual(latest("/sim/puppy")["mech"]["bay_opening"], 0)
        self.assertFalse(latest("/sim/puppy")["mech"]["light_active"])

    def test_super_pack_thermal_protection_requires_cooldown_and_off(self):
        service = self.bridge.service
        mount = "/sim/mech/super/set_mounted"
        power = "/sim/mech/super/set_power"
        reset = "/sim/mech/super/reset_fault"
        def super_state():
            return json.loads(self.bridge.latest["/sim/mech/state"])["msg"]["super"]
        with self.assertRaisesRegex(ValueError, "mount Super"):
            service(power, {"power": 40})
        service(mount, {"data": True})
        with self.assertRaises(ValueError):
            service(power, {"power": 101})
        service(power, {"power": 100})
        self.tick(200)
        self.assertEqual(super_state()["state"], "overheated")
        self.assertEqual(super_state()["power"], 100)
        with self.assertRaisesRegex(ValueError, "45 °C"):
            service(reset, {})
        with self.assertRaises(ValueError):
            service(mount, {"data": False})
        service(power, {"power": 0})
        self.tick(300)
        self.assertLess(super_state()["temperature"], 45)
        self.assertLess(super_state()["rpm"], 100)
        self.assertEqual(super_state()["state"], "overheated")
        service(reset, {})
        service(power, {"power": 40})
        self.tick(25)
        self.assertGreater(super_state()["rpm"], 100)
        self.assertEqual(super_state()["state"], "running")
        service("/sim/pause", {})
        service("/sim/reset", {})
        self.assertEqual(super_state(), {"state": "unmounted", "mounted": False, "power": 0, "rpm": 0, "temperature": 25})

    def test_fold_cancels_while_paused_and_completes_on_retry(self):
        service = self.bridge.service
        mount = "/sim/mech/fold/set_mounted"
        start = "/sim/mech/fold/start"
        cancel = "/sim/mech/fold/cancel"
        def fold():
            return json.loads(self.bridge.latest["/sim/mech/state"])["msg"]["fold"]
        with self.assertRaisesRegex(ValueError, "mount Fold"):
            service(start, {"goal": "first", "charge_seconds": 2.0})
        service(mount, {"data": True})
        service(start, {"goal": "first", "charge_seconds": 2.0})
        self.assertEqual(fold()["phase"], "checking")
        with self.assertRaisesRegex(ValueError, "active goal"):
            service(start, {"goal": "second", "charge_seconds": 2.0})
        self.tick(50)
        self.assertEqual((fold()["phase"], fold()["progress"]), ("charging", 0.25))
        service("/sim/pause", {})
        self.tick(100)
        self.assertEqual(fold()["progress"], 0.25)
        with self.assertRaises(ValueError):
            service(cancel, {"goal": "different"})
        service(cancel, {"goal": "first"})
        self.assertEqual((fold()["phase"], fold()["progress"], fold()["outcome"]), ("standby", 0, "canceled"))
        service(start, {"goal": "second", "charge_seconds": 2.0})
        service("/sim/resume", {})
        self.tick(125)
        self.assertEqual((fold()["phase"], fold()["progress"], fold()["outcome"]), ("complete", 1, "succeeded"))
        service(mount, {"data": False})
        self.assertEqual(fold()["outcome"], "succeeded")

    def test_throttled_fold_cancel_is_delivered_while_paused(self):
        topic = "/sim/mech/state"
        service = self.bridge.service
        service("/sim/mech/fold/set_mounted", {"data": True})
        service("/sim/mech/fold/start", {"goal": "first", "charge_seconds": 2.0})
        self.tick(50)
        paused_tick = self.sim.ticks
        service("/sim/pause", {})

        def phases():
            return [event["msg"]["fold"]["phase"] for event in self.events if event.get("topic") == topic]

        with patch("sim.protocol.monotonic", return_value=10.0) as clock:
            self.send(op="subscribe", topic=topic, throttle_rate=100)
            self.assertEqual(phases(), ["charging"])
            clock.return_value = 10.01
            service("/sim/mech/fold/cancel", {"goal": "first"})
            clock.return_value = 10.08
            self.tick()
            self.assertEqual(phases(), ["charging"])
            clock.return_value = 10.11
            self.tick()
            self.assertEqual(phases(), ["charging", "standby"])
            clock.return_value = 11.0
            self.tick()
            self.assertEqual(phases(), ["charging", "standby"])
        self.assertEqual(self.sim.ticks, paused_tick)

    def test_tornado_joint_targets_drive_feedback_and_tf(self):
        service = self.bridge.service
        mount = "/sim/mech/tornado/set_mounted"
        angles = "/sim/mech/tornado/set_angles"
        sync = "/sim/mech/tornado/set_synchronized"
        joints = "/sim/mech/tornado/joint_states"
        self.subscribe(joints, "/tf")

        def latest(topic):
            return next(packet["msg"] for packet in reversed(self.events) if packet.get("topic") == topic)

        with self.assertRaisesRegex(ValueError, "mount Tornado"):
            service(angles, {"left": 0.5, "right": -0.35})
        service("/sim/mech/super/set_mounted", {"data": True})
        with self.assertRaisesRegex(ValueError, "same mount"):
            service(mount, {"data": True})
        service("/sim/mech/super/set_mounted", {"data": False})
        service(mount, {"data": True})
        service(angles, {"left": 0.5, "right": -0.35})
        self.tick(5)
        self.assertEqual(latest(joints)["position"], [0.08, -0.08])
        service("/sim/pause", {})
        self.tick(50)
        self.assertEqual(latest(joints)["position"], [0.08, -0.08])
        service("/sim/resume", {})
        self.tick(50)

        measured = latest(joints)
        self.assertEqual(measured["name"], ["tornado_left_pitch", "tornado_right_pitch"])
        self.assertEqual(measured["position"], [0.5, -0.35])
        transforms = [frame for frame in latest("/tf")["transforms"] if frame["header"]["frame_id"] == "mech_fighter"]
        self.assertEqual([item["child_frame_id"] for item in transforms], ["tornado_left_nacelle", "tornado_right_nacelle"])
        for frame, sign, angle in zip(transforms, (1, -1), measured["position"]):
            self.assertEqual(frame["header"], measured["header"])
            self.assertEqual(frame["transform"]["translation"], {"x": -0.12, "y": sign * 0.43, "z": 0.06})
            rotation = frame["transform"]["rotation"]
            self.assertAlmostEqual(2 * atan2(rotation["y"], rotation["w"]), angle)

        service(sync, {"data": True})
        with self.assertRaisesRegex(ValueError, "same angle"):
            service(angles, {"left": 0.2, "right": 0.3})
        with self.assertRaisesRegex(ValueError, "between"):
            service(angles, {"left": 1.0, "right": 1.0})
        self.tick(55)
        self.assertEqual(latest(joints)["position"], [0.5, 0.5])
        with self.assertRaisesRegex(ValueError, "return both"):
            service(mount, {"data": False})
        service(angles, {"left": 0.0, "right": 0.0})
        self.tick(35)
        service(mount, {"data": False})
        self.tick(5)
        self.assertEqual(latest(joints)["position"], [0.0, 0.0])
        self.assertTrue(all(frame["header"]["frame_id"] != "mech_fighter" for frame in latest("/tf")["transforms"]))

    def test_external_asr_and_non_replayed_tts_request(self):
        self.subscribe("/sim/speech/heard", "/sim/speech/tts_request")
        self.send(op="publish", topic="/sim/speech/asr_result", msg={"data": "温度"})
        self.assertEqual(self.events[-2]["msg"]["data"], "温度")
        self.assertEqual(self.events[-1]["msg"]["data"], "当前温度 23.5 °C")
        self.tick(20)
        requests = [event for event in self.events if event.get("topic") == "/sim/speech/tts_request"]
        self.assertEqual(len(requests), 1)
        late = self.bridge.attach(lambda raw: self.events.append(json.loads(raw)))
        self.send(late, op="subscribe", topic="/sim/speech/tts_request")
        self.bridge.service("/vocal_detect/enable_wakeup", {"data": False})
        self.send(op="publish", topic="/sim/speech/asr_result", msg={"data": "温度"})
        self.assertEqual(sum(event.get("topic") == "/sim/speech/tts_request" for event in self.events), 1)

    def test_kinematics_and_choreography(self):
        pose = self.bridge.service("/sim/kinematics", {"targets": [{"x": 0.0, "z": -0.18}] * 4})
        self.assertEqual(len(pose["positions"]), 8)
        self.bridge.service("/sim/actions", {
            "name": "nod", "duration": 1.0,
            "keyframes": [{"time": 0, "pose": {"pitch": 0.3}}, {"time": 0.5, "pose": {"pitch": -0.3}}],
        })
        self.send(op="send_action_goal", action="/sim/run_action", id="nod", args={"name": "nod"})
        self.tick(15)
        self.assertGreater(self.bridge.puppy.pose["pitch"], 0.2)
        self.tick(25)
        self.assertLess(self.bridge.puppy.pose["pitch"], -0.2)
        self.tick(15)
        self.assertEqual(self.events[-1]["status"], 4)


class WebSocketTransportTests(unittest.IsolatedAsyncioTestCase):
    async def test_slow_subscriber_outbox_overflows_at_fixed_capacity(self):
        outbox = ClientOutbox(maxsize=3)
        self.assertTrue(outbox.send("one"))
        self.assertTrue(outbox.send("two"))
        self.assertTrue(outbox.send("three"))
        self.assertFalse(outbox.send("four"))
        self.assertTrue(outbox.overflow.is_set())
        self.assertEqual(outbox.queue.qsize(), 3)
        self.assertFalse(outbox.send("five"))

    async def test_json_over_real_websocket_frames(self):
        try:
            from websockets.asyncio.client import connect
            from websockets.asyncio.server import Server, ServerConnection
            from websockets.server import ServerProtocol
        except ImportError:
            self.skipTest("requires the project websockets dependency")

        bridge = Bridge(Simulator())
        bridge.emit("/tf_static", bridge.static_transforms(time_ns()))
        server = Server(lambda connection: handle_client(bridge, connection))
        # A connected socket pair exercises HTTP upgrade and frame handling without a listener.
        server.server = SimpleNamespace(is_serving=lambda: True)
        left, right = socket.socketpair()
        loop = asyncio.get_running_loop()
        transport, _ = await loop.create_connection(
            lambda: ServerConnection(ServerProtocol(), server), sock=left
        )
        try:
            async with connect("ws://127.0.0.1/rosbridge", sock=right, open_timeout=2) as client:
                await client.send(json.dumps({"op": "call_service", "service": "/rosapi/action_servers", "id": "discover"}))
                packet = json.loads(await asyncio.wait_for(client.recv(), 2))
                self.assertIn("/navigate_to_pose", packet["values"]["action_servers"])
                await client.send(json.dumps({"op": "subscribe", "topic": "/tf_static"}))
                packet = json.loads(await asyncio.wait_for(client.recv(), 2))
                self.assertIn("camera_optical_frame", [entry["child_frame_id"] for entry in packet["msg"]["transforms"]])
                await client.send(json.dumps({
                    "op": "call_service", "service": "/puppy_control/go_home", "id": "home",
                }))
                packet = json.loads(await asyncio.wait_for(client.recv(), 2))
                self.assertTrue(packet["result"])
        finally:
            transport.close()
            await asyncio.gather(*server.handlers.values(), return_exceptions=True)
