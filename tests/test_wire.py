"""Run the same black-box contract against the Python or a future Rust server."""

import json
import os
from time import monotonic
import unittest

URL = os.environ.get("PUPPYPI_BRIDGE_URL")


@unittest.skipUnless(URL, "Set PUPPYPI_BRIDGE_URL to test a running simulator")
class WireContract(unittest.TestCase):
    def test_discover_subscribe_drive_timeout(self):
        from websockets.sync.client import connect

        with connect(URL, open_timeout=3) as observer, connect(URL, open_timeout=3) as controller:
            def send(socket, **fields):
                socket.send(json.dumps(fields))

            def wait(predicate):
                deadline = monotonic() + 3
                while monotonic() < deadline:
                    packet = json.loads(observer.recv(timeout=max(0, deadline - monotonic())))
                    if predicate(packet):
                        return packet
                self.fail("Expected message did not arrive")

            send(observer, op="call_service", service="/rosapi/topics", id="discover")
            discovery = wait(lambda packet: packet.get("id") == "discover")
            self.assertIn("/cmd_vel", discovery["values"]["topics"])
            send(observer, op="subscribe", topic="/sim/state")
            initial = wait(lambda packet: packet.get("topic") == "/sim/state")["msg"]
            self.assertEqual(initial["protocol"], 1)
            send(observer, op="subscribe", topic="/tf_static")
            static = wait(lambda packet: packet.get("topic") == "/tf_static")["msg"]
            self.assertIn("laser", [frame["child_frame_id"] for frame in static["transforms"]])
            send(observer, op="subscribe", topic="/scan")
            scan = wait(lambda packet: packet.get("topic") == "/scan")["msg"]
            self.assertEqual(len(scan["ranges"]), 180)
            send(controller, op="publish", topic="/cmd_vel_nav", msg={"angular": {"z": 0.6}})

            def state_is(active):
                return lambda packet: packet.get("topic") == "/sim/state" and packet["msg"]["active"] is active

            moving = wait(state_is(True))["msg"]
            self.assertGreater(moving["velocity"]["yaw"], 0)
            stopped = wait(state_is(False))["msg"]
            self.assertEqual(stopped["velocity"]["yaw"], 0)
            self.assertNotEqual(moving["truth"]["yaw"], stopped["truth"]["yaw"])

    def test_sensor_frame_and_timestamp_contract(self):
        from websockets.sync.client import connect

        topics = ("/scan", "/odom", "/imu/data", "/joint_states", "/tf")
        with connect(URL, open_timeout=3) as observer:
            for topic in topics:
                observer.send(json.dumps({"op": "subscribe", "topic": topic}))
            received = {}
            deadline = monotonic() + 4
            while received.keys() != set(topics) and monotonic() < deadline:
                packet = json.loads(observer.recv(timeout=max(0.01, deadline - monotonic())))
                if packet.get("topic") in topics:
                    received[packet["topic"]] = packet["msg"]

            self.assertEqual(received.keys(), set(topics))
            self.assertEqual(received["/scan"]["header"]["frame_id"], "laser")
            self.assertEqual(received["/imu/data"]["header"]["frame_id"], "imu_link")
            self.assertEqual(received["/odom"]["header"]["frame_id"], "odom")
            self.assertEqual(received["/joint_states"]["header"]["frame_id"], "base_link")
            stamps = {received[topic]["header"]["stamp"]["nanosec"] for topic in topics[:-1]}
            self.assertEqual(len(stamps), 1)
            edges = {(item["header"]["frame_id"], item["child_frame_id"])
                     for item in received["/tf"]["transforms"]}
            self.assertEqual(edges, {("map", "odom"), ("odom", "base_link")})

            observer.send(json.dumps({
                "op": "call_service", "service": "/rosapi/subscribers",
                "args": {"topic": "/scan"}, "id": "scan-subscribers",
            }))
            deadline = monotonic() + 3
            while monotonic() < deadline:
                packet = json.loads(observer.recv(timeout=max(0.01, deadline - monotonic())))
                if packet.get("id") == "scan-subscribers":
                    self.assertTrue(packet["values"]["subscribers"])
                    return
            self.fail("ROS graph subscriber discovery timed out")

    def test_large_custom_message_and_client_reconnect(self):
        from websockets.sync.client import connect
        from websockets.exceptions import ConnectionClosedError

        payload = "x" * (1024 * 1024)
        with connect(URL, open_timeout=3, max_size=4 * 1024 * 1024) as observer, connect(URL, open_timeout=3) as publisher:
            observer.send(json.dumps({"op": "subscribe", "topic": "/experiment/large", "type": "std_msgs/msg/String"}))
            observer.send(json.dumps({
                "op": "call_service", "service": "/rosapi/subscribers",
                "args": {"topic": "/experiment/large"}, "id": "ready",
            }))
            discovery = json.loads(observer.recv(timeout=3))
            self.assertEqual(discovery.get("id"), "ready")
            self.assertTrue(discovery["values"]["subscribers"])
            publisher.send(json.dumps({
                "op": "advertise", "topic": "/experiment/large", "type": "std_msgs/msg/String",
            }))
            publisher.send(json.dumps({
                "op": "publish", "topic": "/experiment/large", "msg": {"data": payload},
            }))
            packet = json.loads(observer.recv(timeout=5))
            self.assertEqual(len(packet["msg"]["data"]), len(payload))

        for _ in range(2):
            with connect(URL, open_timeout=3) as client:
                client.send(json.dumps({"op": "call_service", "service": "/rosapi/nodes", "id": "reconnect"}))
                packet = json.loads(client.recv(timeout=3))
                self.assertIn("/virtual_puppypi", packet["values"]["nodes"])

        with connect(URL, open_timeout=3, max_size=8 * 1024 * 1024) as oversized:
            oversized.send(json.dumps({
                "op": "publish", "topic": "/experiment/oversized",
                "type": "std_msgs/msg/String", "msg": {"data": "x" * (5 * 1024 * 1024)},
            }))
            with self.assertRaises(ConnectionClosedError):
                oversized.recv(timeout=5)
