"""Run the same black-box contract against the Python or a future Rust server."""

import json
import os
from time import monotonic
import unittest

URL = os.environ.get("PUPPYPI_BRIDGE_URL")


@unittest.skipUnless(URL, "Set PUPPYPI_BRIDGE_URL to test a running simulator")
# TODO(L1-05): Cover message cadence, frame names, graph operations, slow peers and reconnects.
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
