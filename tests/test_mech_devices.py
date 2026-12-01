import json
from math import atan2
import unittest

from sim.engine import Simulator
from sim.mech import MECH, MECH_STATE
from sim.mech_devices import ARMOR_DIAGNOSTICS, RVF_SCAN
from sim.protocol import Bridge


class MechDeviceTests(unittest.TestCase):
    def setUp(self):
        self.bridge = Bridge(Simulator())
        self.events = []
        self.peer = self.bridge.attach(lambda raw: self.events.append(json.loads(raw)))
        self.send(op="subscribe", topic=MECH_STATE)

    def send(self, **packet):
        self.bridge.receive(self.peer, json.dumps(packet))

    def call(self, path, *, success=True, **arguments):
        name = path if path.startswith("/") else f"{MECH}/{path}"
        self.send(op="call_service", service=name, args=arguments, id=name)
        response = self.events[-1]
        self.assertEqual(response.get("id"), name, response)
        self.assertIs(response["result"], success, response)

    def tick(self, count):
        for _ in range(count):
            self.bridge.tick()

    def samples(self, topic):
        return [event["msg"] for event in self.events if event.get("topic") == topic]

    def state(self, device):
        return self.samples(MECH_STATE)[-1][device]

    def test_form_changes_are_shared_without_resetting_the_pack(self):
        self.send(op="subscribe", topic=f"{MECH}/form")
        self.call("tornado/set_mounted", data=True)
        self.call("tornado/set_angles", left=0.3, right=-0.2)
        self.tick(50)
        for form in ("GERWALK", "BATTROID", "FIGHTER"):
            self.call(f"form/set_{form.lower()}")
            self.assertEqual(self.state("form"), form)
            self.assertEqual(self.samples(f"{MECH}/form")[-1]["data"], form)
            self.assertEqual(self.state("tornado")["position"], [0.3, -0.2])
        self.call("form/set_battroid")
        self.call("/sim/reset")
        self.assertEqual(self.state("form"), "FIGHTER")

    def test_display_clips_share_a_playhead_across_observers_pause_step_and_reset(self):
        self.call("display/play_armored_salvo", success=False)
        self.call("display/play_super_salvo", success=False)
        self.call("super/set_mounted", data=True)
        self.call("display/play_super_salvo")
        self.tick(45)
        display = self.state("display")
        self.assertEqual(display, {"clip": "super_salvo", "progress": 0.3})
        self.call("/sim/pause")
        self.tick(50)
        observer = []
        peer = self.bridge.attach(lambda raw: observer.append(json.loads(raw)))
        self.bridge.receive(peer, json.dumps({"op": "subscribe", "topic": MECH_STATE}))
        self.assertEqual(observer[-1]["msg"]["display"], display)
        self.call("/sim/step")
        self.assertEqual(observer[-1]["msg"]["display"], self.state("display"))
        self.assertGreater(self.state("display")["progress"], 0.3)
        self.call("super/set_mounted", data=False)
        self.assertEqual(self.state("display")["clip"], "idle")
        self.call("armored/set_mounted", data=True)
        self.call("display/play_armored_salvo")
        self.assertEqual(self.state("display"), {"clip": "armored_salvo", "progress": 0})
        self.call("armored/set_mounted", data=False)
        self.assertEqual(self.state("display")["clip"], "idle")
        self.call("display/play_gunpod_burst")
        self.call("/sim/resume")
        self.tick(160)
        self.assertEqual(self.state("display"), {"clip": "gunpod_burst", "progress": 1.0})
        self.call("display/play_pulse_burst")
        self.assertEqual(self.state("display")["progress"], 0)
        self.call("/sim/reset")
        self.assertEqual(self.state("display"), {"clip": "idle", "progress": 0})

    def test_armored_jam_freezes_only_one_panel_and_requires_retry(self):
        self.send(op="subscribe", topic=ARMOR_DIAGNOSTICS)
        self.call("armored/set_mounted", data=True)
        self.call("armored/set_open", channel="left", enabled=True)
        self.call("armored/set_open", channel="right", enabled=True)
        self.tick(15)
        self.call("armored/set_jammed", channel="left", enabled=True)
        self.call("armored/set_open", channel="left", enabled=False, success=False)
        self.tick(30)
        armor = self.state("armored")
        self.assertEqual(armor["left"], {"opening": 0.5, "state": "jammed"})
        self.assertEqual(armor["right"], {"opening": 1, "state": "open"})
        diagnostic = self.samples(ARMOR_DIAGNOSTICS)[-1]["status"]
        self.assertEqual([(value["message"], value["level"]) for value in diagnostic], [("jammed", 2), ("open", 0)])
        self.call("armored/set_mounted", data=False, success=False)
        self.call("armored/set_jammed", channel="left", enabled=False)
        self.tick(10)
        self.assertEqual(self.state("armored")["left"], {"opening": 0.5, "state": "held"})
        for side in ("left", "right"):
            self.call("armored/set_open", channel=side, enabled=False)
        self.tick(30)
        self.call("armored/set_mounted", data=False)
        self.assertFalse(self.state("armored")["mounted"])

    def test_speakers_mount_and_play_independently(self):
        self.send(op="subscribe", topic=f"{MECH}/speakers/left/level")
        self.call("speakers/test_left", success=False)
        self.call("speakers/set_channel_mounted", channel="left", enabled=True)
        self.call("speakers/test_right", success=False)
        self.call("speakers/set_mounted", data=True)
        self.call("speakers/configure", channel="left", gain=1.1, mute=False, success=False)
        self.call("speakers/configure", channel="left", gain=0.25, mute=False)
        self.call("speakers/test_left")
        self.call("speakers/test_right")
        stereo = self.state("speakers")
        self.assertEqual((stereo["left"]["level"], stereo["left"]["frequency"]), (0.25, 440))
        self.assertEqual((stereo["right"]["level"], stereo["right"]["frequency"]), (0.6, 660))
        self.assertEqual(self.samples(f"{MECH}/speakers/left/level")[-1]["data"], 0.25)
        self.call("speakers/configure", channel="left", gain=0.25, mute=True)
        self.assertEqual(self.state("speakers")["left"]["level"], 0.0)
        self.assertEqual(self.state("speakers")["right"]["level"], 0.6)
        self.call("speakers/set_channel_mounted", channel="left", enabled=False)
        self.assertTrue(self.state("speakers")["right"]["mounted"])
        self.tick(70)
        self.assertEqual(self.state("speakers")["right"]["level"], 0.0)
        self.call("speakers/set_mounted", data=False)
        self.assertFalse(self.state("speakers")["right"]["mounted"])

    def test_rvf_publishes_at_configured_cadence_and_uses_its_tf(self):
        self.send(op="subscribe", topic=RVF_SCAN)
        self.send(op="subscribe", topic="/tf")
        self.call("rvf/set_mounted", data=True)
        self.call("rvf/set_deployed", data=True)
        self.call("rvf/set_scanning", data=True, success=False)
        self.tick(30)
        self.call("rvf/set_period", period_ms=250, success=False)
        self.call("rvf/set_period", period_ms=200)
        self.call("rvf/set_scanning", data=True)
        self.call("rvf/set_deployed", data=False, success=False)
        self.tick(50)
        scans = self.samples(RVF_SCAN)
        self.assertEqual(len(scans), 5)
        self.assertEqual(len(scans[-1]["ranges"]), 61)
        self.assertGreater(len(set(scans[-1]["ranges"])), 15)
        self.assertEqual(scans[-1]["header"]["frame_id"], "rvf_radar")
        self.assertEqual(scans[-1]["scan_time"], 0.2)
        frames = {frame["child_frame_id"]: frame for frame in self.samples("/tf")[-1]["transforms"]}
        self.assertEqual(frames["rvf_radar"]["header"]["stamp"], scans[-1]["header"]["stamp"])
        self.assertEqual(frames["rvf_radar"]["header"]["frame_id"], "rvf_mast")
        self.assertEqual(frames["rvf_mast"]["header"]["frame_id"], "mech_fighter")
        rotation = frames["rvf_radar"]["transform"]["rotation"]
        self.assertAlmostEqual(2 * atan2(rotation["z"], rotation["w"]), self.state("rvf")["yaw"])
        self.call("rvf/set_period", period_ms=500)
        self.tick(100)
        slow = self.samples(RVF_SCAN)[5:]
        self.assertEqual(len(slow), 4)
        stamps = [item["header"]["stamp"]["sec"] * 1_000_000_000 + item["header"]["stamp"]["nanosec"] for item in slow]
        self.assertEqual([later - earlier for earlier, later in zip(stamps, stamps[1:])], [500_000_000] * 3)
        self.call("/sim/pause")
        self.tick(25)
        self.assertEqual(len(self.samples(RVF_SCAN)), 9)
        self.call("rvf/set_scanning", data=False)
        self.call("rvf/set_deployed", data=False)
        self.call("/sim/resume")
        self.tick(30)
        self.call("rvf/set_mounted", data=False)
        self.assertEqual(self.state("rvf")["state"], "unmounted")
        self.assertNotIn(RVF_SCAN, self.bridge.latest)
