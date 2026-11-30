import shlex
import unittest

from examples.learning_smoke_test import check_catalog
from sim.learning import DeviceCatalog
from sim.learning_terminal import checked_argv
from sim.ros_names import RosNames, parse_remaps


class RosNamesTests(unittest.TestCase):
    def test_learning_validation_explains_a_stale_catalog(self):
        catalog = DeviceCatalog().catalog("puppypi", "puppypi")
        mech = check_catalog(catalog)
        mech["sections"] = [section for section in mech["sections"] if section["id"] != "rvf"]
        with self.assertRaisesRegex(AssertionError, r"/learn mech catalog is missing rvf.*up -d --no-build"):
            check_catalog(catalog)
        catalog["scenes"].remove(mech)
        with self.assertRaisesRegex(AssertionError, r"/learn course catalog is missing mech.*up -d --no-build"):
            check_catalog(catalog)

    def test_catalog_uses_native_names_without_moving_virtual_feedback(self):
        rules = parse_remaps('{"/scan":"sensors/scan","/sim/patrol/enable":"/operator/patrol"}')
        catalog = DeviceCatalog().catalog("puppypi", "/lab/demo/", remaps=rules)
        scenes = {scene["id"]: scene for scene in catalog["scenes"]}
        self.assertEqual(scenes["range"]["operations"][0]["argv"][-1], "/lab/demo/sensors/scan")
        self.assertEqual(scenes["range"]["feedback"][0]["topic"], "/scan")
        self.assertIn("/operator/patrol", scenes["patrol"]["operations"][1]["argv"])
        self.assertEqual(RosNames("/lab/demo", rules).resolve("/clock"), "/clock")

    def test_invalid_reserved_and_overlapping_names_are_rejected(self):
        with self.assertRaisesRegex(ValueError, "duplicate"):
            parse_remaps('{"/scan":"first","/scan":"second"}')
        with self.assertRaisesRegex(ValueError, "reserved"):
            RosNames("lab", {"/scan": "/clock"})
        with self.assertRaisesRegex(ValueError, "invalid"):
            RosNames("lab", {"/scan": "bad value"})
        with self.assertRaisesRegex(ValueError, "collision"):
            RosNames("lab", {"/scan": "odom"}).validate_endpoints({"/scan", "/odom"})
        with self.assertRaisesRegex(ValueError, "not enabled"):
            RosNames("lab", {"/scan": "ranges"}).validate_endpoints({"/odom"})

    def test_mech_action_and_parameter_commands_follow_native_graph(self):
        rules = {"/sim/mech/fold/run": "actions/fold", "/sim/mech/super/temperature": "/workshop/temperature",
                 "/sim/mech/tornado/set_angles": "nacelles/target", "/tf": "/workshop/tf"}
        catalog = DeviceCatalog().catalog("puppypi", "lab/demo", remaps=rules)
        mech = next(scene for scene in catalog["scenes"] if scene["id"] == "mech")
        sections = {section["id"]: section for section in mech["sections"]}
        commands = [item["argv"] for section in sections.values() for item in section["operations"]]
        for argv in commands:
            self.assertEqual(checked_argv(shlex.join(argv)), argv)
        goal = next(argv for argv in commands if argv[2] == "send_goal")
        power = next(argv for argv in commands if argv[1:3] == ["param", "set"])
        self.assertEqual(goal[3], "/lab/demo/actions/fold")
        self.assertEqual(power[3], "/lab/demo/puppypi_sim_adapter")
        tornado = {item["label"]: item["argv"] for item in sections["tornado"]["operations"]}
        self.assertEqual(tornado["读取 TF 坐标关系"][-1], "/workshop/tf")
        self.assertEqual(tornado["左右分别转动"][3:5],
                         ["/lab/demo/nacelles/target", "puppypi_lab_interfaces/srv/SetNacelleAngles"])
        feedback = {item["topic"] for item in sections["super"]["feedback"]}
        self.assertIn("/sim/mech/super/temperature", feedback)
        self.assertNotIn("/workshop/temperature", feedback)
