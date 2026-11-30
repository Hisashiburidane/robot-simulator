import unittest

from sim.learning import DeviceCatalog
from sim.ros_names import RosNames, parse_remaps


class RosNamesTests(unittest.TestCase):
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
