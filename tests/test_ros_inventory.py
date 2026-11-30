import unittest

from examples.compare_ros_inventory import compare, parse_inventory


SIMULATOR = """[platform]
inventory_format=puppypi-ros-inventory-v1
ros_distro=humble
[topics]
/clock [rosgraph_msgs/msg/Clock]
/puppypi/scan [sensor_msgs/msg/LaserScan]
/puppypi/cmd_vel [geometry_msgs/msg/Twist]
/puppypi/sim/buzzer/beep [std_msgs/msg/UInt16]
/outside/noise [std_msgs/msg/String]
[services]
/puppypi/set_mode [std_srvs/srv/SetBool]
[actions]
/puppypi/navigate_to_pose [nav2_msgs/action/NavigateToPose]
[collection]
status=complete
"""

HARDWARE_EXAMPLE = """[platform]
ros_distro=humble
firmware=example-build
[vendor_package]
<?xml version="1.0"?>
<package format="3"><name>puppy_control_msgs</name><version>1.2.3</version></package>
[vendor_interfaces]
puppy_control_msgs/msg/Velocity
[topics]
/robot/lidar/scan [sensor_msgs/msg/LaserScan]
/robot/cmd_vel [geometry_msgs/msg/TwistStamped]
/robot/ros_robot_controller/set_buzzer [ros_robot_controller_msgs/msg/BuzzerState]
/robot/hardware_info [std_msgs/msg/String]
[services]
/robot/set_mode [std_srvs/srv/SetBool]
[actions]
/robot/navigate_to_pose [nav2_msgs/action/NavigateToPose]
"""


class RosInventoryTests(unittest.TestCase):
    def test_namespace_mapping_and_incompatible_types(self):
        report = compare(parse_inventory(SIMULATOR), parse_inventory(HARDWARE_EXAMPLE),
                         hardware_namespace="/robot", mappings=[
                             "topic:/scan=/lidar/scan",
                             "topic:/sim/buzzer/beep=/ros_robot_controller/set_buzzer",
                         ])
        self.assertEqual(report["hardware"]["capture_status"], "legacy")
        self.assertEqual(report["hardware"]["puppy_control_msgs_version"], "1.2.3")
        statuses = {item["simulator"]["name"]: item for item in report["interfaces"] if item["simulator"]}
        self.assertEqual(statuses["/puppypi/scan"]["hardware"]["name"], "/robot/lidar/scan")
        self.assertEqual(statuses["/puppypi/scan"]["status"], "same_type")
        self.assertEqual(statuses["/puppypi/cmd_vel"]["status"], "different_type")
        self.assertEqual(statuses["/puppypi/sim/buzzer/beep"]["status"], "different_type")
        self.assertEqual(statuses["/puppypi/set_mode"]["status"], "same_type")
        self.assertEqual(statuses["/puppypi/navigate_to_pose"]["kind"], "action")
        self.assertEqual(statuses["/clock"]["status"], "simulator_only")
        self.assertNotIn("/outside/noise", statuses)
        only_hardware = [item for item in report["interfaces"] if item["status"] == "hardware_only"]
        self.assertEqual([item["hardware"]["name"] for item in only_hardware], ["/robot/hardware_info"])

    def test_partial_capture_and_bad_mappings_are_rejected(self):
        with self.assertRaisesRegex(ValueError, "partial: topics"):
            parse_inventory(SIMULATOR.replace("status=complete", "status=partial\nfailed_sections=topics"))
        with self.assertRaisesRegex(ValueError, "incomplete"):
            parse_inventory(SIMULATOR.split("[collection]")[0])
        simulator, hardware = parse_inventory(SIMULATOR), parse_inventory(HARDWARE_EXAMPLE)
        with self.assertRaisesRegex(ValueError, "no graph interfaces"):
            compare(simulator, hardware, sim_namespace="/wrong")
        with self.assertRaisesRegex(ValueError, "duplicate mapping"):
            compare(simulator, hardware, mappings=["topic:/scan=/a", "topic:/cmd_vel=/a"])
        with self.assertRaisesRegex(ValueError, "mapping source not in simulator"):
            compare(simulator, hardware, mappings=["topic:/missing=/a"])

    def test_vendor_package_failure_allows_graph_compare_and_multiple_types_are_flagged(self):
        hardware = HARDWARE_EXAMPLE.replace(
            "[vendor_package]", "[vendor_package]\ninterrupted package capture"
        ).replace(
            "/robot/cmd_vel [geometry_msgs/msg/TwistStamped]",
            "/robot/cmd_vel [geometry_msgs/msg/Twist, geometry_msgs/msg/TwistStamped]",
        ) + "[collection]\nstatus=partial\nfailed_sections=vendor_package\n"
        report = compare(parse_inventory(SIMULATOR), parse_inventory(hardware), hardware_namespace="/robot")
        self.assertIsNone(report["hardware"]["puppy_control_msgs_version"])
        self.assertEqual(report["hardware"]["failed_sections"], ["vendor_package"])
        velocity = next(row for row in report["interfaces"] if row["hardware"] and
                        row["hardware"]["name"] == "/robot/cmd_vel")
        self.assertEqual(velocity["status"], "multiple_types")
