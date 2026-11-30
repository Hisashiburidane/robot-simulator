from contextlib import closing
import json
from pathlib import Path
import sqlite3
from tempfile import TemporaryDirectory
import unittest

from sim.action_groups import load_action_groups, read_action_group
from sim.engine import Simulator
from sim.protocol import Bridge


def write_fixture(path, rows):
    with closing(sqlite3.connect(path)) as database:
        servos = ", ".join(f"Servo{i} INTEGER" for i in range(1, 9))
        database.execute(f'CREATE TABLE ActionGroup ("Index" INTEGER, Time INTEGER, {servos})')
        database.executemany("INSERT INTO ActionGroup VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?)", rows)
        database.commit()


class ActionGroupTests(unittest.TestCase):
    def test_file_drives_actual_joint_feedback_and_can_be_cancelled(self):
        with TemporaryDirectory() as directory:
            path = Path(directory) / "lesson.d6ac"
            write_fixture(path, [
                (2, 100, *([1500] * 8)),
                (1, 200, 1700, 1500, 1800, *([1500] * 5)),
            ])
            bridge = Bridge(Simulator())
            bridge.puppy.file_actions = load_action_groups(Path(directory))
            events = []
            peer = bridge.attach(lambda raw: events.append(json.loads(raw)))
            bridge.receive(peer, json.dumps({"op": "subscribe", "topic": "/sim/actions/state"}))
            bridge.receive(peer, json.dumps({
                "op": "publish", "topic": "/sim/actions/run", "msg": {"data": "lesson.d6ac"},
            }))
            self.assertEqual(events[-1]["msg"]["data"], "running: lesson")
            for _ in range(5):
                bridge.tick()
            joints = bridge.puppy.joint_state(100_000_000)
            self.assertAlmostEqual(joints["position"][0], 0.135)
            self.assertAlmostEqual(joints["position"][2], -0.09)
            bridge.service("/sim/actions/cancel", {})
            self.assertEqual(events[-1]["msg"]["data"], "cancelled: lesson")
            self.assertAlmostEqual(bridge.puppy.joint_state(100_000_000)["position"][0], 0)

            bridge.service("/sim/reset", {})
            self.assertEqual(bridge.service("/sim/capabilities", {})["action_files"], ["lesson"])
            bridge.service("/puppy_control/runActionGroup", {"name": "lesson"})
            for _ in range(17):
                bridge.tick()
            self.assertEqual(bridge.puppy.action_status, "completed: lesson")

    def test_malformed_pwm_and_duplicate_frame_indices_are_rejected(self):
        for rows, error in (
            ([(1, 200, *([0] * 8))], "PWM"),
            ([(1, 0, *([1500] * 8))], "duration"),
            ([(1, 100, *([1500] * 8))] * 2, "indices"),
        ):
            with self.subTest(error=error), TemporaryDirectory() as directory:
                path = Path(directory) / "bad.d6a"
                write_fixture(path, rows)
                with self.assertRaisesRegex(ValueError, error):
                    read_action_group(path)
