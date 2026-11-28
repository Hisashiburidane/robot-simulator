import json
from pathlib import Path
import tempfile
import unittest

from sim.experiments import (
    ExperimentMetrics, ExperimentRecording, ExperimentRunner, ExperimentSpec, FaultInjector,
    SensorFault, course_catalog,
)

ROOT = Path(__file__).resolve().parents[1]


def experiment(ticks=10, faults=()):
    return ExperimentSpec.from_document({
        "version": 1, "name": "contract-mini", "ticks": ticks,
        "scenario": {
            "version": 1, "layout": "corridor", "seed": 42,
            "initial_pose": {"x": -4.5, "y": 0, "yaw": 0},
            "sensor": {"noise": 0, "dropout": 0, "drift": 0}, "fixtures": [],
        },
        "commands": [{"tick": 0, "packet": {
            "op": "publish", "topic": "/cmd_vel", "msg": {"linear": {"x": 0.3}},
        }}],
        "faults": list(faults),
        "topics": ["/scan", "/odom", "/tf", "/sim/state", "/sim/ground_truth"],
        "goal": {"x": -4.45, "y": 0, "yaw": 0},
    })


class ExperimentTests(unittest.TestCase):
    def test_map_iou_cells_are_aligned_through_map_to_odom(self):
        grid = {"info": {"width": 2, "height": 1, "resolution": 1.0,
                         "origin": {"position": {"x": 0, "y": 0},
                                    "orientation": {"x": 0, "y": 0, "z": 0, "w": 1}}},
                "data": [100, -1]}
        shifted = {**grid, "data": [-1, 100]}
        map_to_odom = {"translation": {"x": 1.0, "y": 0.0},
                       "rotation": {"x": 0, "y": 0, "z": 0, "w": 1}}
        reference = ExperimentMetrics._occupied_in_odom(grid)
        estimate = ExperimentMetrics._occupied_in_odom(shifted, map_to_odom)
        self.assertEqual(reference, estimate)

    def test_examples_load_and_replay_deterministically(self):
        runner = ExperimentRunner()
        for path in sorted((ROOT / "experiments").glob("*.json")):
            spec = ExperimentSpec.load(path)
            first = runner.run(spec)
            repeated = runner.replay(first)
            self.assertEqual(
                [(item.tick, item.direction, item.packet) for item in first.packets],
                [(item.tick, item.direction, item.packet) for item in repeated.packets],
            )
            self.assertTrue(ExperimentMetrics.measure(first))

    def test_record_round_trip_preserves_spec_and_packets(self):
        run = ExperimentRunner().run(experiment())
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "mini.json"
            ExperimentRecording.write(path, run)
            loaded = ExperimentRecording.read(path)
        self.assertEqual(loaded.spec.document(), run.spec.document())
        self.assertEqual(loaded.packets, run.packets)
        self.assertIn("tree-sha256", loaded.metadata["revision"])

    def test_faults_are_seeded_and_change_scan_contract(self):
        fault = SensorFault("/scan", "resolution", 0, None, {"stride": 3})
        source = {"angle_min": -1.0, "angle_increment": 0.1, "angle_max": 0.9,
                  "range_min": 0.1, "range_max": 5.0, "ranges": [1.0] * 20}
        altered = FaultInjector([fault], 5).emit(0, "/scan", source)
        self.assertEqual(len(altered["ranges"]), 7)
        self.assertAlmostEqual(altered["angle_increment"], 0.3)
        self.assertEqual(len(source["ranges"]), 20)

        dropout = SensorFault("/scan", "dropout", 0, None, {"probability": 1.0})
        self.assertIsNone(FaultInjector([dropout], 5).emit(0, "/scan", source))

    def test_course_catalog_documents_input_source_and_limitations(self):
        catalog = course_catalog()
        self.assertGreaterEqual(len(catalog), 9)
        self.assertEqual(len({item.name for item in catalog}), len(catalog))
        self.assertTrue(all(item.expected_topics and item.success_criteria and item.limitations for item in catalog))


if __name__ == "__main__":
    unittest.main()
