import tempfile
import unittest
from pathlib import Path

from sim.engine import Simulator
from sim.mapping import MappingSession, export_grid, import_grid, validate_grid


class MappingTests(unittest.TestCase):
    def test_reference_grid_json_round_trip_and_import(self):
        simulator = Simulator()
        simulator.grid[0] = 25
        session = MappingSession(simulator)
        grid = export_grid(simulator, 42)
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "map.json"
            session.save(grid, path)
            simulator.grid[0] = None
            session.load(path)
        self.assertEqual(simulator.grid[0], 25)
        self.assertEqual(session.select_source("amcl"), None)
        self.assertEqual(session.source, "amcl")

    def test_rejects_grid_with_wrong_dimensions_or_values(self):
        simulator = Simulator()
        grid = export_grid(simulator)
        grid["data"][0] = 101
        with self.assertRaisesRegex(ValueError, "data"):
            import_grid(simulator, grid)

        grid = export_grid(simulator)
        grid["info"]["width"] += 1
        grid["data"].extend([-1] * grid["info"]["height"])
        with self.assertRaisesRegex(ValueError, "dimensions"):
            import_grid(simulator, grid)


if __name__ == "__main__":
    unittest.main()
