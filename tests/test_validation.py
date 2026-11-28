import json
from pathlib import Path
import sys
import tempfile
import unittest

from sim.validation import CommandValidationCase, ValidationRunner


class ValidationRunnerTests(unittest.TestCase):
    def test_persists_command_version_seed_and_logs(self):
        with tempfile.TemporaryDirectory() as folder:
            output = Path(folder)
            case = CommandValidationCase(
                "tiny-case", "python", [sys.executable, "-c", "print('evidence')"], seed=42,
            )
            result = ValidationRunner.run((case,), output)
            report = json.loads((output / "tiny-case.json").read_text())
            self.assertTrue(result[0].passed)
            self.assertEqual(report["seed"], 42)
            self.assertTrue(report["revision"])
            self.assertIn("evidence", (output / "tiny-case.stdout.log").read_text())
            self.assertTrue(json.loads((output / "report.json").read_text())["passed"])

    def test_rejects_duplicate_case_names(self):
        document = {"version": 1, "cases": [
            {"name": "same", "backend": "python", "command": ["true"]},
            {"name": "same", "backend": "python", "command": ["true"]},
        ]}
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "manifest.json"
            path.write_text(json.dumps(document))
            with self.assertRaisesRegex(ValueError, "uniquely named"):
                ValidationRunner.load_manifest(path)


if __name__ == "__main__":
    unittest.main()
