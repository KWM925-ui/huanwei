#!/usr/bin/env python3
"""Positive and mutation tests for the P1-00 binding fixture."""

from __future__ import annotations

import json
import shutil
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

from p1_00_oracle import evaluate


REPO_ROOT = Path(__file__).resolve().parents[1]
FIXTURE_SESSION_ID = "00000000-0000-4000-8000-000000000100"


class P100FixtureGateTests(unittest.TestCase):
    def setUp(self) -> None:
        self.temp_dir = tempfile.TemporaryDirectory(prefix="p1_00_fixture_gate_")
        self.workspace = Path(self.temp_dir.name)
        shutil.copytree(REPO_ROOT / "config", self.workspace / "config")
        shutil.copytree(REPO_ROOT / "src", self.workspace / "src")
        shutil.copytree(REPO_ROOT / "tests" / "fixtures", self.workspace / "tests" / "fixtures")
        (self.workspace / "scripts").mkdir()
        for name in ("p1_00_fixture_gate.py", "p1_00_oracle.py"):
            shutil.copy2(REPO_ROOT / "scripts" / name, self.workspace / "scripts" / name)

    def tearDown(self) -> None:
        self.temp_dir.cleanup()

    def run_gate(self, session_id: str = FIXTURE_SESSION_ID) -> subprocess.CompletedProcess[str]:
        return subprocess.run(
            [
                sys.executable,
                str(REPO_ROOT / "scripts" / "p1_00_fixture_gate.py"),
                str(self.workspace),
                "--session-id",
                session_id,
            ],
            check=False,
            capture_output=True,
            text=True,
        )

    def run_write_lock(self) -> subprocess.CompletedProcess[str]:
        return subprocess.run(
            [
                sys.executable,
                str(REPO_ROOT / "scripts" / "p1_00_fixture_gate.py"),
                str(self.workspace),
                "--write-lock",
            ],
            check=False,
            capture_output=True,
            text=True,
        )

    def assert_rejected(self, expected: str, session_id: str = FIXTURE_SESSION_ID) -> None:
        result = self.run_gate(session_id)
        self.assertNotEqual(result.returncode, 0, result.stdout + result.stderr)
        self.assertIn(expected, result.stdout + result.stderr)

    def mutate_json(self, relative_path: str, mutate) -> None:
        path = self.workspace / relative_path
        value = json.loads(path.read_text(encoding="utf-8"))
        mutate(value)
        path.write_text(json.dumps(value, ensure_ascii=True, indent=2) + "\n", encoding="utf-8")

    def test_baseline_fixture_passes(self) -> None:
        result = self.run_gate()
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        self.assertIn("p1_00_fixture_status=PASS", result.stdout)
        self.assertIn("functional_tests_promoted=0", result.stdout)

    def test_rejects_idl_hash_drift(self) -> None:
        path = self.workspace / "src/dg202604_interfaces/msg/MessageContext.msg"
        path.write_text(path.read_text(encoding="utf-8") + "\n# mutation\n", encoding="utf-8")
        self.assert_rejected("IDL source tree hash mismatch")

    def test_rejects_manifest_hash_drift(self) -> None:
        path = self.workspace / "config/interfaces/topic_manifest.yaml"
        path.write_text(path.read_text(encoding="utf-8") + "\n# mutation\n", encoding="utf-8")
        self.assert_rejected("machine manifest tree hash mismatch")

    def test_rejects_package_version_drift(self) -> None:
        path = self.workspace / "src/dg202604_interfaces/package.xml"
        text = path.read_text(encoding="utf-8").replace("<version>0.1.0</version>", "<version>0.1.1</version>")
        path.write_text(text, encoding="utf-8")
        self.assert_rejected("package version mismatch")

    def test_rejects_wrong_runtime_session(self) -> None:
        self.assert_rejected("runtime session binding mismatch", "00000000-0000-4000-8000-000000000101")

    def test_rejects_scenario_content_drift(self) -> None:
        self.mutate_json(
            "tests/fixtures/p1_00/scenario.json",
            lambda value: value["stimulus"].update({"payload": "mutated"}),
        )
        self.assert_rejected("scenario content hash mismatch")

    def test_rejects_scenario_version_drift(self) -> None:
        self.mutate_json(
            "tests/fixtures/p1_00/fixture_manifest.json",
            lambda value: value["scenario"].update({"scenario_version": "9.9.9"}),
        )
        self.assert_rejected("scenario version mismatch")

    def test_rejects_oracle_version_drift(self) -> None:
        self.mutate_json(
            "tests/fixtures/p1_00/fixture_manifest.json",
            lambda value: value["oracle"].update({"oracle_version": "9.9.9"}),
        )
        self.assert_rejected("oracle version mismatch")

    def test_rejects_oracle_implementation_drift(self) -> None:
        path = self.workspace / "scripts/p1_00_oracle.py"
        path.write_text(path.read_text(encoding="utf-8") + "\n# mutation\n", encoding="utf-8")
        self.assert_rejected("oracle implementation hash mismatch")

    def test_lock_generation_rejects_missing_scenario_id(self) -> None:
        self.mutate_json("tests/fixtures/p1_00/scenario.json", lambda value: value.pop("scenario_id"))
        result = self.run_write_lock()
        self.assertNotEqual(result.returncode, 0, result.stdout + result.stderr)
        self.assertIn("scenario.scenario_id must be a non-empty string", result.stdout)

    def test_rejects_empty_locked_oracle_id(self) -> None:
        self.mutate_json(
            "tests/fixtures/p1_00/fixture_manifest.json",
            lambda value: value["oracle"].update({"oracle_id": ""}),
        )
        self.assert_rejected("lock.oracle_id must be a non-empty string")

    def test_oracle_rejects_boolean_sequence_as_integer(self) -> None:
        result = evaluate({"stimulus": {"sequence": True, "payload": "binding-smoke"}})
        self.assertFalse(result["accepted"])


if __name__ == "__main__":
    unittest.main(verbosity=2)
