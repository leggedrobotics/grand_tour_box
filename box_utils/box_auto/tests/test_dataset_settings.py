"""Strict dataset settings and selection precedence; no ROS runtime required."""

from pathlib import Path
import sys
import tempfile
import unittest

PACKAGE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE / "python"))
from box_auto.utils.dataset_settings import DEFAULT_CONFIG, load_dataset_settings, resolve_dataset_config


class DatasetSettingsTests(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory(prefix="dataset-settings-")
        self.addCleanup(self.temporary.cleanup)
        self.root = Path(self.temporary.name)
        self.path = self.root / "postprocessing.yaml"

    def test_repository_defaults_keep_anymal_and_radar_opt_in(self):
        settings = load_dataset_settings(DEFAULT_CONFIG)
        self.assertEqual(settings.robot_type, "anymal")
        self.assertIs(settings.radar, False)

    def test_explicit_then_mission_then_repository_precedence(self):
        self.assertEqual(resolve_dataset_config(self.root), DEFAULT_CONFIG)
        self.path.write_text("robot_type: anymal\nradar: true\n")
        self.assertEqual(resolve_dataset_config(self.root), self.path)
        self.assertIs(load_dataset_settings(self.path).radar, True)
        explicit = self.root / "selected.yaml"
        self.assertEqual(resolve_dataset_config(self.root, explicit), explicit)
        with self.assertRaises(FileNotFoundError):
            load_dataset_settings(explicit)

    def test_broken_mission_symlink_does_not_select_defaults(self):
        self.path.symlink_to(self.root / "missing.yaml")
        self.assertEqual(resolve_dataset_config(self.root), self.path)
        with self.assertRaises(FileNotFoundError):
            load_dataset_settings(self.path)

    def test_invalid_settings_are_rejected(self):
        for contents, error in (
            ("", "mapping"),
            ("[anymal, true]", "mapping"),
            ("robot_type: anymal", "Missing"),
            ("robot_type: anymal\nradar: false\nraadr: true", "Unknown"),
            ("robot_type: spot\nradar: false", "Unsupported robot_type"),
            ("robot_type: null\nradar: false", "Unsupported robot_type"),
            ('robot_type: anymal\nradar: "false"', "boolean"),
            ("robot_type: anymal\nradar: 1", "boolean"),
            ("robot_type: anymal\nradar: null", "boolean"),
            ("robot_type: anymal\nradar: true\nradar: false", "Duplicate"),
            ("robot_type: anymal\nradar: false\n1: true", "names must be strings"),
        ):
            with self.subTest(contents=contents):
                self.path.write_text(contents)
                with self.assertRaisesRegex(ValueError, error):
                    load_dataset_settings(self.path)


if __name__ == "__main__":
    unittest.main()
