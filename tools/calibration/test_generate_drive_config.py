import copy
import tempfile
import unittest
from pathlib import Path

import yaml

import generate_drive_config as gen

ROOT = Path(__file__).resolve().parents[2]
FIX = ROOT / "tests/fixtures/qualified"
TARGET = (ROOT / "config/hardware/boards.yaml", ROOT / "config/control/drive.yaml")


class GeneratorTest(unittest.TestCase):
    def setUp(self):
        self.boards = yaml.safe_load((FIX / "boards.yaml").read_text())
        self.drive = yaml.safe_load((FIX / "drive.yaml").read_text())
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)

    def build(self, boards=None, drive=None):
        paths = []
        for name, doc in (("b.yaml", boards or self.boards), ("d.yaml", drive or self.drive)):
            p = Path(self.tmp.name) / name
            p.write_text(yaml.safe_dump(doc))
            paths.append(p)
        return gen.build(*paths, allow_synthetic=True)

    def test_fixture_is_qualified_and_deterministic(self):
        cfg = self.build()
        self.assertEqual(cfg["unresolved"], [])
        self.assertEqual(gen.render(cfg), gen.render(self.build()))
        self.assertIn("kQualified = true", gen.render(cfg))

    def test_target_config_is_locked(self):
        cfg = gen.build(*TARGET)
        self.assertIn("modules[0].steer_motor_sign", cfg["unresolved"])
        self.assertIn("kQualified = false", gen.render(cfg))

    def test_synthetic_refused_for_target(self):
        with self.assertRaises(gen.ConfigError):
            gen.build(FIX / "boards.yaml", FIX / "drive.yaml")

    def test_conflicts_and_bad_values_rejected(self):
        cases = [
            ("boards", ("stm32", "steer_rpwm"), "PB0"),      # pin ganda
            ("boards", ("stm32", "steer_rpwm"), "PA4"),      # tanpa channel timer
            ("boards", ("stm32", "drive_rpwm"), "PB14"),     # tanpa timer
            ("boards", ("stm32", "drive_encoder_a"), "PA15"), # garis EXTI sama dengan PB15
            ("boards", ("stm32", "i2c_scl"), "PB8"),
            ("boards", ("teensy", "estop_pin"), 15),         # bentrok Serial3
            ("boards", ("teensy", "gripper_rpwm_pin"), 17),
            ("boards", ("teensy", "module_uarts"), ["Serial3", "Serial4", "Serial5"]),
            ("drive", ("geometry", "wheel_diameter_m"), float("nan")),
            ("drive", ("limits", "max_wheel_mps"), -1.0),
            ("drive", ("geometry", "modules"), [{"x_m": i * 0.1, "y_m": 0.0} for i in range(3)]),
        ]
        for which, (sec, key), value in cases:
            with self.subTest(sec=sec, key=key, value=value):
                docs = {"boards": copy.deepcopy(self.boards), "drive": copy.deepcopy(self.drive)}
                docs[which][sec][key] = value
                with self.assertRaises(gen.ConfigError):
                    self.build(**docs)

    def test_missing_evidence_locks(self):
        self.boards["estop"]["power_cut_verified"] = False
        self.assertEqual(self.build()["unresolved"], ["estop.power_cut_verified"])


if __name__ == "__main__":
    unittest.main()
