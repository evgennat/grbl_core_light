"""Тесты для ветки Pibot (FluidNC, пределы, самотест хрупкой оси Y, YAML, CV API)."""

from __future__ import annotations

import json
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from grbl_core import GrblCore, GrblError, LimitsStore
from grbl_core.link import parse_status


class FluidNcProtocolTest(unittest.TestCase):
    def test_parse_status_with_pins_and_wco(self):
        st = parse_status("<Idle|MPos:10.000,20.500,-1.000,45.000|FS:600,0|WCO:1.0,2.5,0.0,0.0|Pn:XP>", ["X", "Y", "Z", "A"])
        self.assertIsNotNone(st)
        self.assertEqual(st.state, "Idle")
        self.assertEqual(st.pins, "XP")
        self.assertAlmostEqual(st.mpos["X"], 10.0)
        self.assertAlmostEqual(st.wpos["X"], 9.0)
        self.assertAlmostEqual(st.wpos["Y"], 18.0)

    def test_fluidnc_banner_and_multiline_config(self):
        with GrblCore(simulate=True, controller="fluidnc", poll_interval=0.02) as cnc:
            self.assertEqual(cnc.firmware_kind, "fluidnc")
            self.assertIn("FluidNC", cnc.firmware_info)
            dump = cnc.query_fluidnc_config()
            self.assertTrue(any("PiBot V4.96 Pro" in line for line in dump))

    def test_export_fluidnc_yaml(self):
        with tempfile.TemporaryDirectory() as tmp:
            out = Path(tmp) / "config.yaml"
            cnc = GrblCore(simulate=True, controller="fluidnc")
            text = cnc.export_fluidnc_yaml(out)
            self.assertTrue(out.exists())
            self.assertIn("board: V49PBV496PRO", text)
            self.assertIn("engine: I2S_STREAM", text)
            self.assertIn("bck_pin: gpio.22", text)
            self.assertIn("steps_per_mm: 320.0000", text)
            self.assertIn("limit_neg_pin: gpio.33:low", text)  # X: концевик в минус (gpio.33)
            self.assertIn("limit_pos_pin: gpio.32:low", text)  # Z: концевик в плюс (gpio.32)
            self.assertIn("limit_neg_pin: gpio.34:low", text)  # A: резерв gpio.34
            self.assertIn("pulloff_mm: 8.000", text)           # запас для TL-W5MC1 (5 мм)
            self.assertIn("pin: gpio.2:low:pu", text)          # probe на реальной плате = gpio.2
            self.assertIn("digital0_pin: gpio.26", text)       # бортовое реле JQC-3FF
            self.assertIn("cycle: 0", text)                    # Y/A пока без датчика (безопасный $H!)
            self.assertIn("cycle: 1", text)                    # X паркуется первой
            self.assertIn("хрупкая ось", text.lower())
            self.assertIn("step_pin: I2SO.2", text)
            self.assertIn("step_pin: I2SO.10", text)           # Y -> Motor 3
            self.assertIn("step_pin: I2SO.5", text)            # Z -> Motor 2


class LimitsAndPositionTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.limits_path = Path(self.tmp.name) / "machine_limits.json"
        self.cnc = GrblCore(
            simulate=True,
            controller="fluidnc",
            poll_interval=0.02,
            limits_file=self.limits_path,
            auto_load_limits=False,
        )
        self.cnc.connect()
        self.cnc.sim.limits = {"X": (0.0, 40.0), "Y": (0.0, 20.0), "Z": (0.0, 30.0)}
        self.cnc.sim.probe_limits = dict(self.cnc.sim.limits)
        self.cnc.sim.pos = {"X": 15.0, "Y": 10.0, "Z": 12.0, "A": 0.0}

    def tearDown(self):
        self.cnc.close()
        self.tmp.cleanup()

    def test_home_and_reset_flags(self):
        self.assertFalse(self.cnc.is_homed)
        self.assertFalse(self.cnc.position_known)
        self.cnc.home()
        self.assertTrue(self.cnc.is_homed)
        self.assertTrue(self.cnc.position_known)
        # Y должна уйти на max (вверх, homing_dir=+1), X и Z — на min (0)
        self.assertAlmostEqual(self.cnc.sim.pos["Y"], 20.0, places=2)
        self.assertAlmostEqual(self.cnc.sim.pos["X"], 0.0, places=2)
        self.cnc.reset()
        self.assertFalse(self.cnc.is_homed)
        self.assertFalse(self.cnc.position_known)

    def test_discover_limits_by_switches_and_persistence(self):
        results = self.cnc.discover_limits(["X"], method="switches", search_step=5.0, max_distance=60.0)
        res = results[0]
        self.assertTrue(res.complete, res.message)
        self.assertAlmostEqual(res.min_pos, 0.0, places=1)
        self.assertAlmostEqual(res.max_travel, 40.0, places=1)
        self.assertTrue(self.limits_path.exists())

        # Новое ядро загружает пределы из JSON, но НЕ заявляет, что позиция известна!
        loaded_core = GrblCore(simulate=True, limits_file=self.limits_path, auto_load_limits=True)
        self.assertTrue(loaded_core.axis("X").has_limits())
        self.assertAlmostEqual(loaded_core.axis("X").max_travel, 40.0, places=1)
        self.assertFalse(loaded_core.position_known)
        self.assertEqual(LimitsStore(self.limits_path).load()["X"].source, "switches")

    def test_discover_limits_blocks_fragile_y_without_opt_in(self):
        with self.assertRaises(ValueError):
            self.cnc.discover_limits(["Y"], method="switches")

        results = self.cnc.discover_limits(
            ["Y"], method="switches", max_distance=25.0, allow_fragile=True
        )
        res = results[0]
        self.assertTrue(res.complete, res.message)
        self.assertAlmostEqual(res.min_pos, 0.0, places=1)
        self.assertAlmostEqual(res.max_travel, 20.0, places=1)

    def test_discover_limits_by_probe(self):
        results = self.cnc.discover_limits(["Z"], method="probe", max_distance=50.0)
        res = results[0]
        self.assertTrue(res.complete, res.message)
        self.assertAlmostEqual(res.min_pos, 0.0, places=1)
        self.assertAlmostEqual(res.max_travel, 30.0, places=1)

    def test_teach_limit_and_move_bounds_protection(self):
        self.cnc.teach_limit("X", "min", value=0.0, save=False)
        rec = self.cnc.teach_limit("X", "max", value=50.0, save=True)
        self.assertEqual(rec.span, 50.0)

        # Внутри безопасных границ [1.0 .. 49.0] — разрешено
        st = self.cnc.move_to({"X": 25.0}, feed=1200)
        self.assertAlmostEqual(st.mpos["X"], 25.0, places=2)

        # Вне границ — отказ ДО отправки команды на контроллер
        before = list(self.cnc.sim.lines)
        with self.assertRaises(GrblError):
            self.cnc.move_to({"X": 60.0}, feed=1200)
        self.assertEqual(before, self.cnc.sim.lines)

    def test_set_zero_updates_wpos_and_snapshot_json(self):
        self.cnc.move_to({"X": 10.0}, feed=1200)
        self.cnc.set_zero(["X"])
        self.assertTrue(self.cnc.position_known)
        st = self.cnc.refresh_status()
        self.assertAlmostEqual(st.mpos["X"], 10.0, places=2)
        self.assertAlmostEqual(st.wpos["X"], 0.0, places=2)

        snap = self.cnc.get_snapshot()
        encoded = json.dumps(snap)
        self.assertIn("fluidnc", encoded.lower())
        self.assertTrue(snap["axes"]["Y"]["fragile"])

    def test_selftest_skips_y_by_default_and_runs_gently_when_enabled(self):
        report_default = self.cnc.run_selftest(include_fragile=False, pause_s=0.02)
        self.assertTrue(report_default.overall_ok)
        by_axis = {r.axis: r for r in report_default.results}
        self.assertEqual(by_axis["Y"].status, "SKIP")
        self.assertEqual(by_axis["X"].status, "PASS")
        self.assertEqual(by_axis["Z"].status, "PASS")
        self.assertEqual(by_axis["A"].status, "PASS")

        report_with_y = self.cnc.run_selftest(include_fragile=True, test_pump=True, pause_s=0.02)
        self.assertTrue(report_with_y.overall_ok, report_with_y.format_text())
        by_axis2 = {r.axis: r for r in report_with_y.results}
        self.assertEqual(by_axis2["Y"].status, "PASS")
        # Для хрупкой оси Y ход сначала вверх (+), маленький и медленный!
        self.assertGreater(by_axis2["Y"].commanded_delta, 0)
        self.assertLessEqual(by_axis2["Y"].commanded_delta, 3.0)
        self.assertLessEqual(by_axis2["Y"].feed, 240.0)
        self.assertEqual(report_with_y.pump_status, "PASS")

    def test_digital_sync_pump_mode(self):
        self.cnc.pump_mode = "digital_sync"
        self.cnc.set_pump(True)
        self.cnc.set_pump(False)
        self.assertTrue(any(line.startswith("M62 P0") for line in self.cnc.sim.lines))
        self.assertTrue(any(line.startswith("M63 P0") for line in self.cnc.sim.lines))

    def test_relay_pump_mode(self):
        self.cnc.pump_mode = "relay"
        self.cnc.set_pump(True)
        self.cnc.set_pump(False)
        self.assertTrue(any(line.startswith("M3 S1") for line in self.cnc.sim.lines))
        self.assertTrue(any(line.startswith("M5") for line in self.cnc.sim.lines))

    def test_jog_loop_does_not_cancel_selftest_moves(self):
        before_cancels = self.cnc.sim.cancels
        report = self.cnc.run_selftest(axes=["X"], include_fragile=False, pause_s=0.05)
        self.assertTrue(report.overall_ok, report.format_text())
        self.assertEqual(self.cnc.sim.cancels, before_cancels, "jog_loop не должен отменять одиночные $J= от selftest")


if __name__ == "__main__":
    unittest.main()
