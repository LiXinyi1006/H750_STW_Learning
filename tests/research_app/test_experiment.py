"""Run with python -m unittest discover -s tests/research_app -v."""
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "tools" / "research_app"))

from demo import Demo
from experiment import Recipe, Step
from protocol import decode
from session import Session


class WorkbenchTest(unittest.TestCase):
    def setUp(self):
        self.now = 10.
        self.sent = []
        self.demo = Demo(self.clock)
        self.session = Session(self.send, simulation=True, clock=self.clock)
        self.pump(1.8)
        self.session.enable()
        self.pump(.4)
        self.session.command(8, "zero")
        self.pump(.9)

    def clock(self):
        return self.now

    def send(self, line):
        self.sent.append(line)
        self.demo.write(line)

    def pump(self, seconds, focus=8):
        for _ in range(round(seconds / .025)):
            self.now += .025
            for line in self.demo.lines():
                self.session.receive(line)
            self.session.poll(focus)

    def test_repeated_round_trip_with_imu(self):
        s = self.session
        s.toggle_imu()
        self.pump(.5)
        s.imu_zero()
        recipe = Recipe(8, 5, .5, 2, (Step(5, .5, 8), Step(-5, .5, 8), Step(0, .5, 8)), require_imu=True)
        # Saving and reopening the same settings must preserve their units and step order.
        from dataclasses import asdict
        self.assertEqual(Recipe.read({"version": 1, **asdict(recipe)}), recipe)
        s.start_experiment(recipe)
        with self.assertRaises(ValueError):
            s.command(8, "target", 20)
        self.pump(25)
        run = s.experiment
        self.assertEqual(run.result, "completed")
        self.assertIn("PVEL 8 5", self.sent)
        self.assertEqual([line for line in self.sent if line.startswith("POS ")], ["POS 8 5", "POS 8 -5", "POS 8 0"] * 2)
        self.assertTrue(any(row.get("joint_angle") is not None for row in run.rows))
        self.assertTrue(any(row.get("angle_target") == 5 for row in run.rows))
        self.assertTrue(any(row.get("gyro_y") == .1 for row in run.rows))

    def test_force_samples_are_recorded_with_motor_during_experiment(self):
        s = self.session
        s.toggle_force()
        self.pump(.2)
        self.assertTrue(s.force_is_fresh())
        s.start_experiment(Recipe(8, 5, .5, 1, (Step(2, .5, 8),)))
        self.pump(5)
        self.assertEqual(s.experiment.result, "completed")
        rows = [row for row in s.experiment.rows if row.get("force_fresh") == 1]
        self.assertGreater(len(rows), 1)
        self.assertTrue(all(row["node"] is None for row in rows))
        self.assertTrue(all(right["force_seq"] > left["force_seq"] for left, right in zip(rows, rows[1:])))
        s.toggle_force()
        self.pump(.1)
        self.assertFalse(s.force_is_fresh())

    def test_force_incomplete_sample_clears_live_value(self):
        s = self.session
        s.receive("FORCE fresh=1 seq=7 t_ms=25 fx=1 fy=2 fz=3 mx=-4 my=5 mz=6")
        self.assertTrue(s.force_is_fresh())
        self.assertEqual(s.force["mx"], -4)
        before = len(s.rows)
        s.receive("FORCE fresh=1 seq=7 t_ms=25 fx=1 fy=2 fz=3 mx=-4 my=5 mz=6")
        self.assertEqual(len(s.rows), before)
        s.receive("FORCE fresh=1 seq=8 t_ms=35 fx=4 fy=5 fz=6 mx=inf my=7")
        self.assertFalse(s.force_is_fresh())
        self.assertEqual(s.rows[-1]["force_fresh"], 0)
        self.assertNotIn("fx", s.rows[-1])

    def test_cable_units_staleness_and_stream_control(self):
        s = self.session
        line = "RING fresh=1 seq=42 t_ms=1000 ch1_raw=1000 ch2_raw=-500"
        s.receive(line)
        self.assertFalse(s.cable_is_fresh())
        s.toggle_cable()
        self.assertEqual(self.sent[-1], "RING STREAM ON")
        s.receive("RING STREAM ON")
        s.receive(line)
        self.assertTrue(s.cable_is_fresh())
        self.assertAlmostEqual(s.cable["cable_left_n"], 9.80665)
        self.assertAlmostEqual(s.cable["cable_right_n"], -4.903325)
        self.assertEqual(s.rows[-1]["cable_tick"], 1000)
        before = len(s.rows)
        s.receive(line)
        self.assertEqual(len(s.rows), before)

        s.receive("RING fresh=0")
        self.assertFalse(s.cable_is_fresh())
        self.assertEqual(s.rows[-1]["cable_fresh"], 0)
        self.assertNotIn("cable_left_n", s.rows[-1])
        s.receive("RING fresh=1 seq=43 t_ms=1100 ch1_raw=2000 ch2_raw=1")
        self.assertTrue(s.cable_is_fresh())
        self.now += .6
        s.poll(8)
        self.assertFalse(s.cable_is_fresh())
        self.assertEqual(s.rows[-1]["cable_fresh"], 0)
        s.receive("RING fresh=1 seq=44 t_ms=1200 ch1_raw=2000")
        self.assertFalse(s.cable_is_fresh())
        s.toggle_cable()
        self.assertEqual(self.sent[-1], "RING STREAM OFF")
        s.receive("RING STREAM OFF")
        s.receive(line)
        self.assertFalse(s.cable_is_fresh())

    def test_left_and_right_cable_samples_in_experiment(self):
        s = self.session
        s.toggle_cable()
        self.pump(.3)
        self.assertTrue(s.cable_is_fresh())
        s.start_experiment(Recipe(8, 5, .5, 1, (Step(2, .5, 8),)))
        self.pump(5)
        self.assertEqual(s.experiment.result, "completed")
        rows = [row for row in s.experiment.rows if row.get("cable_fresh") == 1]
        self.assertGreater(len(rows), 1)
        self.assertTrue(all(row["node"] is None and "cable_tick" in row for row in rows))
        self.assertTrue(all(row["cable_left_n"] > 0 and row["cable_right_n"] > 0 for row in rows))

    def test_displacement_reference_and_partial_calibration(self):
        s = self.session
        s.toggle_displacement()
        self.pump(.2)
        self.assertTrue(s.displacement_is_fresh())
        self.assertIsNone(s.displacement["disp_left_mm"])
        with self.assertRaisesRegex(ValueError, "先在机械"):
            s.set_displacement_reference("LEFT", 4)
        s.set_displacement_reference()
        self.pump(.35)
        self.assertEqual(s.displacement["disp_zero"], 1)
        s.set_displacement_reference("LEFT", 4)
        self.assertEqual(self.sent[-1], "DISP CAL RIGHT 4")
        self.pump(.1)
        self.assertEqual(s.displacement_notice, "左侧标定成功")
        self.assertIsNotNone(s.displacement["disp_left_mm"])
        self.assertIsNone(s.displacement["disp_right_mm"])
        s.set_displacement_reference("RIGHT", 4)
        self.assertEqual(self.sent[-1], "DISP CAL LEFT 4")
        self.pump(.12)
        self.assertEqual(s.displacement_notice, "右侧标定成功")
        self.assertIsNotNone(s.displacement["disp_right_mm"])
        self.demo.disp_stream = False
        self.pump(.55)
        self.assertFalse(s.displacement_is_fresh())
        unavailable = [row for row in s.rows if row.get("disp_fresh") == 0]
        self.assertTrue(unavailable)
        self.assertNotIn("disp_left_mm", unavailable[-1])
        s.receive("BUILD SIM")
        self.assertFalse(s.displacement_stream)

    def test_displacement_records_adc_and_mm_during_position_experiment(self):
        s = self.session
        s.receive("DISP STREAM ON")
        s.start_experiment(Recipe(8, 5, .5, 1, (Step(2, .5, 8),)))
        line = ("DISP fresh=1 seq=32 t_ms=1630 left_raw=100 right_raw=3900 "
                "left_mm=1.500 right_mm=-2.250 zero=1 errors=0 stream=ON")
        s.receive(line)
        s.receive(line)
        rows = [row for row in s.experiment.rows if row.get("disp_fresh") == 1]
        self.assertEqual(len(rows), 1)
        self.assertEqual((rows[0]["disp_left_mm"], rows[0]["disp_right_mm"]), (-2.25, 1.5))
        self.assertEqual((rows[0]["disp_left_raw"], rows[0]["disp_right_raw"]), (3900, 100))
        self.assertEqual(rows[0]["disp_tick"], 1630)
        with self.assertRaisesRegex(ValueError, "停止电机"):
            s.set_displacement_reference()
        s.receive("DISP fresh=0 state=ADC_PAIR_ERROR")
        self.assertFalse(s.displacement_is_fresh())
        self.assertEqual(s.experiment.rows[-1]["disp_fresh"], 0)

    def test_reserved_modes_do_not_start_motor(self):
        data = {"version": 1, "node": 8, "speed": 5, "tolerance": .5, "repeats": 1,
                "steps": [{"angle": 5, "dwell": 1, "timeout": 5}]}
        self.assertEqual(Recipe.read(data).mode, "position")
        before = len(self.sent)
        for mode in ("torque", "mit"):
            with self.subTest(mode=mode):
                with self.assertRaises(ValueError):
                    Recipe.read({**data, "mode": mode})
                with self.assertRaises(ValueError):
                    self.session.start_experiment(Recipe(8, 5, .5, 1, (Step(2, .5, 8),), mode=mode))
        self.assertEqual(len(self.sent), before)

    def test_target_ack_without_motion_times_out(self):
        self.session.start_experiment(Recipe(8, .2, .1, 2, (Step(5, .4, 1), Step(0, .4, 5))))
        self.pump(4)
        self.assertEqual(self.session.experiment.result, "failed")
        self.assertIn("X 8", self.sent)
        self.assertNotIn("POS 8 0", self.sent)

    def test_position_speed_uses_firmware_limit_and_preserves_legacy_default(self):
        s = self.session
        self.assertEqual(s.devices[8].max_position_speed, 45)
        with self.assertRaisesRegex(ValueError, "45 °/s"):
            s.command(8, "position", 46)
        self.assertNotIn(8, s.pending)
        s.command(8, "position", 45)
        self.pump(.8)
        self.assertIn("PVEL 8 45", self.sent)
        self.assertEqual(self.demo.axes[8].position_rpm, 7.5)
        self.assertEqual(s.confirmed[8], "position")

        legacy = decode("DEVICE STW id=8 bus=2 ratio=8 min_deg=-360 max_deg=360 max_rev_s=3")[2]
        self.assertEqual(legacy.default_position_speed, 22.5)
        self.assertEqual(legacy.max_position_speed, 22.5)

    def test_preset_can_use_speed_above_previous_cap(self):
        s = self.session
        self.assertFalse(s.experiment_active())
        with self.assertRaisesRegex(ValueError, "45 °/s"):
            s.start_experiment(Recipe(8, 45.1, .5, 1, (Step(5, .4, 8),)))
        s.start_experiment(Recipe(8, 35, .5, 1, (Step(5, .4, 8),)))
        self.pump(6)
        self.assertIn("PVEL 8 35", self.sent)
        self.assertEqual(s.experiment.result, "completed")

    def test_partial_device_list_retries_after_enabling_while_idle(self):
        sent = []
        session = Session(sent.append, clock=self.clock)
        modern = "DEVICE STW id=8 bus=2 ratio=8 min_deg=-360 max_deg=360 max_rev_s=3 pos_max_deg_s=45"
        session.receive(modern)
        session.receive("DEVICE LIST DONE count=2")
        self.assertEqual(session.position_speed_hint(session.devices[8]), "读取固件上限…")
        with self.assertRaisesRegex(ValueError, "未收到固件位置速度上限"):
            session._check_position_speed(session.devices[8], 45)

        session.receive("EMERGENCY STOP: NOT LATCHED")
        session.enable()
        session.receive("HOST WATCHDOG ON: 2000 MS")
        self.assertTrue(session.armed)
        self.now += 2.3
        session.poll(8)
        self.assertEqual(sent.count("NODES"), 2)
        self.assertEqual(session.position_speed_hint(session.devices[8]), "兼容 22.5 °/s")
        session.receive(modern)
        session.receive("DEVICE LIST DONE count=1")
        self.assertEqual(session.position_speed_hint(session.devices[8]), "上限 45 °/s")
        session._check_position_speed(session.devices[8], 45)

    def test_stop_during_motion_clears_experiment(self):
        s = self.session
        s.start_experiment(Recipe(8, 4, .5, 2, (Step(8, .4, 8), Step(-8, .4, 8))))
        self.pump(.9)
        s.stop_one(8)
        self.pump(2)
        self.assertEqual(s.experiment.result, "stopped")
        self.assertNotIn("POS 8 -8", self.sent)

    def test_imu_staleness_stops_required_recording(self):
        s = self.session
        s.toggle_imu()
        self.pump(.5)
        s.imu_zero()
        s.start_experiment(Recipe(8, 2, .5, 1, (Step(15, .5, 12),), require_imu=True))
        self.pump(.8)
        self.demo.imu_stream = False
        self.pump(2.5)
        self.assertEqual(s.experiment.result, "failed")
        self.assertIn("IMU", s.experiment.reason)

    def test_stw_sliding_coalesces_and_passes_through_zero(self):
        s = self.session
        s.command(8, "enable_speed")
        self.pump(.55)
        s.queue_speed(8, 1)
        s.queue_speed(8, 3)
        self.pump(.9)
        s.queue_speed(8, -3)
        self.pump(2)
        self.assertEqual([line for line in self.sent if line.startswith("VEL ")],
                         ["VEL 8 0", "VEL 8 0.4", "VEL 8 0", "VEL 8 -0.4"])

    def test_preload_speed_does_not_renew_jog_deadline(self):
        s = self.session
        self.pump(.8, 4)
        with self.assertRaisesRegex(ValueError, "0.2–10 s"):
            s.command(4, "speed", 5, 10.01)
        self.assertNotIn("M2006 SPEED 5", self.sent)
        s.command(4, "speed", 5, 10)
        deadline = s.jog[4]
        self.assertAlmostEqual(deadline - self.clock(), 10)
        self.pump(.35, 4)
        s.queue_speed(4, -5)
        self.pump(.5, 4)
        self.assertIn("M2006 SPEED -5", self.sent)
        self.assertEqual(s.jog[4], deadline)
        self.pump(8.9, 4)
        self.assertNotIn("M2006 STOP", self.sent)
        self.pump(.5, 4)
        self.assertIn("M2006 STOP", self.sent)
        self.assertNotIn(4, s.jog)
