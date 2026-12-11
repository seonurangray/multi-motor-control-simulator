import json
import os
from pathlib import Path
import subprocess
import unittest


ROOT = Path(__file__).resolve().parents[1]
BINARY = Path(os.environ.get("MOTOR_SIM_BINARY", ROOT / "build" / "motor-sim"))


def simulate(*args):
    output = subprocess.check_output([str(BINARY), *args], text=True)
    return json.loads(output)


class SimulatorTests(unittest.TestCase):
    def test_dc_tracks_a_speed_step_and_repeats(self):
        args = ("--motor", "dc", "--target", "600")
        result = simulate(*args)
        samples = result["samples"]
        self.assertEqual(len(samples), 301)
        self.assertEqual(samples[0]["speed_rpm"], 0)
        self.assertEqual(samples[24]["target"], 0)
        self.assertEqual(samples[25]["target"], 600)
        self.assertTrue(all(abs(s["speed_rpm"] - 600) < 30 for s in samples[-50:]))
        self.assertTrue(all(abs(s["drive_voltage_v"]) <= 24 for s in samples))
        self.assertEqual(result, simulate(*args))

    def test_invalid_or_nonfinite_input_is_rejected(self):
        for args in (("--motor", "invalid"), ("--target", "nan"), ("--duration", "16"),
                     ("--target", "9999"), ("--unknown", "1")):
            with self.subTest(args=args):
                run = subprocess.run([str(BINARY), *args], capture_output=True, text=True)
                self.assertNotEqual(run.returncode, 0)
                self.assertEqual(run.stdout, "")
                self.assertTrue(run.stderr.strip())

    def test_stepper_reaches_positions_in_both_directions(self):
        for goal in (-90, 90):
            with self.subTest(goal=goal):
                result = simulate("--motor", "stepper", "--target", str(goal))
                samples = result["samples"]
                self.assertAlmostEqual(samples[-1]["position_deg"], goal, delta=0.3)
                self.assertEqual(result["config"]["microsteps"], 16)
                self.assertGreater(max(abs(s["phase_current_a"][1]) for s in samples), 1.0)

    def test_bldc_tracks_speed_with_d_axis_current_near_zero(self):
        for goal in (-600, 600):
            with self.subTest(goal=goal):
                result = simulate("--motor", "bldc", "--target", str(goal))
                samples = result["samples"]
                self.assertTrue(all(abs(s["speed_rpm"] - goal) < 30 for s in samples[-50:]))
                self.assertTrue(all(abs(s["dq_current_a"][0]) < 0.12 for s in samples[-50:]))
                self.assertTrue(all(len(s["phase_current_a"]) == 3 for s in samples))

    def test_virtual_transports_deliver_the_same_target(self):
        can = simulate("--target", "-345.125", "--transport", "can")
        rs485 = simulate("--target", "-345.125", "--transport", "rs485")
        self.assertEqual(can["samples"], rs485["samples"])
        self.assertEqual(can["samples"][25]["target"], -345.125)
        for result in (can, rs485):
            self.assertEqual([e["kind"] for e in result["events"]], ["command", "ack"])
        self.assertEqual(can["events"][0]["frame_id"], 0x120)
        self.assertIsNone(rs485["events"][0]["frame_id"])

    def test_faults_latch_and_cut_drive_for_each_motor(self):
        for motor in ("dc", "stepper", "bldc"):
            for fault in ("overcurrent", "overvoltage"):
                with self.subTest(motor=motor, fault=fault):
                    result = simulate("--motor", motor, "--scenario", fault)
                    trip = next(e for e in result["events"] if e["kind"] == "fault")
                    self.assertEqual(trip["detail"], fault)
                    after_trip = [s for s in result["samples"] if s["time_s"] >= trip["time_s"]]
                    self.assertTrue(after_trip)
                    self.assertTrue(all(not s["drive_enabled"] and s["drive_voltage_v"] == 0
                                        for s in after_trip))

    def test_explicit_reset_releases_latch_after_fault_clears(self):
        result = simulate("--scenario", "overcurrent", "--reset")
        self.assertIn("reset", [e["kind"] for e in result["events"]])
        self.assertFalse(result["samples"][200]["drive_enabled"])
        self.assertTrue(result["samples"][-1]["drive_enabled"])
        self.assertAlmostEqual(result["samples"][-1]["speed_rpm"], 600, delta=30)
