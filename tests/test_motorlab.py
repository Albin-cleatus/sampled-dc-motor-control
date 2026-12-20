import math
from dataclasses import replace
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from motorlab.model import Motor, SpeedPI, design_pi
from motorlab.report import run_report
from motorlab.simulation import parameter_corners, simulate, tracking_profile


class MotorTests(unittest.TestCase):
    def test_analytical_equilibrium(self):
        motor = Motor()
        current, speed = motor.equilibrium(8.0, 0.06)
        self.assertAlmostEqual(motor.derivatives(current, speed, 8.0, 0.06)[0], 0, places=10)
        self.assertAlmostEqual(motor.derivatives(current, speed, 8.0, 0.06)[1], 0, places=10)
        # Independent transient integration converges to the analytical values.
        i, w = 0.0, 0.0
        for _ in range(4000):
            i, w = motor.advance(i, w, 8.0, 0.06, 0.00025)
        self.assertAlmostEqual(i, current, places=4)
        self.assertAlmostEqual(w, speed, places=3)

    def test_zero_input_equilibrium(self):
        rows = simulate(lambda _: (0.0, 0.0), duration_s=0.05)
        self.assertTrue(all(row.voltage_v == row.speed_rad_s == row.current_a == 0 for row in rows))

    def test_voltage_clamp_and_discrete_integrator(self):
        gains = design_pi(Motor())
        controller = SpeedPI(gains, 12, 0.001)
        voltage, raw = controller.update(300, 0)
        self.assertEqual(voltage, 12)
        self.assertAlmostEqual(raw, gains.kp * 300)
        expected = 0.001 * (gains.ki * 300 + gains.kaw * (voltage - raw))
        self.assertAlmostEqual(controller.integral_v, expected)
        plain = SpeedPI(replace(gains, kaw=0), 12, 0.001)
        plain.update(300, 0)
        self.assertGreater(plain.integral_v, controller.integral_v)
        negative = SpeedPI(gains, 12, 0.001)
        self.assertEqual(negative.update(-300, 0)[0], -12)

    def test_controller_invalid_updates_preserve_state(self):
        controller = SpeedPI(design_pi(Motor()), 12, 0.001)
        controller.update(110, 0)
        previous = controller.integral_v
        for reference, measurement in ((math.nan, 0), (0, math.inf),
                                       (-math.inf, 1), (1e308, -1e308)):
            with self.assertRaises(ValueError):
                controller.update(reference, measurement)
            self.assertEqual(controller.integral_v, previous)
        self.assertTrue(math.isfinite(controller.update(110, 1)[0]))

    def test_peak_current_includes_intermediate_plant_steps(self):
        gains = design_pi(Motor())
        substep_peak_detected = False
        for _, motor, supply in parameter_corners():
            rows = simulate(tracking_profile, motor=motor, gains=gains, supply_v=supply)
            peak = max(row.interval_peak_abs_current_a for row in rows)
            sampled_peak = max(abs(row.current_a) for row in rows)
            self.assertGreaterEqual(peak, sampled_peak)
            substep_peak_detected |= peak > sampled_peak
        self.assertTrue(substep_peak_detected)

    def test_step_refinement(self):
        coarse = simulate(tracking_profile, plant_substeps=4)
        fine = simulate(tracking_profile, plant_substeps=8)
        self.assertLess(max(abs(a.speed_rad_s - b.speed_rad_s) for a, b in zip(coarse, fine)), 0.001)
        self.assertLess(max(abs(a.current_a - b.current_a) for a, b in zip(coarse, fine)), 0.001)

    def test_input_validation(self):
        for invalid in (0, -1, math.nan, math.inf):
            with self.assertRaises(ValueError):
                Motor(resistance_ohm=invalid)
            with self.assertRaises(ValueError):
                simulate(tracking_profile, period_s=invalid)
        with self.assertRaises(ValueError):
            simulate(tracking_profile, duration_s=0.0015)

    def test_report_acceptance_and_reproducibility(self):
        with TemporaryDirectory() as temp:
            output = Path(temp)
            result = run_report(output)
            self.assertTrue(result["pass"])
            self.assertEqual(result["corners"]["tested"], 64)
            self.assertEqual(result["corners"]["passed"], 64)
            self.assertTrue(result["saturation"]["pass"])
            first = {path.name: path.read_bytes() for path in output.iterdir()}
            run_report(output)
            self.assertEqual(first, {path.name: path.read_bytes() for path in output.iterdir()})


if __name__ == "__main__":
    unittest.main()
