import unittest

from motorlab.model import Motor
from motorlab.reference import build_report, held_step, transition_matrix


class ExactReferenceTest(unittest.TestCase):
    def test_exact_step_and_independent_equilibrium(self):
        for motor in (Motor(), Motor(inductance_h=0.1, resistance_ohm=0.3)):
            with self.subTest(motor=motor):
                matrix = transition_matrix(motor, 0.001)
                equilibrium = motor.equilibrium(8.0, 0.06)
                self.assertEqual(transition_matrix(motor, 0), ((1.0, -0.0), (0.0, 1.0)))
                actual = held_step(motor, matrix, *equilibrium, 8.0, 0.06)
                for value, target in zip(actual, equilibrium):
                    self.assertAlmostEqual(value, target, places=11)
                current = speed = 0.0
                for _ in range(100):
                    current, speed = motor.advance(current, speed, 8.0, 0.06, 0.00001)
                actual = held_step(motor, matrix, 0, 0, 8.0, 0.06)
                self.assertAlmostEqual(actual[0], current, places=8)
                self.assertAlmostEqual(actual[1], speed, places=8)

    def test_exact_reference_all_tracking_corners(self):
        report = build_report()
        self.assertTrue(report["nominal"]["pass"])
        self.assertEqual(report["corner_count"], 64)
        self.assertEqual(report["corner_passed"], 64)
        self.assertTrue(report["pass"])


if __name__ == "__main__":
    unittest.main()
