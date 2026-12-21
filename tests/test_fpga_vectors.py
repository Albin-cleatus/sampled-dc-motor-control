import unittest
from motorlab import fpga_vectors as model


class FixedPointOracleTests(unittest.TestCase):
    def test_nominal_coefficients_and_zero(self):
        self.assertEqual(model.coefficient_values(), (143655, 2860, 31457))
        self.assertEqual(model.step(0, 0, 0), (0, 0))

    def test_rails_sign_and_back_calculation(self):
        positive = model.step(300 * model.S, 0, 0)
        negative = model.step(-300 * model.S, 0, 0)
        self.assertEqual(positive[0], model.VMAX)
        self.assertEqual(negative[0], -model.VMAX)
        # With an unreachable +300 rad/s command, the integral must initially fall.
        self.assertLess(positive[1], 0)
        self.assertGreater(negative[1], 0)
        self.assertLessEqual(abs(positive[1] + negative[1]), 1)

    def test_vector_records(self):
        data, _ = model.generate()
        words = [int(line, 16) for line in data.splitlines()]
        self.assertEqual(len(words), 4096)
        self.assertTrue(all((word >> 109) == 1 for word in words))
        self.assertEqual([i for i, word in enumerate(words) if (word >> 108) & 1],
                         [0, 2200, 3800])


if __name__ == "__main__":
    unittest.main()
