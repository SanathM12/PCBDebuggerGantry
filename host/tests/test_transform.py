import math
import random
import unittest

from pcbdebugger.transform import BoardTransform, fit_transform


class FitTransformTest(unittest.TestCase):
    def setUp(self):
        self.truth = BoardTransform(rotation_deg=7.5, offset_x=40.0, offset_y=-80.0, mirror_y=True)
        self.board = [(120.0, 85.0), (160.0, 110.0), (130.0, 120.0)]

    def machine(self, transform, points, noise=0.0):
        rng = random.Random(1)
        return [tuple(v + rng.uniform(-noise, noise) for v in transform.to_machine(*p))
                for p in points]

    def test_two_points_recover_rigid_transform(self):
        fit = fit_transform(self.board[:2], self.machine(self.truth, self.board[:2]))
        self.assertAlmostEqual(fit.transform.rotation_deg, 7.5, places=9)
        self.assertAlmostEqual(fit.natural_scale, 1.0, places=9)
        far = (200.0, 40.0)
        self.assertLess(math.dist(fit.transform.to_machine(*far), self.truth.to_machine(*far)), 1e-9)

    def test_three_points_detect_unmirrored_board(self):
        truth = BoardTransform(-30.0, 10.0, 20.0, mirror_y=False)
        fit = fit_transform(self.board, self.machine(truth, self.board), mirror_y=True)
        self.assertFalse(fit.transform.mirror_y)
        self.assertTrue(fit.mirror_detected)
        self.assertLess(fit.max_residual, 1e-9)

    def test_jog_noise_gives_small_residuals(self):
        fit = fit_transform(self.board, self.machine(self.truth, self.board, noise=0.025))
        self.assertTrue(fit.transform.mirror_y)
        self.assertLess(fit.max_residual, 0.06)

    def test_scale_mismatch_is_reported_not_applied(self):
        machine = [(x * 1.05, y * 1.05) for x, y in self.machine(self.truth, self.board[:2])]
        fit = fit_transform(self.board[:2], machine)
        self.assertAlmostEqual(fit.natural_scale, 1.05, places=6)
        self.assertEqual(fit.transform.scale, 1.0)

    def test_coincident_fiducials_are_rejected(self):
        with self.assertRaises(ValueError):
            fit_transform([(1.0, 1.0), (1.0, 1.0)], [(0.0, 0.0), (1.0, 0.0)])


if __name__ == "__main__":
    unittest.main()
