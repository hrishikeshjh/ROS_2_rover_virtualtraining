"""Unit tests for SE(2) ATE and RPE trajectory metrics."""

from pathlib import Path
import sys
import unittest

_PKG_ROOT = Path(__file__).resolve().parents[1]
if str(_PKG_ROOT) not in sys.path:
    sys.path.insert(0, str(_PKG_ROOT))

from rover_mission.ate_rpe_core import compute_ate_rpe  # noqa: E402


class TestAteRpe(unittest.TestCase):
    def test_zero_error_with_offset_origin(self):
        gt = [(i * 0.5, 0.0, 0.0) for i in range(15)]
        est = [(10.0 + i * 0.5, -5.0, 0.0) for i in range(15)]
        m = compute_ate_rpe(est, gt, rpe_step=5)
        self.assertAlmostEqual(m['ate_rmse_m'], 0.0, places=6)
        self.assertAlmostEqual(m['rpe_rmse_m'], 0.0, places=6)

    def test_constant_drift_detected(self):
        gt = [(float(i), 0.0, 0.0) for i in range(12)]
        est = [(float(i) * 1.05, 0.0, 0.0) for i in range(12)]
        m = compute_ate_rpe(est, gt, rpe_step=2)
        self.assertGreater(m['ate_rmse_m'], 0.2)
        self.assertAlmostEqual(m['rpe_rmse_m'], 0.10, places=3)


if __name__ == '__main__':
    unittest.main()
