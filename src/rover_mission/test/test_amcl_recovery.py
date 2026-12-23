"""Unit tests for AMCL covariance spike and convergence recovery helpers."""

from pathlib import Path
import sys
import unittest

_PKG_ROOT = Path(__file__).resolve().parents[1]
if str(_PKG_ROOT) not in sys.path:
    sys.path.insert(0, str(_PKG_ROOT))

from rover_mission.amcl_recovery import (  # noqa: E402
    covariance_metrics,
    is_covariance_converged,
    is_covariance_spiked,
)


class TestAmclRecovery(unittest.TestCase):
    def test_covariance_metrics_and_thresholds(self):
        cov = [0.0] * 36
        cov[0] = 0.05
        cov[7] = 0.04
        cov[35] = 0.02
        cxy, cyaw = covariance_metrics(cov)
        self.assertAlmostEqual(cxy, 0.09)
        self.assertAlmostEqual(cyaw, 0.02)
        self.assertFalse(is_covariance_spiked(cxy, cyaw))
        self.assertTrue(is_covariance_converged(cxy, cyaw))

        cov[0] = 0.80
        cxy, cyaw = covariance_metrics(cov)
        self.assertTrue(is_covariance_spiked(cxy, cyaw))
        self.assertFalse(is_covariance_converged(cxy, cyaw))

    def test_invalid_covariance_flags_spike(self):
        cov = [0.0] * 36
        cov[0] = float('nan')
        cxy, cyaw = covariance_metrics(cov)
        self.assertTrue(is_covariance_spiked(cxy, cyaw))


if __name__ == '__main__':
    unittest.main()
