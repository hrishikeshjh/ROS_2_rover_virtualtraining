"""Unit tests for the unified mission executive FSM."""

from pathlib import Path
import sys
import unittest

_PKG_ROOT = Path(__file__).resolve().parents[1]
if str(_PKG_ROOT) not in sys.path:
    sys.path.insert(0, str(_PKG_ROOT))

from rover_mission.mission_executive_core import (  # noqa: E402
    ExecutiveContext,
    MissionState,
    step_executive_fsm,
)


class TestMissionExecutiveFSM(unittest.TestCase):
    def test_full_preempt_dock_charge_resume_cycle(self):
        ctx = ExecutiveContext(current_wp_idx=2)
        self.assertEqual(step_executive_fsm(ctx, soc=0.80, total_waypoints=5, max_patrol_goals=4), MissionState.PATROL)
        self.assertEqual(step_executive_fsm(ctx, soc=0.15, total_waypoints=5, max_patrol_goals=4), MissionState.PREEMPT_LOW_BATTERY)
        self.assertEqual(ctx.saved_wp_idx, 2)
        self.assertEqual(step_executive_fsm(ctx, soc=0.15), MissionState.RETURN_TO_DOCK)
        self.assertEqual(step_executive_fsm(ctx, soc=0.15, nav_succeeded=True), MissionState.VISUAL_DOCK)
        self.assertEqual(step_executive_fsm(ctx, soc=0.15, tag_aligned=True), MissionState.CHARGING)
        self.assertEqual(step_executive_fsm(ctx, soc=0.50, charge_target=0.95), MissionState.CHARGING)
        self.assertEqual(step_executive_fsm(ctx, soc=0.96, charge_target=0.95, max_patrol_goals=4), MissionState.PATROL)
        self.assertEqual(ctx.current_wp_idx, 2)
        self.assertIsNone(ctx.saved_wp_idx)

    def test_completes_after_max_goals(self):
        ctx = ExecutiveContext()
        for _ in range(2):
            step_executive_fsm(ctx, soc=0.9, total_waypoints=5, max_patrol_goals=2, nav_succeeded=True)
        self.assertEqual(ctx.state, MissionState.COMPLETE)


if __name__ == '__main__':
    unittest.main()
