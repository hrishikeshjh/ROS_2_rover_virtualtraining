"""Pure-Python finite-state machine for unified patrol/battery/dock/resume missions."""

from dataclasses import dataclass
from enum import Enum
from typing import Optional


class MissionState(str, Enum):
    PATROL = 'PATROL'
    PREEMPT_LOW_BATTERY = 'PREEMPT_LOW_BATTERY'
    RETURN_TO_DOCK = 'RETURN_TO_DOCK'
    VISUAL_DOCK = 'VISUAL_DOCK'
    CHARGING = 'CHARGING'
    COMPLETE = 'COMPLETE'


@dataclass
class ExecutiveContext:
    state: MissionState = MissionState.PATROL
    current_wp_idx: int = 0
    saved_wp_idx: Optional[int] = None
    docked_once: bool = False
    completed_goals: int = 0


def step_executive_fsm(
    ctx: ExecutiveContext,
    *,
    soc: Optional[float],
    low_soc_threshold: float = 0.20,
    charge_target: float = 0.95,
    total_waypoints: int = 5,
    max_patrol_goals: int = 5,
    nav_succeeded: bool = False,
    tag_aligned: bool = False,
    allow_redock: bool = False,
) -> MissionState:
    """Advance the mission executive FSM by one deterministic decision step."""
    can_preempt = (not ctx.docked_once) or allow_redock
    if (
        ctx.state == MissionState.PATROL
        and can_preempt
        and soc is not None
        and soc <= low_soc_threshold
    ):
        ctx.saved_wp_idx = ctx.current_wp_idx
        ctx.state = MissionState.PREEMPT_LOW_BATTERY
        return ctx.state

    if ctx.state == MissionState.PREEMPT_LOW_BATTERY:
        ctx.state = MissionState.RETURN_TO_DOCK
        return ctx.state

    if ctx.state == MissionState.RETURN_TO_DOCK:
        if nav_succeeded:
            ctx.state = MissionState.VISUAL_DOCK
        return ctx.state

    if ctx.state == MissionState.VISUAL_DOCK:
        if tag_aligned:
            ctx.docked_once = True
            ctx.state = MissionState.CHARGING
        return ctx.state

    if ctx.state == MissionState.CHARGING:
        if soc is not None and soc >= charge_target:
            if ctx.saved_wp_idx is not None:
                ctx.current_wp_idx = ctx.saved_wp_idx
                ctx.saved_wp_idx = None
            ctx.state = MissionState.PATROL if ctx.completed_goals < max_patrol_goals else MissionState.COMPLETE
        return ctx.state

    if ctx.state == MissionState.PATROL and nav_succeeded:
        ctx.completed_goals += 1
        ctx.current_wp_idx = (ctx.current_wp_idx + 1) % max(1, total_waypoints)
        if ctx.completed_goals >= max_patrol_goals:
            ctx.state = MissionState.COMPLETE

    return ctx.state
