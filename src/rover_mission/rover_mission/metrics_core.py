"""Pure-Python mission metrics and geometry helpers for rover_mission."""

from dataclasses import dataclass, field
import csv
import json
import math
from pathlib import Path
from typing import Dict, Iterable, List, Optional, Sequence, Tuple


Point2D = Tuple[float, float]


def yaw_to_quaternion(yaw: float) -> Tuple[float, float, float, float]:
    """Convert planar yaw angle (rad) to quaternion (x, y, z, w)."""
    half = 0.5 * yaw
    return (0.0, 0.0, math.sin(half), math.cos(half))


def euclidean_distance_2d(p1: Point2D, p2: Point2D) -> float:
    """Compute Euclidean distance between two 2D points."""
    return math.hypot(p2[0] - p1[0], p2[1] - p1[1])


def compute_path_length(points: Sequence[Point2D]) -> float:
    """Compute cumulative arc length of a 2D polyline."""
    if len(points) < 2:
        return 0.0
    total = 0.0
    for idx in range(1, len(points)):
        total += euclidean_distance_2d(points[idx - 1], points[idx])
    return total


def compute_min_clearance(
    ranges: Iterable[float],
    range_min: float = 0.0,
    range_max: float = math.inf,
) -> Optional[float]:
    """Return the minimum finite LaserScan range strictly within bounds."""
    valid_min: Optional[float] = None
    for value in ranges:
        if not math.isfinite(value):
            continue
        if value <= range_min or value >= range_max:
            continue
        if valid_min is None or value < valid_min:
            valid_min = float(value)
    return valid_min


def compute_path_efficiency(
    actual_distance: float,
    reference_distance: float,
) -> Optional[float]:
    """Return ratio actual_distance / reference_distance, or None if undefined."""
    if reference_distance <= 1e-6 or not math.isfinite(reference_distance):
        return None
    if actual_distance < 0.0 or not math.isfinite(actual_distance):
        return None
    return actual_distance / reference_distance


@dataclass
class GoalRecord:
    """Metrics recorded for a single navigation goal attempt."""

    name: str
    succeeded: bool
    elapsed_s: float
    actual_distance_m: float
    planned_distance_m: float
    straight_line_m: float
    min_clearance_m: Optional[float]
    attempts: int = 1
    reason: str = ''

    def to_dict(self) -> Dict[str, object]:
        return {
            'name': self.name,
            'succeeded': self.succeeded,
            'elapsed_s': round(self.elapsed_s, 3),
            'actual_distance_m': round(self.actual_distance_m, 4),
            'planned_distance_m': round(self.planned_distance_m, 4),
            'straight_line_m': round(self.straight_line_m, 4),
            'path_efficiency': (
                round(eff, 4)
                if (eff := compute_path_efficiency(self.actual_distance_m, self.planned_distance_m)) is not None
                else None
            ),
            'min_clearance_m': (
                round(self.min_clearance_m, 4)
                if self.min_clearance_m is not None
                else None
            ),
            'attempts': self.attempts,
            'reason': self.reason,
        }


@dataclass
class MissionTracker:
    """Accumulates odometry, planned path, LaserScan clearance, and goal outcomes."""

    _last_odom: Optional[Point2D] = None
    _total_distance_m: float = 0.0
    _goal_start_distance_m: float = 0.0
    _goal_planned_m: float = 0.0
    _total_planned_m: float = 0.0
    _global_min_clearance_m: Optional[float] = None
    _goal_min_clearance_m: Optional[float] = None
    _total_elapsed_s: float = 0.0
    goals: List[GoalRecord] = field(default_factory=list)

    @property
    def total_distance_m(self) -> float:
        return self._total_distance_m

    @property
    def min_clearance_m(self) -> Optional[float]:
        return self._global_min_clearance_m

    def record_odom(self, x: float, y: float) -> None:
        """Update cumulative distance from an (x, y) odometry pose."""
        if not (math.isfinite(x) and math.isfinite(y)):
            return
        pos = (float(x), float(y))
        if self._last_odom is not None:
            step = euclidean_distance_2d(self._last_odom, pos)
            self._total_distance_m += step
        self._last_odom = pos

    def record_scan(
        self,
        ranges: Iterable[float],
        range_min: float = 0.0,
        range_max: float = math.inf,
    ) -> Optional[float]:
        """Record a LaserScan frame and update global and active-goal clearances."""
        scan_min = compute_min_clearance(ranges, range_min=range_min, range_max=range_max)
        if scan_min is not None:
            if self._global_min_clearance_m is None or scan_min < self._global_min_clearance_m:
                self._global_min_clearance_m = scan_min
            if self._goal_min_clearance_m is None or scan_min < self._goal_min_clearance_m:
                self._goal_min_clearance_m = scan_min
        return scan_min

    def record_plan(self, points: Sequence[Point2D]) -> float:
        """Record a global plan polyline, tracking the initial/longest active plan."""
        length = compute_path_length(points)
        if self._goal_planned_m <= 1e-6 and length > 0.0:
            self._goal_planned_m = length
        return length

    def start_goal(self) -> None:
        """Reset per-goal accumulators before sending a navigation goal."""
        self._goal_start_distance_m = self._total_distance_m
        self._goal_planned_m = 0.0
        self._goal_min_clearance_m = None

    def finish_goal(
        self,
        name: str,
        succeeded: bool,
        elapsed_s: float,
        straight_line_m: float = 0.0,
        attempts: int = 1,
        reason: str = '',
    ) -> GoalRecord:
        """Finalize and store metrics for the active navigation goal."""
        actual_goal_m = max(0.0, self._total_distance_m - self._goal_start_distance_m)
        planned_goal_m = self._goal_planned_m if self._goal_planned_m > 1e-6 else straight_line_m
        self._total_planned_m += planned_goal_m
        self._total_elapsed_s += max(0.0, elapsed_s)

        record = GoalRecord(
            name=name,
            succeeded=succeeded,
            elapsed_s=max(0.0, elapsed_s),
            actual_distance_m=actual_goal_m,
            planned_distance_m=planned_goal_m,
            straight_line_m=max(0.0, straight_line_m),
            min_clearance_m=self._goal_min_clearance_m,
            attempts=attempts,
            reason=reason,
        )
        self.goals.append(record)
        return record

    def summary(self) -> Dict[str, object]:
        """Return a JSON-serializable mission summary."""
        attempted = len(self.goals)
        succeeded = sum(1 for g in self.goals if g.succeeded)
        efficiency = compute_path_efficiency(self._total_distance_m, self._total_planned_m)
        return {
            'goals_attempted': attempted,
            'goals_succeeded': succeeded,
            'success_rate': round(succeeded / attempted, 4) if attempted > 0 else 0.0,
            'total_elapsed_s': round(self._total_elapsed_s, 3),
            'total_distance_m': round(self._total_distance_m, 4),
            'total_planned_distance_m': round(self._total_planned_m, 4),
            'path_efficiency': round(efficiency, 4) if efficiency is not None else None,
            'min_clearance_m': (
                round(self._global_min_clearance_m, 4)
                if self._global_min_clearance_m is not None
                else None
            ),
            'goals': [g.to_dict() for g in self.goals],
        }

    def export_json(self, output_path: Path) -> Path:
        """Write full mission summary as formatted JSON."""
        path = Path(output_path)
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(json.dumps(self.summary(), indent=2) + '\n', encoding='utf-8')
        return path

    def export_csv(self, output_path: Path) -> Path:
        """Write per-goal metrics as CSV."""
        path = Path(output_path)
        path.parent.mkdir(parents=True, exist_ok=True)
        fieldnames = [
            'name',
            'succeeded',
            'elapsed_s',
            'actual_distance_m',
            'planned_distance_m',
            'straight_line_m',
            'path_efficiency',
            'min_clearance_m',
            'attempts',
            'reason',
        ]
        with path.open('w', newline='', encoding='utf-8') as handle:
            writer = csv.DictWriter(handle, fieldnames=fieldnames)
            writer.writeheader()
            for goal in self.goals:
                writer.writerow(goal.to_dict())
        return path
