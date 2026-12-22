"""Pure-Python helpers for frontier exploration, battery docking, and person safety."""

from collections import deque
import math
from typing import Iterable, List, Optional, Sequence, Tuple


Point2D = Tuple[float, float]
Frontier = Tuple[float, float, int]  # (world_x, world_y, cell_count)


def find_frontiers(
    grid: Sequence[int],
    width: int,
    height: int,
    resolution: float,
    origin_x: float,
    origin_y: float,
    min_cells: int = 4,
    obstacle_clearance_cells: int = 3,
    occupied_thresh: int = 65,
) -> List[Frontier]:
    """Find connected frontier clusters (free cells adjacent to unknown cells).

    Cells within ``obstacle_clearance_cells`` of any occupied cell are excluded
    so returned centroids stay comfortably navigable.
    """
    if width <= 0 or height <= 0 or len(grid) != width * height or resolution <= 0.0:
        return []

    def idx(gx: int, gy: int) -> int:
        return gy * width + gx

    # Mark cells too close to obstacles so frontiers remain safe Nav2 goals.
    blocked = bytearray(width * height)
    r = max(0, obstacle_clearance_cells)
    for gy in range(height):
        row = gy * width
        for gx in range(width):
            if grid[row + gx] >= occupied_thresh:
                y0, y1 = max(0, gy - r), min(height - 1, gy + r)
                x0, x1 = max(0, gx - r), min(width - 1, gx + r)
                for ny in range(y0, y1 + 1):
                    nrow = ny * width
                    for nx in range(x0, x1 + 1):
                        blocked[nrow + nx] = 1

    is_frontier = bytearray(width * height)
    for gy in range(1, height - 1):
        row = gy * width
        for gx in range(1, width - 1):
            i = row + gx
            if grid[i] != 0 or blocked[i]:
                continue
            if (
                grid[i - 1] == -1
                or grid[i + 1] == -1
                or grid[i - width] == -1
                or grid[i + width] == -1
            ):
                is_frontier[i] = 1

    visited = bytearray(width * height)
    frontiers: List[Frontier] = []
    neighbors = (-1, 0), (1, 0), (0, -1), (0, 1), (-1, -1), (1, -1), (-1, 1), (1, 1)

    for gy in range(1, height - 1):
        for gx in range(1, width - 1):
            start = idx(gx, gy)
            if not is_frontier[start] or visited[start]:
                continue
            q = deque([(gx, gy)])
            visited[start] = 1
            sum_x = 0.0
            sum_y = 0.0
            count = 0
            while q:
                cx, cy = q.popleft()
                sum_x += cx
                sum_y += cy
                count += 1
                for dx, dy in neighbors:
                    nx, ny = cx + dx, cy + dy
                    if 0 < nx < width - 1 and 0 < ny < height - 1:
                        ni = idx(nx, ny)
                        if is_frontier[ni] and not visited[ni]:
                            visited[ni] = 1
                            q.append((nx, ny))
            if count >= min_cells:
                mx = origin_x + ((sum_x / count) + 0.5) * resolution
                my = origin_y + ((sum_y / count) + 0.5) * resolution
                frontiers.append((mx, my, count))

    return frontiers


def select_best_frontier(
    frontiers: Sequence[Frontier],
    robot_xy: Point2D,
    blacklisted: Iterable[Point2D] = (),
    blacklist_radius: float = 0.65,
    min_distance: float = 0.45,
) -> Optional[Frontier]:
    """Select the highest-utility frontier balancing cluster size and distance."""
    bl = list(blacklisted)
    best: Optional[Frontier] = None
    best_score = -1.0
    for fx, fy, size in frontiers:
        if any(math.hypot(fx - bx, fy - by) < blacklist_radius for bx, by in bl):
            continue
        dist = math.hypot(fx - robot_xy[0], fy - robot_xy[1])
        if dist < min_distance:
            continue
        score = float(size) / (dist + 0.5)
        if score > best_score:
            best_score = score
            best = (fx, fy, size)
    return best


def battery_should_dock(soc_fraction: float, low_threshold: float = 0.20) -> bool:
    """Return True when battery state-of-charge fraction is valid and below threshold."""
    if not math.isfinite(soc_fraction):
        return False
    return 0.0 <= soc_fraction <= low_threshold


def compute_person_safety_factor(
    min_person_dist_m: Optional[float],
    stop_dist_m: float = 0.55,
    slow_dist_m: float = 1.80,
) -> float:
    """Map nearest detected pedestrian distance (m) to speed scale in [0.0, 1.0]."""
    if min_person_dist_m is None or not math.isfinite(min_person_dist_m):
        return 1.0
    if min_person_dist_m <= stop_dist_m:
        return 0.0
    if min_person_dist_m >= slow_dist_m:
        return 1.0
    span = max(1e-6, slow_dist_m - stop_dist_m)
    return (min_person_dist_m - stop_dist_m) / span
