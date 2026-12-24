"""Multi-robot fleet task dispatcher with closest-robot assignment and separation guard.

Accepts JSON tasks on ``/fleet_task``, assigns idle rovers by closest world-frame distance,
drives each rover to its goal with a proportional heading controller over its namespaced
``/rover_X/cmd_vel``, and publishes JSON telemetry on ``/fleet_status``.

Task input (``std_msgs/String`` JSON) examples::

    {"tasks": [{"id": "r1_lane", "x": 3.0, "y": 0.0, "rover": "rover_1", "frame": "local"}]}
    {"tasks": [{"id": "aisle", "x": 0.0, "y": 3.5}, {"id": "bay", "x": 4.0, "y": 3.5}]}
    [{"x": 1.0, "y": 2.0}]
    {"x": 0.0, "y": 3.5}

``frame`` defaults to ``"world"`` (Gazebo world coordinates of the shared warehouse);
``"local"`` means the assigned rover's odometry frame (origin at its spawn pose, axes rotated
by the rover's spawn yaw). An optional ``"rover"`` pins a task to a specific robot.
"""

import argparse
from dataclasses import dataclass
import json
import math
import sys
from typing import Dict, Iterable, List, Optional, Sequence, Tuple

Point2D = Tuple[float, float]
RoverSpawn = Tuple[float, float, float]  # x, y, yaw


@dataclass(frozen=True)
class FleetTask:
    task_id: str
    x: float
    y: float
    frame: str = 'world'
    rover: Optional[str] = None


def assign_closest_rover(
    rover_positions: Dict[str, Point2D],
    busy_rovers: Iterable[str],
    goal_xy: Point2D,
) -> Optional[str]:
    """Return the name of the closest idle rover to ``goal_xy``, or None if all busy."""
    busy = set(busy_rovers)
    best_name: Optional[str] = None
    best_dist = math.inf
    for name, (rx, ry) in rover_positions.items():
        if name in busy:
            continue
        d = math.hypot(goal_xy[0] - rx, goal_xy[1] - ry)
        if d < best_dist:
            best_dist = d
            best_name = name
    return best_name


def check_inter_robot_separation(
    p1: Point2D,
    p2: Point2D,
    min_separation_m: float = 0.85,
) -> bool:
    """Return True when two robots maintain safe separation."""
    return math.hypot(p1[0] - p2[0], p1[1] - p2[1]) >= min_separation_m


def normalize_angle(angle: float) -> float:
    """Wrap an angle in radians to [-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))


def parse_fleet_task(raw: str) -> List[FleetTask]:
    """Parse a /fleet_task JSON payload into validated FleetTask entries."""
    data = json.loads(raw)
    if isinstance(data, dict) and 'tasks' in data:
        top_frame = str(data.get('frame', 'world'))
        items = data['tasks']
    elif isinstance(data, list):
        top_frame = 'world'
        items = data
    elif isinstance(data, dict):
        top_frame = str(data.get('frame', 'world'))
        items = [data]
    else:
        raise ValueError('fleet task payload must be a JSON object or list')
    if not isinstance(items, list) or not items:
        raise ValueError('fleet task payload requires at least one task')
    tasks: List[FleetTask] = []
    for idx, item in enumerate(items):
        if not isinstance(item, dict) or 'x' not in item or 'y' not in item:
            raise ValueError(f'task {idx} requires numeric x and y')
        x, y = float(item['x']), float(item['y'])
        if not (math.isfinite(x) and math.isfinite(y)):
            raise ValueError(f'task {idx} has non-finite coordinates')
        frame = str(item.get('frame', top_frame)).lower()
        if frame not in ('world', 'local'):
            raise ValueError(f"task {idx} has unsupported frame '{frame}'")
        rover = item.get('rover')
        if rover is not None:
            rover = str(rover)
        tasks.append(FleetTask(
            task_id=str(item.get('id', f'task_{idx + 1}')),
            x=x,
            y=y,
            frame=frame,
            rover=rover,
        ))
    return tasks


def _rotate(x: float, y: float, yaw: float) -> Point2D:
    c, s = math.cos(yaw), math.sin(yaw)
    return (c * x - s * y, s * x + c * y)


def odom_to_world(spawn: RoverSpawn, odom_xy: Point2D) -> Point2D:
    """Convert a rover-local odometry XY position into shared world coordinates."""
    rx, ry = _rotate(odom_xy[0], odom_xy[1], spawn[2])
    return (spawn[0] + rx, spawn[1] + ry)


def world_to_odom(spawn: RoverSpawn, world_xy: Point2D) -> Point2D:
    """Convert shared world XY coordinates into a rover-local odometry XY position."""
    dx, dy = world_xy[0] - spawn[0], world_xy[1] - spawn[1]
    return _rotate(dx, dy, -spawn[2])


def resolve_goal(task: FleetTask, spawn: RoverSpawn) -> Tuple[Point2D, Point2D]:
    """Return ``(goal_odom, goal_world)`` for a task assigned to a rover with ``spawn``."""
    if task.frame == 'local':
        goal_odom = (task.x, task.y)
        goal_world = odom_to_world(spawn, goal_odom)
    else:
        goal_world = (task.x, task.y)
        goal_odom = world_to_odom(spawn, goal_world)
    return goal_odom, goal_world


def _clamp(value: float, limit: float) -> float:
    return max(-limit, min(limit, value))


def compute_goal_twist(
    pose_xy: Point2D,
    yaw: float,
    goal_xy: Point2D,
    *,
    goal_tol_m: float = 0.22,
    k_linear: float = 0.55,
    k_angular: float = 1.6,
    max_linear: float = 0.35,
    max_angular: float = 0.9,
    align_threshold_rad: float = 0.55,
) -> Tuple[float, float, bool]:
    """Proportional go-to-goal controller. Returns ``(linear_x, angular_z, at_goal)``."""
    dx, dy = goal_xy[0] - pose_xy[0], goal_xy[1] - pose_xy[1]
    dist = math.hypot(dx, dy)
    if dist <= goal_tol_m:
        return 0.0, 0.0, True
    heading_err = normalize_angle(math.atan2(dy, dx) - yaw)
    angular = _clamp(k_angular * heading_err, max_angular)
    if abs(heading_err) > align_threshold_rad:
        return 0.0, angular, False
    linear = _clamp(k_linear * dist * max(0.0, math.cos(heading_err)), max_linear)
    return linear, angular, False


def apply_separation_guard(
    cmds: Dict[str, Tuple[float, float]],
    poses: Dict[str, Point2D],
    min_separation_m: float = 0.85,
) -> Tuple[Dict[str, Tuple[float, float]], bool]:
    """Zero commands for any rovers violating minimum separation. Returns ``(cmd, safe)``."""
    guarded = dict(cmds)
    names = sorted(n for n in poses if n in guarded)
    safe = True
    for i, a in enumerate(names):
        for b in names[i + 1:]:
            if not check_inter_robot_separation(poses[a], poses[b], min_separation_m):
                safe = False
                guarded[a] = (0.0, 0.0)
                guarded[b] = (0.0, 0.0)
    return guarded, safe


def min_pair_separation(poses: Dict[str, Point2D]) -> Optional[float]:
    """Return minimum inter-robot distance, or None when fewer than two poses exist."""
    points = list(poses.values())
    if len(points) < 2:
        return None
    dists = [
        math.hypot(points[i][0] - points[j][0], points[i][1] - points[j][1])
        for i in range(len(points))
        for j in range(i + 1, len(points))
    ]
    return min(dists)


def parse_rover_spawns(entries: Sequence[str]) -> Dict[str, RoverSpawn]:
    """Parse ``--spawn rover_1:-6.5,-4.5,0.0`` arguments."""
    spawns: Dict[str, RoverSpawn] = {}
    for entry in entries:
        name, _, values = entry.partition(':')
        parts = [p.strip() for p in values.split(',')]
        if not name or len(parts) != 3:
            raise ValueError(f"Invalid --spawn '{entry}'; expected name:x,y,yaw")
        spawns[name] = (float(parts[0]), float(parts[1]), float(parts[2]))
    return spawns


def main(argv=None) -> int:
    import rclpy
    from rclpy.node import Node
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from std_msgs.msg import String

    raw = sys.argv[1:] if argv is None else list(argv)
    parser = argparse.ArgumentParser(description='Multi-robot fleet task dispatcher.')
    parser.add_argument(
        '--spawn',
        action='append',
        default=[],
        help='Rover spawn pose as name:x,y,yaw (repeatable; defaults to warehouse dual-rover poses).',
    )
    parser.add_argument('--min-separation', type=float, default=0.85)
    parser.add_argument('--goal-tol', type=float, default=0.22)
    parser.add_argument('--max-linear', type=float, default=0.35)
    parser.add_argument('--max-angular', type=float, default=0.9)
    parser.add_argument('--use-sim-time', action=argparse.BooleanOptionalAction, default=True)
    args = parser.parse_args(rclpy.utilities.remove_ros_args(args=raw))

    spawns = parse_rover_spawns(args.spawn) if args.spawn else {
        'rover_1': (-6.5, -4.5, 0.0),
        'rover_2': (6.5, 5.0, 3.14159),
    }
    rover_names = list(spawns.keys())

    rclpy.init(args=raw)
    node = Node('fleet_dispatcher')
    node.set_parameters([rclpy.parameter.Parameter('use_sim_time', rclpy.Parameter.Type.BOOL, args.use_sim_time)])

    poses_odom: Dict[str, Tuple[float, float, float]] = {}
    active: Dict[str, Dict[str, object]] = {}
    pending: List[FleetTask] = []
    completed: List[Dict[str, object]] = []
    last_safe = True
    last_sep: Optional[float] = None
    status_pub = node.create_publisher(String, '/fleet_status', 10)
    cmd_pubs = {name: node.create_publisher(Twist, f'/{name}/cmd_vel', 10) for name in rover_names}

    def _publish_status(event: str = 'telemetry') -> None:
        rovers = {}
        for name in rover_names:
            if name not in poses_odom:
                continue
            ox, oy, oyaw = poses_odom[name]
            wx, wy = odom_to_world(spawns[name], (ox, oy))
            entry: Dict[str, object] = {
                'x': round(wx, 3),
                'y': round(wy, 3),
                'odom_x': round(ox, 3),
                'odom_y': round(oy, 3),
                'odom_yaw': round(oyaw, 3),
                'busy': name in active,
            }
            if name in active:
                entry['task_id'] = active[name]['task'].task_id
                entry['goal_x'] = round(active[name]['goal_world'][0], 3)
                entry['goal_y'] = round(active[name]['goal_world'][1], 3)
            rovers[name] = entry
        status = {
            'event': event,
            'safe': last_safe,
            'min_separation_m': round(last_sep, 3) if last_sep is not None else None,
            'pending': len(pending),
            'active': {name: str(goal['task'].task_id) for name, goal in active.items()},
            'completed': list(completed),
            'rovers': rovers,
        }
        msg = String()
        msg.data = json.dumps(status, sort_keys=True)
        status_pub.publish(msg)

    for name in rover_names:
        def _mk_cb(rname: str):
            def _cb(msg: Odometry) -> None:
                p = msg.pose.pose.position
                q = msg.pose.pose.orientation
                yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
                poses_odom[rname] = (float(p.x), float(p.y), yaw)
            return _cb
        node.create_subscription(Odometry, f'/{name}/odom', _mk_cb(name), 10)

    def _world_poses() -> Dict[str, Point2D]:
        return {name: odom_to_world(spawns[name], (p[0], p[1])) for name, p in poses_odom.items()}

    def _assign_pending() -> None:
        progress = True
        while pending and progress:
            progress = False
            world_poses = _world_poses()
            idle = {name: pos for name, pos in world_poses.items() if name not in active}
            for idx, task in enumerate(pending):
                if task.rover is not None:
                    if task.rover not in idle:
                        continue  # pinned rover is busy (or has no odometry yet)
                    chosen = task.rover
                else:
                    if task.frame == 'local':
                        continue  # local-frame tasks must pin their rover
                    chosen = assign_closest_rover(idle, [], (task.x, task.y))
                    if chosen is None:
                        continue
                pending.pop(idx)
                goal_odom, goal_world = resolve_goal(task, spawns[chosen])
                active[chosen] = {'task': task, 'goal_odom': goal_odom, 'goal_world': goal_world}
                node.get_logger().info(
                    f"Assigned {task.task_id} to {chosen} (world goal {goal_world[0]:.2f}, {goal_world[1]:.2f})"
                )
                _publish_status('assigned')
                progress = True
                break

    def _task_cb(msg: String) -> None:
        nonlocal pending
        try:
            tasks = parse_fleet_task(msg.data)
        except (ValueError, json.JSONDecodeError) as exc:
            node.get_logger().warn(f'Rejected /fleet_task payload: {exc}')
            _publish_status('rejected')
            return
        for task in tasks:
            if task.rover is not None and task.rover not in spawns:
                node.get_logger().warn(f"Task {task.task_id} targets unknown rover '{task.rover}'")
                _publish_status('rejected')
                return
        pending.extend(tasks)
        node.get_logger().info(f'Queued {len(tasks)} task(s); pending={len(pending)}')
        _assign_pending()

    node.create_subscription(String, '/fleet_task', _task_cb, 10)

    last_status_t = 0.0

    def _tick() -> None:
        nonlocal last_safe, last_sep, last_status_t
        _assign_pending()
        cmds: Dict[str, Tuple[float, float]] = {name: (0.0, 0.0) for name in rover_names}
        for name in list(active.keys()):
            if name not in poses_odom:
                continue
            ox, oy, oyaw = poses_odom[name]
            goal = active[name]
            lin, ang, at_goal = compute_goal_twist(
                (ox, oy), oyaw, goal['goal_odom'],
                goal_tol_m=args.goal_tol,
                max_linear=args.max_linear,
                max_angular=args.max_angular,
            )
            if at_goal:
                wx, wy = odom_to_world(spawns[name], (ox, oy))
                task = goal['task']
                completed.append({
                    'task_id': task.task_id,
                    'rover': name,
                    'x': round(wx, 3),
                    'y': round(wy, 3),
                })
                node.get_logger().info(f"Completed {task.task_id} with {name} at ({wx:.2f}, {wy:.2f})")
                del active[name]
                _publish_status('completed')
                _assign_pending()
                continue
            cmds[name] = (lin, ang)

        world_poses = _world_poses()
        last_sep = min_pair_separation(world_poses)
        cmds, last_safe = apply_separation_guard(cmds, world_poses, args.min_separation)
        for name in rover_names:
            lin, ang = cmds[name]
            tw = Twist()
            tw.linear.x = float(lin)
            tw.angular.z = float(ang)
            cmd_pubs[name].publish(tw)

        now = node.get_clock().now().nanoseconds * 1e-9
        if now - last_status_t >= 0.5:
            last_status_t = now
            _publish_status('telemetry')

    timer = node.create_timer(0.05, _tick)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        timer.cancel()
        for pub in cmd_pubs.values():
            pub.publish(Twist())
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
