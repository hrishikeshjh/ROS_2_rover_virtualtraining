"""Simple multi-robot fleet task dispatcher with closest-robot assignment and separation guard."""

import math
from typing import Dict, Iterable, Optional, Tuple


Point2D = Tuple[float, float]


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


def main() -> None:
    import time
    import rclpy
    from rclpy.node import Node
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from std_msgs.msg import String

    rclpy.init()
    node = Node('fleet_dispatcher')
    poses: Dict[str, Point2D] = {}
    status_pub = node.create_publisher(String, '/fleet_status', 10)
    cmd_pubs = {
        'rover_1': node.create_publisher(Twist, '/rover_1/cmd_vel', 10),
        'rover_2': node.create_publisher(Twist, '/rover_2/cmd_vel', 10),
    }

    for name in ('rover_1', 'rover_2'):
        def _make_cb(rname: str):
            def _cb(msg: Odometry) -> None:
                p = msg.pose.pose.position
                poses[rname] = (float(p.x), float(p.y))
            return _cb
        node.create_subscription(Odometry, f'/{name}/odom', _make_cb(name), 10)

    def _tick() -> None:
        if 'rover_1' in poses and 'rover_2' in poses:
            sep = math.hypot(poses['rover_1'][0] - poses['rover_2'][0], poses['rover_1'][1] - poses['rover_2'][1])
            safe = check_inter_robot_separation(poses['rover_1'], poses['rover_2'])
            m = String()
            m.data = f'sep={sep:.2f}m safe={safe}'
            status_pub.publish(m)
            if not safe:
                cmd_pubs['rover_2'].publish(Twist())

    node.create_timer(0.25, _tick)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        for pub in cmd_pubs.values():
            pub.publish(Twist())
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
