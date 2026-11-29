"""Pure navigation math for SKY-SCAN (no ROS imports -> unit-testable).

Obstacle avoidance = "best free heading":
  1. Turn the lidar scan into obstacle points relative to the drone, in the
     world-aligned frame (rotate by yaw).
  2. For each candidate heading, measure how far the drone could fly along it
     before a point enters a corridor as wide as the drone plus a margin.
  3. Pick the heading closest to the goal direction that is free far enough
     (or free all the way to the goal). Speed scales with free distance.
"""
import math
from dataclasses import dataclass
from typing import List, Optional, Sequence, Tuple

Point = Tuple[float, float]


@dataclass(frozen=True)
class AvoidParams:
    half_width: float = 0.66        # drone radius + safety margin (m)
    lookahead: float = 2.0          # free space beyond this does not score higher (m)
    candidates: int = 72            # headings tested (every 5 deg)
    max_speed: float = 0.6          # m/s
    slow_dist: float = 1.5          # start slowing when free distance < this
    stop_dist: float = 0.45         # free distance at which forward speed is 0
    repulse_dist: float = 0.75      # push away from points closer than this
    repulse_gain: float = 0.6
    turn_penalty: float = 0.15      # discourages flip-flopping heading
    openness_weight: float = 1.0    # value of open space vs. pointing at the goal
                                    # (raised temporarily to escape local minima)


@dataclass(frozen=True)
class Command:
    vx: float           # world-frame velocity (m/s)
    vy: float
    heading: float      # chosen travel heading (rad, world)
    free_dist: float    # free distance along heading (m)
    blocked: bool       # no acceptable heading was found


def wrap_angle(a: float) -> float:
    """Wrap angle to (-pi, pi]."""
    return math.atan2(math.sin(a), math.cos(a))


def scan_to_points(ranges: Sequence[float], angle_min: float, angle_inc: float,
                   range_min: float, range_max: float, yaw: float) -> List[Point]:
    """Lidar ranges -> obstacle points relative to the drone, world-aligned."""
    pts: List[Point] = []
    for i, r in enumerate(ranges):
        if not math.isfinite(r) or r < range_min or r >= range_max:
            continue
        a = yaw + angle_min + i * angle_inc
        pts.append((r * math.cos(a), r * math.sin(a)))
    return pts


def free_distance(points: Sequence[Point], heading: float, half_width: float,
                  max_dist: float = 10.0) -> float:
    """Distance the drone can travel along `heading` before its corridor hits a point."""
    c, s = math.cos(heading), math.sin(heading)
    best = max_dist
    for px, py in points:
        along = px * c + py * s
        if along <= 0.0:
            continue
        lateral = abs(-px * s + py * c)
        if lateral < half_width:
            # first contact: circle of radius half_width touching the point
            hit = along - math.sqrt(half_width * half_width - lateral * lateral)
            best = min(best, max(hit, 0.0))
    return best


def nearest(points: Sequence[Point]) -> Tuple[float, Point]:
    """Distance to and position of the closest obstacle point."""
    if not points:
        return math.inf, (0.0, 0.0)
    p = min(points, key=lambda q: q[0] * q[0] + q[1] * q[1])
    return math.hypot(p[0], p[1]), p


MIN_FREE_FRACTION = 0.3     # a heading needs >= 30 % of lookahead free to be usable


def choose_heading(points: Sequence[Point], goal: Point, prev_heading: Optional[float],
                   p: AvoidParams) -> Tuple[Optional[float], float]:
    """Return the best (heading, free_distance), or (None, 0) if every heading is blocked.

    score = cos(angle to goal) + openness_weight * min(free, lookahead) / lookahead
    so the drone points at the goal when it can, bends away early from obstacles ahead,
    and still squeezes out of tight pockets where nothing is free for the full lookahead.
    """
    goal_dist = math.hypot(goal[0], goal[1])
    goal_dir = math.atan2(goal[1], goal[0])
    need = min(p.lookahead * MIN_FREE_FRACTION, goal_dist)
    best_h, best_score, best_free = None, -math.inf, 0.0
    for k in range(p.candidates):
        h = wrap_angle(goal_dir + (2 * math.pi * k) / p.candidates)
        free = free_distance(points, h, p.half_width)
        if free < need:
            continue
        reach = min(free, p.lookahead, max(goal_dist, 1e-6))
        score = (math.cos(wrap_angle(h - goal_dir))
                 + p.openness_weight * reach / min(p.lookahead, max(goal_dist, 1e-6)))
        if prev_heading is not None:
            score -= p.turn_penalty * abs(wrap_angle(h - prev_heading)) / math.pi
        if score > best_score:
            best_h, best_score, best_free = h, score, free
    return best_h, best_free


def avoid_command(points: Sequence[Point], goal: Point, prev_heading: Optional[float],
                  p: AvoidParams = AvoidParams()) -> Command:
    """Velocity command (world frame) toward `goal` (relative vector) avoiding `points`."""
    goal_dist = math.hypot(goal[0], goal[1])
    heading, free = choose_heading(points, goal, prev_heading, p)
    near_d, near_p = nearest(points)

    if heading is None:
        # Boxed in: back away from the nearest obstacle slowly.
        if math.isfinite(near_d) and near_d > 1e-6:
            return Command(-near_p[0] / near_d * 0.2, -near_p[1] / near_d * 0.2,
                           math.atan2(-near_p[1], -near_p[0]), 0.0, True)
        return Command(0.0, 0.0, prev_heading or 0.0, 0.0, True)

    speed = min(p.max_speed, 0.8 * goal_dist)
    room = min(free, goal_dist + p.stop_dist)
    if room < p.slow_dist:
        speed *= max(0.0, (room - p.stop_dist) / (p.slow_dist - p.stop_dist))
    speed = max(speed, min(0.15, 0.8 * goal_dist))   # never stall when a path exists
    vx, vy = speed * math.cos(heading), speed * math.sin(heading)

    if near_d < p.repulse_dist:
        push = p.repulse_gain * (p.repulse_dist - near_d) / p.repulse_dist
        vx -= push * near_p[0] / near_d
        vy -= push * near_p[1] / near_d

    return Command(vx, vy, heading, free, False)


def world_to_heading_frame(vx: float, vy: float, yaw: float) -> Tuple[float, float]:
    """Rotate a world-frame velocity into the yaw-aligned body frame."""
    c, s = math.cos(yaw), math.sin(yaw)
    return c * vx + s * vy, -s * vx + c * vy


def clamp(v: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, v))


def yaw_from_quaternion(x: float, y: float, z: float, w: float) -> float:
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
