import math

from sky_scan.nav_math import (AvoidParams, avoid_command, choose_heading, free_distance,
                               scan_to_points, world_to_heading_frame, wrap_angle,
                               yaw_from_quaternion)


def wall(x, y0, y1, step=0.05):
    """Points of a wall segment at constant x."""
    n = int((y1 - y0) / step) + 1
    return [(x, y0 + i * step) for i in range(n)]


def test_wrap_angle():
    assert math.isclose(wrap_angle(3 * math.pi), math.pi, abs_tol=1e-9) or \
        math.isclose(wrap_angle(3 * math.pi), -math.pi, abs_tol=1e-9)
    assert math.isclose(wrap_angle(-0.5), -0.5)


def test_scan_to_points_drops_invalid_and_rotates_by_yaw():
    pts = scan_to_points([1.0, float('inf'), 0.01, 2.0], 0.0, math.pi / 2, 0.1, 10.0,
                         yaw=math.pi / 2)
    assert len(pts) == 2                       # inf and below-min removed
    assert math.isclose(pts[0][0], 0.0, abs_tol=1e-9) and math.isclose(pts[0][1], 1.0)
    # 4th beam at 270 deg + yaw 90 deg -> pointing +x
    assert math.isclose(pts[1][0], 2.0, abs_tol=1e-9)


def test_free_distance_open_space_is_max():
    assert free_distance([], 0.0, 0.5) == 10.0


def test_free_distance_hits_wall_ahead():
    d = free_distance(wall(2.0, -1, 1), 0.0, 0.5)
    assert 1.4 < d < 2.0


def test_free_distance_ignores_points_behind_and_beside():
    pts = wall(-2.0, -1, 1) + [(1.0, 1.5), (1.0, -1.5)]
    assert free_distance(pts, 0.0, 0.5) == 10.0


def test_choose_heading_goes_straight_when_clear():
    h, free = choose_heading([], (5.0, 0.0), None, AvoidParams())
    assert math.isclose(h, 0.0, abs_tol=1e-9)
    assert free == 10.0


def test_choose_heading_deflects_around_obstacle():
    shelf = wall(2.0, -0.8, 0.8)
    h, free = choose_heading(shelf, (5.0, 0.0), None, AvoidParams())
    assert h is not None
    assert abs(h) > math.radians(10)           # turned away from the shelf
    assert abs(h) < math.radians(90)           # but still makes progress
    assert free >= AvoidParams().lookahead


def test_avoid_command_reports_blocked_when_boxed_in():
    box = []
    for k in range(360):
        a = math.radians(k)
        box.append((0.5 * math.cos(a), 0.5 * math.sin(a)))
    cmd = avoid_command(box, (5.0, 0.0), None)
    assert cmd.blocked


def test_avoid_command_slows_near_goal():
    far = avoid_command([], (5.0, 0.0), None)
    near = avoid_command([], (0.2, 0.0), None)
    assert math.hypot(far.vx, far.vy) > math.hypot(near.vx, near.vy)
    assert math.isclose(math.hypot(far.vx, far.vy), AvoidParams().max_speed)


def test_avoid_command_repels_from_close_point():
    cmd = avoid_command([(0.0, 0.4)], (5.0, 0.0), None)   # something just left of us
    assert cmd.vy < 0.0


def test_doorway_is_passable():
    walls = wall(2.0, -4.0, -1.0) + wall(2.0, 1.0, 4.0)
    h, _ = choose_heading(walls, (4.0, 0.0), None, AvoidParams())
    assert h is not None and abs(h) < math.radians(15)


def hwall(y, x0, x1, step=0.05):
    """Points of a wall segment at constant y."""
    n = int((x1 - x0) / step) + 1
    return [(x0 + i * step, y) for i in range(n)]


def test_escapes_pocket_between_crate_and_half_wall():
    """Regression: live run got stuck at WP3 (14.3, 2.0) heading to WP4 (10, 0).

    Crate x 12.5..13.5 / y 2..3, half wall y = 0.1 for x >= 12, east wall x = 15.9.
    Every exit is free for < 1.6 m, so the old single lookahead rejected all of them.
    """
    drone = (14.3, 2.0)
    world = (wall(13.5, 2.0, 3.0) + hwall(2.0, 12.5, 13.5) + hwall(0.1, 12.0, 15.9)
             + wall(15.9, -5.0, 5.0) + hwall(4.9, -2.0, 15.9))
    rel = [(x - drone[0], y - drone[1]) for x, y in world]
    goal = (10.0 - drone[0], 0.0 - drone[1])
    cmd = avoid_command(rel, goal, None)
    assert not cmd.blocked
    # must move toward the goal side (west/south-west), not toward the east wall
    assert cmd.vx < 0.0 and cmd.vy <= 0.0


def test_escape_mode_prefers_open_space():
    """Goal straight ahead through a gap too narrow for the drone: normal mode picks a
    short, goal-facing heading; escape mode picks the wide-open side instead."""
    narrow = wall(1.0, -3.0, -0.55) + wall(1.0, 0.55, 3.0) + hwall(-3.0, -3.0, 1.0)
    normal_h, normal_free = choose_heading(narrow, (5.0, 0.0), None, AvoidParams())
    esc_h, esc_free = choose_heading(narrow, (5.0, 0.0), None,
                                     AvoidParams(openness_weight=3.0))
    assert esc_free > normal_free + 0.5
    assert abs(wrap_angle(esc_h - normal_h)) > math.radians(20)


def test_world_to_heading_frame():
    bx, by = world_to_heading_frame(1.0, 0.0, math.pi / 2)
    assert math.isclose(bx, 0.0, abs_tol=1e-9) and math.isclose(by, -1.0)


def test_yaw_from_quaternion():
    s = math.sin(math.pi / 4)
    assert math.isclose(yaw_from_quaternion(0, 0, s, s), math.pi / 2)
