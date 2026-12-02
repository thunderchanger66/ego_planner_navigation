"""Offline regressions for safe routing from a low inspection stop."""

import numpy as np
import pytest

from world_global_route import MIN_ELEVATED_TRANSIT_Z_M, StaticGrid


def canopy_grid():
    cloud = [(x, y, 1.52) for x in np.linspace(-1, 1.7, 15)
             for y in (-0.3, 0.0, 0.3)]
    return StaticGrid(np.asarray(cloud, dtype=np.float32))


def test_return_from_under_canopy_uses_checked_low_egress():
    grid = canopy_grid()
    start = np.array([-0.15, 0., 0.67])
    goal = np.array([3., 0., 1.55])
    frame = np.eye(4)
    assert not grid.line_free(start, goal, frame)
    assert not grid.line_free(start, start + [0., 0., 0.5], frame)
    route = grid.route(start, goal, frame, transit_floor=MIN_ELEVATED_TRANSIT_Z_M)
    assert grid.last_route_stats['low_egress']
    assert len(route) >= 3
    np.testing.assert_array_equal(route[0], start)
    np.testing.assert_array_equal(route[-1], goal)
    assert all(grid.line_free(a, b, frame) for a, b in zip(route, route[1:]))


def test_egress_does_not_override_bounds():
    grid = canopy_grid()
    with pytest.raises(ValueError, match='start is outside EGO planning bounds'):
        grid.route(np.array([0., 0., 0.1]), np.array([3., 0., 1.55]), np.eye(4),
                   transit_floor=MIN_ELEVATED_TRANSIT_Z_M)


def test_planning_snapshot_is_isolated_from_new_live_cloud():
    grid = canopy_grid()
    frame = np.eye(4)
    old_hit = np.array([-2.05, 0.05, 0.80])
    new_hit = np.array([2.05, 0.05, 1.00])
    grid.replace_live_occupancy(np.array([old_hit]), frame)
    snapshot = grid.planning_snapshot()
    grid.replace_live_occupancy(np.array([new_hit]), frame)
    assert snapshot.live_blocked(old_hit) and not snapshot.live_blocked(new_hit)
    assert grid.live_blocked(new_hit) and not grid.live_blocked(old_hit)


def test_close_waypoint_progress_is_not_rounded_away():
    from world_global_route import progress_step
    assert progress_step(0.25) == pytest.approx(0.05)
    assert progress_step(3.0) == pytest.approx(0.15)
