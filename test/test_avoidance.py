import math

import numpy as np
import pytest

from smc_turtlebot.obstacle_avoidance import ObstacleAvoidance
from smc_turtlebot.simulation import simulate, summarize, random_obstacles, raycast_circles


def wall_points(x, y0, y1, n=40):
    return np.stack([np.full(n, x), np.linspace(y0, y1, n)], axis=1)


def test_passthrough_when_clear():
    oa = ObstacleAvoidance()
    oa.set_points(wall_points(3.0, -1, 1))
    r = oa.filter(0.15, 0.1, 0.0)
    assert not r.active and r.v == 0.15 and r.w == 0.1


def test_no_scan_passthrough():
    oa = ObstacleAvoidance()
    r = oa.filter(0.1, 0.0, 0.0)
    assert r.mode == 'no_scan' and r.v == 0.1


def test_detours_around_block_in_front():
    oa = ObstacleAvoidance()
    oa.set_points(wall_points(0.45, -0.15, 0.15))
    r = oa.filter(0.15, 0.0, 0.0)
    assert r.active and r.mode == 'detour'
    assert abs(r.w) > 0.1


def test_prefers_side_of_target():
    oa = ObstacleAvoidance()
    oa.set_points(wall_points(0.45, -0.15, 0.15))
    r = oa.filter(0.15, 0.0, desired_bearing=-0.6)
    assert r.w < 0.0


def test_rotates_when_boxed_in():
    oa = ObstacleAvoidance()
    ang = np.linspace(-math.pi, math.pi, 360, endpoint=False)
    oa.set_points(np.stack([0.25 * np.cos(ang), 0.25 * np.sin(ang)], axis=1))
    r = oa.filter(0.15, 0.0, 0.0)
    assert r.mode == 'rotate' and r.v == 0.0 and r.w != 0.0


def test_invalid_ranges_ignored():
    oa = ObstacleAvoidance()
    ranges = [0.0, float('inf'), float('nan'), 10.0, 0.05]
    oa.set_scan(ranges, 0.0, 0.1, 0.12, 3.5)
    assert len(oa.points) == 0


def test_scan_sensor_offset():
    oa = ObstacleAvoidance()
    oa.set_scan([1.0], 0.0, 0.1, 0.12, 3.5, sensor_x=-0.032)
    assert oa.points[0] == pytest.approx([0.968, 0.0])


def test_raycast():
    r, a0, da, _, _ = raycast_circles(0, 0, 0, [(1.0, 0.0, 0.2)], n_beams=4)
    assert r[0] == pytest.approx(0.8)
    assert np.isinf(r[2])


def test_blocked_line_no_collision_and_goal_reached():
    res = simulate('line', (0, 0, 0), (4, 0), obstacles=[(2.0, 0.0, 0.25)])
    s = summarize(res)
    assert not s['collided'] and s['done'] and s['final_goal_error'] < 0.06


@pytest.mark.parametrize('seed', range(8))
def test_random_obstacle_fields(seed):
    obs = random_obstacles(7, (0, 0), (4, 1.5), seed=seed + 100)
    for traj in ('random', 'line'):
        s = summarize(simulate(traj, (0, 0, 0), (4, 1.5), obstacles=obs, seed=seed,
                               pose_noise=0.003, disturbance=0.1))
        assert not s['collided'], (traj, seed)
        assert s['done'], (traj, seed)
