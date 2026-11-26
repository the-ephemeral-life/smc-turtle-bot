import math

from smc_turtlebot.simulation import simulate, summarize
from smc_turtlebot.tracker import TrackerConfig


def test_goal_yaw_alignment():
    res = simulate('line', (0, 0, 0), (2, 1), tracker_cfg=TrackerConfig(goal_yaw=-1.0))
    assert res['done']
    assert abs(math.atan2(math.sin(res['th'][-1] + 1.0), math.cos(res['th'][-1] + 1.0))) < 0.06
    assert 'ALIGN' in set(res['phase'])


def test_governor_slows_reference_when_far():
    res = simulate('line', (0, 0, 0), (3, 0), init_offset=(0, 1.0, 0))
    assert min(res['rate']) < 1.0
    assert summarize(res)['done']


def test_different_start_and_goal_positions():
    for start, goal in [((-1, -1, 0.8), (3, 2)), ((2, 2, -2.0), (-1, 0)), ((0, 3, 3.0), (0, -2))]:
        for traj in ('line', 'random', 'sine'):
            s = summarize(simulate(traj, start, goal, seed=4))
            assert s['done'] and s['final_goal_error'] < 0.06, (start, goal, traj)
