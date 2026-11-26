import math

import numpy as np
import pytest

from smc_turtlebot.trajectories import make_trajectory, TRAJECTORY_TYPES, SpeedProfile


@pytest.mark.parametrize('kind', [k for k in TRAJECTORY_TYPES if k != 'waypoints'])
def test_reference_consistent_with_unicycle(kind):
    """Integrating (v_r, w_r) must reproduce (x_r, y_r, theta_r)."""
    tr = make_trajectory(kind, (0.5, -0.3), 0.7, (3.0, 1.0), v_ref=0.15, seed=1, laps=1)
    T = min(tr.duration, 40.0)
    dt = 0.002
    r0 = tr.sample(0.0)
    x, y = r0.x, r0.y
    t = 0.0
    while t < T:
        r = tr.sample(t)
        x += r.v * math.cos(r.theta) * dt
        y += r.v * math.sin(r.theta) * dt
        t += dt
    rT = tr.sample(T)
    assert math.hypot(x - rT.x, y - rT.y) < 0.02


def test_heading_rate_matches_w_ref():
    tr = make_trajectory('figure8', (0, 0), 0.0, (0, 0), v_ref=0.15)
    for t in (3.0, 10.0, 17.0):
        h = 1e-3
        dth = (tr.sample(t + h).theta - tr.sample(t - h).theta)
        dth = math.atan2(math.sin(dth), math.cos(dth)) / (2 * h)
        assert dth == pytest.approx(tr.sample(t).w, abs=2e-3)


@pytest.mark.parametrize('kind', ['line', 'sine', 'random'])
def test_finite_trajectories_start_and_end(kind):
    tr = make_trajectory(kind, (1.0, 2.0), 0.0, (4.0, -1.0), seed=3)
    s0, sT = tr.sample(0.0), tr.sample(tr.duration + 1.0)
    assert (s0.x, s0.y) == pytest.approx((1.0, 2.0), abs=1e-6)
    assert (sT.x, sT.y) == pytest.approx((4.0, -1.0), abs=1e-6)
    assert s0.v == 0.0 and sT.v == 0.0


def test_speed_never_exceeds_cruise():
    for kind in ('line', 'random', 'circle'):
        tr = make_trajectory(kind, (0, 0), 0.0, (2, 1), v_ref=0.18, seed=0)
        T = min(tr.duration, 30.0)
        v = [tr.sample(t).v for t in np.linspace(0, T, 500)]
        assert max(v) <= 0.18 + 1e-9


def test_short_path_profile_scales_down():
    p = SpeedProfile(0.05, 0.2, 0.2)
    assert p.v < 0.2
    s, sd, _ = p(p.T)
    assert s == pytest.approx(0.05)


def test_waypoints_and_random_seed():
    tr = make_trajectory('waypoints', (0, 0), 0.0, waypoints=[(1, 1), (2, 0), (3, 1)])
    assert tr.end_point() == pytest.approx((3, 1))
    a = make_trajectory('random', (0, 0), 0.0, (3, 0), seed=5).sample(5.0)
    b = make_trajectory('random', (0, 0), 0.0, (3, 0), seed=5).sample(5.0)
    assert (a.x, a.y) == (b.x, b.y)


def test_periodic_trajectories_start_tangent_to_yaw():
    for kind in ('circle', 'figure8'):
        tr = make_trajectory(kind, (1.0, 1.0), 1.2, (0, 0))
        s = tr.sample(0.0)
        assert (s.x, s.y) == pytest.approx((1.0, 1.0), abs=1e-6)
        assert s.theta == pytest.approx(1.2, abs=1e-3)


def test_bad_inputs():
    with pytest.raises(ValueError):
        make_trajectory('line', (0, 0), 0.0, (0, 0))
    with pytest.raises(ValueError):
        make_trajectory('spiral', (0, 0), 0.0, (1, 0))
