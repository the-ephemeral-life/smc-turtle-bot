import math

import pytest

from smc_turtlebot.smc_controller import (SlidingModeController, SMCGains, RobotLimits,
                                          ReferenceState, GoalRegulator, tracking_error,
                                          switching_function)
from smc_turtlebot.simulation import simulate, summarize


def test_tracking_error_frame():
    # reference 1 m ahead of a robot facing +y -> x_e = 1 in the robot frame
    ref = ReferenceState(0.0, 1.0, math.pi / 2)
    xe, ye, the = tracking_error(0.0, 0.0, math.pi / 2, ref)
    assert xe == pytest.approx(1.0)
    assert ye == pytest.approx(0.0, abs=1e-12)
    assert the == pytest.approx(0.0)


def test_zero_error_gives_feedforward():
    smc = SlidingModeController()
    ref = ReferenceState(1.0, 2.0, 0.3, v=0.15, w=0.1)
    out = smc.compute(1.0, 2.0, 0.3, ref)
    assert out.v == pytest.approx(0.15)
    assert out.w == pytest.approx(0.1)
    assert out.s1 == pytest.approx(0.0) and out.s2 == pytest.approx(0.0)


@pytest.mark.parametrize('kind', ['sign', 'sat', 'tanh'])
def test_switching_functions_are_odd_and_bounded(kind):
    for s in (-3.0, -0.01, 0.02, 5.0):
        assert abs(switching_function(s, 0.1, kind)) <= 1.0
        assert switching_function(-s, 0.1, kind) == pytest.approx(-switching_function(s, 0.1, kind))


def test_reaching_law_holds_without_saturation():
    """s_dot must equal -Q s - P sat(s/phi) (checked by finite differences)."""
    g = SMCGains()
    smc = SlidingModeController(g, RobotLimits(v_max=10, v_min=-10, w_max=50))
    ref = ReferenceState(0.3, 0.2, 0.4, v=0.15, w=0.2, dv=0.0)
    x, y, th = 0.0, 0.0, 0.1
    out = smc.compute(x, y, th, ref)
    dt = 1e-6
    # propagate robot and reference by dt
    x2 = x + out.v * math.cos(th) * dt
    y2 = y + out.v * math.sin(th) * dt
    th2 = th + out.w * dt
    ref2 = ReferenceState(ref.x + ref.v * math.cos(ref.theta) * dt,
                          ref.y + ref.v * math.sin(ref.theta) * dt,
                          ref.theta + ref.w * dt, ref.v, ref.w)
    out2 = smc.compute(x2, y2, th2, ref2)
    s1d = (out2.s1 - out.s1) / dt
    s2d = (out2.s2 - out.s2) / dt
    assert s1d == pytest.approx(-g.q1 * out.s1 - g.p1 * switching_function(out.s1, g.phi1, 'sat'), rel=1e-3, abs=1e-4)
    assert s2d == pytest.approx(-g.q2 * out.s2 - g.p2 * switching_function(out.s2, g.phi2, 'sat'), rel=1e-3, abs=1e-4)


def test_limits_respected():
    lim = RobotLimits(v_max=0.2, v_min=0.0, w_max=1.0)
    smc = SlidingModeController(limits=lim)
    out = smc.compute(0, 0, 0, ReferenceState(-5, 5, 3, v=0.2))
    assert 0.0 <= out.v <= 0.2 and abs(out.w) <= 1.0


@pytest.mark.parametrize('traj', ['line', 'circle', 'figure8', 'sine', 'random'])
def test_nominal_tracking_accuracy(traj):
    s = summarize(simulate(traj, (0, 0, 0), (3, 1)))
    assert s['rmse_pos'] < 0.02
    assert s['done'] and s['final_goal_error'] < 0.06


@pytest.mark.parametrize('offset', [(-0.5, 0.4, 1.5), (0.3, -0.6, -2.5), (0.0, 0.5, math.pi)])
def test_converges_from_large_initial_error_with_disturbance(offset):
    res = simulate('figure8', (0, 0, 0), (3, 1), init_offset=offset,
                   disturbance=0.3, pose_noise=0.005, seed=2)
    s = summarize(res)
    assert s['rmse_pos_steady'] < 0.05
    assert s['done']


def test_reverse_reference_is_tracked():
    """Surface s2 uses sigma(v_r) so it also converges when driving backwards."""
    from smc_turtlebot.trajectories import Trajectory, line_path
    smc = SlidingModeController()
    traj = Trajectory(line_path((0, 0), (-2, 0)), v_cruise=0.12)  # heading = pi
    x, y, th = 0.0, 0.2, 0.0  # robot faces +x, so it must reverse
    t, dt = 0.0, 0.02
    for _ in range(int(traj.duration / dt)):
        ref = traj.sample(t)
        # flip reference so that it moves backwards along -x with heading 0
        ref = ReferenceState(ref.x, ref.y, 0.0, -ref.v, 0.0, -ref.dv)
        out = smc.compute(x, y, th, ref)
        x += out.v * math.cos(th) * dt
        y += out.v * math.sin(th) * dt
        th += out.w * dt
        t += dt
    assert abs(y) < 0.03 and abs(x + 2.0) < 0.05


def test_goal_regulator_reaches_point():
    reg = GoalRegulator()
    x, y, th = 0.0, 0.0, 2.5
    for _ in range(3000):
        v, w, rho, _ = reg.compute(x, y, th, 1.0, -0.5)
        x += v * math.cos(th) * 0.02
        y += v * math.sin(th) * 0.02
        th += w * 0.02
    assert math.hypot(x - 1.0, y + 0.5) < 0.02
