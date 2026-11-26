"""Trajectory tracker: glue between reference, SMC, goal regulation and
obstacle avoidance.  Contains no ROS code so it can be unit tested and run in
the offline simulator with exactly the same logic as on the robot.

Phases
------
TRACK  follow the time-parameterised reference with the SMC
REJOIN (sub-mode of TRACK) robot is more than e_pause from the paused
       reference -> drive to the reference point first
GOAL   finite trajectory finished but robot not at the goal yet -> SMC point
       stabiliser (with obstacle avoidance)
ALIGN  rotate in place to the requested final yaw (optional)
DONE   stopped

Reference-time governor
-----------------------
The reference time does not simply follow the wall clock.  It advances at a
rate r in [0, 1]:

    r = 1                                      if |e| <= e_slow
    r = 1 - (|e| - e_slow) / (e_pause - e_slow) in between
    r = 0                                      if |e| >= e_pause

where |e| is the position error.  This keeps the reference from running away
while the robot is blocked or detouring around an obstacle (after which the
SMC would otherwise face a huge error and saturate).  While the avoidance is
active r is kept >= ``min_rate_avoiding`` so a reference passing *through* an
obstacle still moves on and cannot deadlock the robot.
"""

from dataclasses import dataclass, field
import math

from .smc_controller import (SlidingModeController, GoalRegulator,
                             ReferenceState, SMCOutput)
from .obstacle_avoidance import ObstacleAvoidance, AvoidanceResult
from .trajectories import Trajectory
from .utils import clamp


@dataclass
class TrackerConfig:
    lookahead_time: float = 2.0     # look-ahead for the avoidance target [s]
    e_slow: float = 0.20            # governor starts slowing the reference [m]
    e_pause: float = 0.60           # governor freezes the reference [m]
    min_rate_avoiding: float = 0.35
    rejoin_exit: float = 0.75       # leave REJOIN below rejoin_exit * e_pause
    goal_tolerance: float = 0.05    # [m]
    yaw_tolerance: float = 0.05     # [rad]
    goal_yaw: float = math.nan      # final yaw, nan = don't care
    a_lin_max: float = 0.5          # [m/s^2]
    a_ang_max: float = 4.0          # [rad/s^2]
    avoidance_enabled: bool = True
    regulate_to_goal: bool = True
    use_governor: bool = True


@dataclass
class TrackerOutput:
    v: float
    w: float
    phase: str
    t_ref: float
    rate: float
    ref: ReferenceState
    smc: SMCOutput = None
    avoid: AvoidanceResult = None
    v_nominal: float = 0.0
    w_nominal: float = 0.0
    extra: dict = field(default_factory=dict)


class TrajectoryTracker:

    def __init__(self, trajectory: Trajectory, smc: SlidingModeController,
                 goal_reg: GoalRegulator, avoidance: ObstacleAvoidance,
                 config: TrackerConfig = None):
        self.traj = trajectory
        self.smc = smc
        self.goal_reg = goal_reg
        self.avoid = avoidance
        self.cfg = config or TrackerConfig()
        self.t_ref = 0.0
        self.phase = 'TRACK'
        self.v_prev = 0.0
        self.w_prev = 0.0
        self.goal = trajectory.end_point()
        self._rejoin = False

    # ------------------------------------------------------------------
    def _rate_limit(self, v, w, dt):
        c = self.cfg
        if dt <= 0.0:
            return v, w
        # braking is allowed to be three times harder than accelerating
        a_v = c.a_lin_max * (3.0 if abs(v) < abs(self.v_prev) else 1.0)
        a_w = c.a_ang_max * (3.0 if abs(w) < abs(self.w_prev) else 1.0)
        v = clamp(v, self.v_prev - a_v * dt, self.v_prev + a_v * dt)
        w = clamp(w, self.w_prev - a_w * dt, self.w_prev + a_w * dt)
        return v, w

    def _governor_rate(self, err, avoiding):
        c = self.cfg
        if not c.use_governor:
            return 1.0
        r = clamp(1.0 - (err - c.e_slow) / max(c.e_pause - c.e_slow, 1e-6),
                  0.0, 1.0)
        if avoiding:
            r = max(r, c.min_rate_avoiding)
        return r

    def _bearing_to(self, x, y, th, px, py):
        return math.atan2(py - y, px - x) - th

    # ------------------------------------------------------------------
    def step(self, x, y, th, dt) -> TrackerOutput:
        if self.phase == 'TRACK':
            out = self._step_track(x, y, th, dt)
        elif self.phase == 'GOAL':
            out = self._step_goal(x, y, th)
        elif self.phase == 'ALIGN':
            out = self._step_align(th)
        else:
            out = TrackerOutput(0.0, 0.0, 'DONE', self.t_ref, 0.0,
                                self.traj.sample(self.t_ref))
        if out.phase != 'DONE':
            out.v, out.w = self._rate_limit(out.v, out.w, dt)
        else:
            out.v, out.w = 0.0, 0.0
        self.v_prev, self.w_prev = out.v, out.w
        return out

    def _step_track(self, x, y, th, dt):
        c = self.cfg
        ref = self.traj.sample(self.t_ref)
        smc = self.smc.compute(x, y, th, ref)
        err = math.hypot(smc.x_e, smc.y_e)

        # REJOIN: far from a (paused) reference the tracking surface s2 has
        # little authority (v_r ~ 0), so drive to the reference point with the
        # sliding-mode point stabiliser until the robot is close again.
        if c.use_governor:
            if self._rejoin and err < c.rejoin_exit * c.e_pause:
                self._rejoin = False
            elif not self._rejoin and err > c.e_pause:
                self._rejoin = True
        if self._rejoin:
            v, w, rho, alpha = self.goal_reg.compute(x, y, th, ref.x, ref.y)
            target_bearing, target_dist = alpha, rho
        else:
            v, w = smc.v, smc.w
            look = self.traj.sample(self.t_ref + c.lookahead_time)
            target_bearing = self._bearing_to(x, y, th, look.x, look.y)
            # moving target: release needs a full-length free corridor
            target_dist = math.inf
        v_nom, w_nom = v, w

        avoid = None
        if c.avoidance_enabled:
            avoid = self.avoid.filter(v, w, target_bearing, target_dist)
            v, w = avoid.v, avoid.w
        rate = self._governor_rate(err, avoid is not None and avoid.active)
        self.t_ref += rate * dt

        if self.traj.is_finished(self.t_ref):
            gx, gy = self.goal
            if c.regulate_to_goal and math.hypot(gx - x, gy - y) > c.goal_tolerance:
                self.phase = 'GOAL'
            elif math.isfinite(c.goal_yaw):
                self.phase = 'ALIGN'
            else:
                self.phase = 'DONE'
        return TrackerOutput(v, w, 'REJOIN' if self._rejoin else 'TRACK',
                             self.t_ref, rate, ref, smc, avoid, v_nom, w_nom)

    def _step_goal(self, x, y, th):
        c = self.cfg
        gx, gy = self.goal
        v, w, rho, alpha = self.goal_reg.compute(x, y, th, gx, gy)
        v0, w0 = v, w
        avoid = None
        if c.avoidance_enabled:
            avoid = self.avoid.filter(v, w, alpha, rho)
            v, w = avoid.v, avoid.w
        ref = self.traj.sample(self.t_ref)
        if rho <= c.goal_tolerance:
            self.phase = 'ALIGN' if math.isfinite(c.goal_yaw) else 'DONE'
            v, w = 0.0, 0.0
        return TrackerOutput(v, w, 'GOAL', self.t_ref, 0.0, ref, None, avoid,
                             v0, w0, {'rho': rho, 'alpha': alpha})

    def _step_align(self, th):
        c = self.cfg
        w, e = self.goal_reg.align(th, c.goal_yaw)
        if abs(e) <= c.yaw_tolerance:
            self.phase = 'DONE'
            w = 0.0
        ref = self.traj.sample(self.t_ref)
        return TrackerOutput(0.0, w, 'ALIGN', self.t_ref, 0.0, ref, None, None,
                             0.0, w, {'yaw_error': e})

    @property
    def done(self):
        return self.phase == 'DONE'
