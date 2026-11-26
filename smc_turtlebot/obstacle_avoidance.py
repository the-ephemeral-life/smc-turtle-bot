"""LiDAR based obstacle avoidance acting as a safety filter on top of the SMC.

Idea
----
The SMC produces a nominal command (v, w).  The filter predicts the
direction the robot is about to drive in and checks a *corridor* of width
2 * (robot_radius + margin) along it against the latest laser scan:

* corridor free  -> the SMC command passes through unchanged (the filter is
                    "minimally invasive", so tracking performance is not
                    affected when there are no obstacles);
* corridor blocked -> the filter searches a fan of candidate headings for the
                    free one closest to the bearing of a look-ahead point on
                    the reference trajectory (so the robot detours *towards*
                    where the trajectory continues), and steers to it while
                    scaling the speed with the free distance;
* nothing free   -> rotate in place towards the side with more space;
* anything inside ``stop_distance`` in front -> forward speed is cut to 0.

Two hysteresis mechanisms prevent chattering between the SMC and the filter:

* once active, the filter stays latched until there is a free line of sight
  to the look-ahead target (or the nominal corridor is clear with extra
  margin), so the SMC cannot steer straight back into the obstacle;
* a side-switching cost keeps the robot from dithering between passing an
  obstacle on the left and on the right; the chosen heading is low-pass
  filtered to remove the quantisation of the candidate fan.
"""

from dataclasses import dataclass
import math

import numpy as np

from .utils import clamp, wrap_angle


@dataclass
class AvoidanceParams:
    robot_radius: float = 0.105     # TurtleBot3 Burger footprint radius [m]
    safety_margin: float = 0.07     # extra lateral clearance [m]
    check_distance: float = 0.55    # corridor length that must be free [m]
    stop_distance: float = 0.16     # hard stop distance in front [m]
    slow_distance: float = 0.45     # start slowing down below this [m]
    max_candidate_angle: float = 1.75   # search fan half-width [rad]
    n_candidates: int = 71
    heading_gain: float = 2.0       # w = gain * candidate angle
    v_avoid: float = 0.12           # forward speed while detouring [m/s]
    hysteresis: float = 1.0         # cost for switching detour side [rad]
    horizon_time: float = 1.2       # look-ahead time for the predicted heading [s]
    release_factor: float = 1.3     # corridor must be this much longer to release
    heading_filter: float = 0.5     # low-pass factor on the chosen heading (0..1)
    w_max: float = 2.0


@dataclass
class AvoidanceResult:
    v: float
    w: float
    active: bool
    heading: float          # chosen heading in robot frame (nan if inactive)
    min_distance: float     # closest obstacle point distance
    mode: str               # 'clear' | 'detour' | 'rotate' | 'stop' | 'no_scan'


class ObstacleAvoidance:

    def __init__(self, params: AvoidanceParams = None):
        self.p = params or AvoidanceParams()
        self.points = np.zeros((0, 2))
        self._last_side = 0.0
        self._active = False
        self._psi_f = 0.0
        self._build_candidates()

    def _build_candidates(self):
        p = self.p
        self.cand = np.linspace(-p.max_candidate_angle, p.max_candidate_angle,
                                p.n_candidates)
        self.cand_u = np.stack([np.cos(self.cand), np.sin(self.cand)], axis=1)

    # ------------------------------------------------------------------
    def set_scan(self, ranges, angle_min, angle_increment, range_min,
                 range_max, sensor_x=0.0, sensor_y=0.0, sensor_yaw=0.0):
        """Convert a LaserScan into obstacle points in the robot base frame.

        Invalid returns (inf, nan, 0, out of range) are dropped, which is
        important on the real LDS-01/02 sensors that report 0 for no-return.
        """
        r = np.asarray(ranges, dtype=float)
        ang = angle_min + angle_increment * np.arange(len(r)) + sensor_yaw
        valid = np.isfinite(r) & (r > max(range_min, 1e-3)) & (r < range_max)
        r, ang = r[valid], ang[valid]
        self.points = np.stack([sensor_x + r * np.cos(ang),
                                sensor_y + r * np.sin(ang)], axis=1)

    def set_points(self, points):
        self.points = np.asarray(points, dtype=float).reshape(-1, 2)

    # ------------------------------------------------------------------
    def clearance(self, dirs_u):
        """Free travel distance along each unit direction for a robot-wide
        corridor.  dirs_u: (M, 2).  Returns (M,) array (inf if free)."""
        if len(self.points) == 0:
            return np.full(len(dirs_u), np.inf)
        half_w = self.p.robot_radius + self.p.safety_margin
        P = self.points
        a = P @ dirs_u.T                                       # along
        b = np.abs(P[:, :1] * dirs_u[:, 1] - P[:, 1:] * dirs_u[:, 0])  # lateral
        hit = (a > 0.0) & (b < half_w)
        d = np.where(hit, a - np.sqrt(np.maximum(half_w ** 2 - b ** 2, 0.0)),
                     np.inf)
        return np.maximum(d.min(axis=0), 0.0)

    def min_distance(self):
        if len(self.points) == 0:
            return math.inf
        return float(np.min(np.hypot(self.points[:, 0], self.points[:, 1])))

    def front_distance(self, half_angle=0.9):
        if len(self.points) == 0:
            return math.inf
        ang = np.arctan2(self.points[:, 1], self.points[:, 0])
        m = np.abs(ang) < half_angle
        if not np.any(m):
            return math.inf
        return float(np.min(np.hypot(self.points[m, 0], self.points[m, 1]))
                     - self.p.robot_radius)

    # ------------------------------------------------------------------
    def reset(self):
        self._active = False
        self._last_side = 0.0
        self._psi_f = 0.0

    def filter(self, v_cmd, w_cmd, desired_bearing,
               desired_distance=math.inf) -> AvoidanceResult:
        """Return a safe (v, w).

        desired_bearing: bearing (robot frame) of the point the robot should
        eventually head to, e.g. a look-ahead point on the reference.
        desired_distance: distance to that point if it is a fixed goal (the
        line-of-sight test then only needs to reach it); inf for a moving
        look-ahead target.
        """
        p = self.p
        d_min = self.min_distance()
        if len(self.points) == 0:
            self._active = False
            return AvoidanceResult(v_cmd, w_cmd, False, math.nan, d_min, 'no_scan')

        # predicted chord direction of the nominal motion over the horizon
        psi_cmd = clamp(0.5 * w_cmd * p.horizon_time, -math.pi / 2, math.pi / 2)
        if v_cmd < 0.0:
            psi_cmd = wrap_angle(math.pi + psi_cmd)
        u_cmd = np.array([[math.cos(psi_cmd), math.sin(psi_cmd)]])
        c_cmd = float(self.clearance(u_cmd)[0])
        need = max(p.check_distance * min(1.0, abs(v_cmd) / max(p.v_avoid, 1e-3)),
                   p.stop_distance + 0.05)

        if self._active:
            # latched: release only with a clear line of sight to the target
            u_t = np.array([[math.cos(desired_bearing), math.sin(desired_bearing)]])
            los = float(self.clearance(u_t)[0])
            los_ok = (abs(wrap_angle(desired_bearing)) < math.pi / 2 and
                      los >= min(desired_distance, p.release_factor * p.check_distance))
            if los_ok and c_cmd >= p.release_factor * need:
                self._active = False
        elif c_cmd >= need or abs(v_cmd) < 1e-3:
            # nominal motion is safe (or the robot is only turning in place)
            self._last_side *= 0.9
            return AvoidanceResult(v_cmd, w_cmd, False, math.nan, d_min, 'clear')
        if not self._active and (c_cmd < need and abs(v_cmd) >= 1e-3):
            self._active = True
            self._psi_f = 0.0
        if not self._active:
            self._last_side *= 0.9
            return AvoidanceResult(v_cmd, w_cmd, False, math.nan, d_min, 'clear')

        # --- blocked: look for the best free heading ---------------------
        clear = self.clearance(self.cand_u)
        target = clamp(wrap_angle(desired_bearing), -p.max_candidate_angle,
                       p.max_candidate_angle)
        cost = np.abs(self.cand - target)
        if self._last_side != 0.0:
            cost += p.hysteresis * (np.sign(self.cand) != np.sign(self._last_side))
        free = clear >= p.check_distance
        # a final goal closer than an obstacle behind it is still reachable
        step = self.cand[1] - self.cand[0]
        free |= (np.abs(self.cand - target) <= step) & (clear >= desired_distance)
        if not np.any(free):
            free = clear >= p.stop_distance + 0.1
        if not np.any(free):
            # boxed in: rotate towards the side with more room
            left = np.mean(np.minimum(clear[self.cand > 0], 3.0))
            right = np.mean(np.minimum(clear[self.cand < 0], 3.0))
            side = 1.0 if left >= right else -1.0
            if self._last_side != 0.0:
                side = math.copysign(1.0, self._last_side)
            self._last_side = side
            return AvoidanceResult(0.0, side * 0.6 * p.w_max, True, math.nan,
                                   d_min, 'rotate')

        cost = np.where(free, cost, np.inf)
        i = int(np.argmin(cost))
        k = p.heading_filter
        psi = (1.0 - k) * float(self.cand[i]) + k * self._psi_f
        self._psi_f = psi
        if abs(psi) > 0.05:
            self._last_side = math.copysign(1.0, psi)

        w = clamp(p.heading_gain * psi, -p.w_max, p.w_max)
        scale = clamp((min(clear[i], c_cmd + 1.0) - p.stop_distance)
                      / max(p.slow_distance - p.stop_distance, 1e-3), 0.0, 1.0)
        v = p.v_avoid * max(0.0, math.cos(psi)) * max(scale, 0.3)
        # never drive into something right in front of the robot
        if self.front_distance(0.6) < p.stop_distance:
            v = 0.0
        return AvoidanceResult(v, w, True, psi, d_min, 'detour')
