"""Reference trajectory generation.

Every trajectory is built from a smooth geometric path P(u), u in [0, 1],
which is re-parameterised by arc length and then timed with a smooth
speed profile s(t).  This gives the full reference state needed by the SMC
(x_r, y_r, theta_r, v_r, w_r, v_r_dot) for any path shape:

    theta_r = atan2(P'(u))          v_r = s_dot(t)
    w_r     = kappa(u) * v_r         v_r_dot = s_ddot(t)

where kappa is the path curvature.

Supported types
---------------
line      straight line start -> goal
sine      sinusoid laid along start -> goal
random    random smooth path (spline through random waypoints) start -> goal
waypoints spline through user supplied waypoints
circle    closed circle through the start pose (periodic)
figure8   lemniscate of Gerono through the start pose (periodic)
"""

import math

import numpy as np

from .smc_controller import ReferenceState

TRAJECTORY_TYPES = ('line', 'sine', 'random', 'waypoints', 'circle', 'figure8')


# --------------------------------------------------------------------------
# geometric paths: callables u (ndarray) -> (x, y) ndarrays
# --------------------------------------------------------------------------

def line_path(start, goal):
    sx, sy = start
    gx, gy = goal

    def path(u):
        u = np.asarray(u, dtype=float)
        return sx + (gx - sx) * u, sy + (gy - sy) * u
    return path


def sine_path(start, goal, amplitude=0.4, periods=1.0):
    sx, sy = start
    gx, gy = goal
    L = math.hypot(gx - sx, gy - sy)
    ux, uy = (gx - sx) / L, (gy - sy) / L
    nx, ny = -uy, ux

    def path(u):
        u = np.asarray(u, dtype=float)
        a = L * u
        b = amplitude * np.sin(2.0 * math.pi * periods * u)
        return sx + a * ux + b * nx, sy + a * uy + b * ny
    return path


def catmull_rom_path(points, closed=False):
    """Centripetal Catmull-Rom spline through ``points`` (C1 continuous)."""
    P = np.asarray(points, dtype=float)
    if closed:
        P = np.vstack([P[-1], P, P[0], P[1]])
    else:
        P = np.vstack([2 * P[0] - P[1], P, 2 * P[-1] - P[-2]])
    n_seg = len(P) - 3

    def seg_eval(i, t):
        p0, p1, p2, p3 = P[i], P[i + 1], P[i + 2], P[i + 3]
        alpha = 0.5

        def tj(ti, pa, pb):
            return ti + max(np.linalg.norm(pb - pa), 1e-6) ** alpha
        t0 = 0.0
        t1 = tj(t0, p0, p1)
        t2 = tj(t1, p1, p2)
        t3 = tj(t2, p2, p3)
        tt = t1 + (t2 - t1) * t[:, None]
        a1 = (t1 - tt) / (t1 - t0) * p0 + (tt - t0) / (t1 - t0) * p1
        a2 = (t2 - tt) / (t2 - t1) * p1 + (tt - t1) / (t2 - t1) * p2
        a3 = (t3 - tt) / (t3 - t2) * p2 + (tt - t2) / (t3 - t2) * p3
        b1 = (t2 - tt) / (t2 - t0) * a1 + (tt - t0) / (t2 - t0) * a2
        b2 = (t3 - tt) / (t3 - t1) * a2 + (tt - t1) / (t3 - t1) * a3
        return (t2 - tt) / (t2 - t1) * b1 + (tt - t1) / (t2 - t1) * b2

    def path(u):
        u = np.atleast_1d(np.asarray(u, dtype=float))
        if closed:
            u = np.mod(u, 1.0)
        else:
            u = np.clip(u, 0.0, 1.0)
        su = u * n_seg
        idx = np.minimum(np.floor(su).astype(int), n_seg - 1)
        t = su - idx
        out = np.empty((len(u), 2))
        for i in np.unique(idx):
            m = idx == i
            out[m] = seg_eval(i, t[m])
        return out[:, 0], out[:, 1]
    return path


def random_waypoints(start, goal, n=4, spread=1.0, seed=None):
    """Random intermediate waypoints scattered around the start->goal line."""
    rng = np.random.default_rng(seed)
    s, g = np.asarray(start, float), np.asarray(goal, float)
    d = g - s
    L = np.linalg.norm(d)
    u = d / L
    nrm = np.array([-u[1], u[0]])
    fr = np.sort(rng.uniform(0.15, 0.85, n))
    fr += rng.uniform(-0.05, 0.05, n)
    lat = rng.uniform(-spread, spread, n)
    wps = [s + f * d + l * nrm for f, l in zip(np.clip(fr, 0.05, 0.95), lat)]
    return [tuple(s)] + [tuple(w) for w in wps] + [tuple(g)]


def circle_path(start, yaw0, radius=1.0):
    """Counter-clockwise circle that starts at ``start`` tangent to yaw0."""
    sx, sy = start
    cx, cy = sx - radius * math.sin(yaw0), sy + radius * math.cos(yaw0)
    phi0 = yaw0 - math.pi / 2

    def path(u):
        a = phi0 + 2.0 * math.pi * np.asarray(u, dtype=float)
        return cx + radius * np.cos(a), cy + radius * np.sin(a)
    return path


def figure8_path(start, yaw0, size=1.5):
    """Lemniscate of Gerono x = A sin t, y = A/2 sin 2t, rotated so that it
    starts at ``start`` and its initial tangent is aligned with yaw0."""
    sx, sy = start
    A = size
    rot = yaw0 - math.pi / 4  # initial tangent of Gerono is 45 deg
    c, s = math.cos(rot), math.sin(rot)

    def path(u):
        t = 2.0 * math.pi * np.asarray(u, dtype=float)
        px, py = A * np.sin(t), 0.5 * A * np.sin(2 * t)
        return sx + c * px - s * py, sy + s * px + c * py
    return path


# --------------------------------------------------------------------------
# timing
# --------------------------------------------------------------------------

class SpeedProfile:
    """Smooth trapezoidal speed profile along arc length.

    The speed ramps with a smoothstep (3x^2 - 2x^3) so that acceleration is
    continuous and zero at the ends of each ramp.  Periodic trajectories only
    ramp up and then cruise forever.
    """

    def __init__(self, length, v_cruise, a_max, periodic=False):
        self.L = length
        self.periodic = periodic
        v = v_cruise
        # smoothstep peak acceleration = 1.5 v / Ta
        if not periodic and v * v * 1.5 / a_max > length:
            v = math.sqrt(length * a_max / 1.5)
        self.v = v
        self.Ta = 1.5 * v / a_max
        self.d_ramp = 0.5 * v * self.Ta
        if periodic:
            self.T = math.inf
        else:
            self.T = 2 * self.Ta + (length - 2 * self.d_ramp) / v

    def _ramp(self, t):
        x = min(max(t / self.Ta, 0.0), 1.0)
        s = self.v * self.Ta * (x ** 3 - 0.5 * x ** 4)
        sd = self.v * (3 * x * x - 2 * x ** 3)
        sdd = self.v / self.Ta * (6 * x - 6 * x * x)
        return s, sd, sdd

    def __call__(self, t):
        """Return (s, s_dot, s_ddot) at time t."""
        if t <= 0.0:
            return 0.0, 0.0, 0.0
        if t < self.Ta:
            return self._ramp(t)
        if self.periodic or t <= self.T - self.Ta:
            return self.d_ramp + self.v * (t - self.Ta), self.v, 0.0
        if t < self.T:
            s, sd, sdd = self._ramp(self.T - t)
            return self.L - s, sd, -sdd
        return self.L, 0.0, 0.0


class Trajectory:
    """Time-parameterised reference trajectory built from a geometric path."""

    def __init__(self, path, v_cruise=0.15, a_max=0.2, periodic=False,
                 laps=0, n_samples=4000, name=''):
        self.path = path
        self.periodic = periodic
        self.name = name
        self._du = 1e-5
        u = np.linspace(0.0, 1.0, n_samples)
        x, y = path(u)
        seg = np.hypot(np.diff(x), np.diff(y))
        self.u_tab = u
        self.s_tab = np.concatenate([[0.0], np.cumsum(seg)])
        self.length = float(self.s_tab[-1])
        self.profile = SpeedProfile(self.length, v_cruise, a_max, periodic)
        if periodic and laps > 0:
            # finite number of laps: treat total distance as the length
            self.total_length = laps * self.length
            self.duration = self.profile.Ta + (
                self.total_length - self.profile.d_ramp) / self.profile.v
        else:
            self.total_length = math.inf if periodic else self.length
            self.duration = self.profile.T
        # heading at the very start/end, used when v_r == 0
        self._theta_start = self._tangent(0.0)[0]
        self._theta_end = self._tangent(1.0 - 1e-6 if not periodic else 1.0)[0]

    # -- geometry ---------------------------------------------------------
    def _u_of_s(self, s):
        if self.periodic:
            s = s % self.length
        return float(np.interp(s, self.s_tab, self.u_tab))

    def _tangent(self, u):
        """Heading and curvature of the path at u (central differences)."""
        h = self._du
        if not self.periodic:
            u = min(max(u, h), 1.0 - h)
        xs, ys = self.path(np.array([u - h, u, u + h]))
        dx = (xs[2] - xs[0]) / (2 * h)
        dy = (ys[2] - ys[0]) / (2 * h)
        ddx = (xs[2] - 2 * xs[1] + xs[0]) / (h * h)
        ddy = (ys[2] - 2 * ys[1] + ys[0]) / (h * h)
        sp = math.hypot(dx, dy)
        theta = math.atan2(dy, dx)
        kappa = (dx * ddy - dy * ddx) / max(sp ** 3, 1e-12)
        return theta, kappa

    # -- public API -------------------------------------------------------
    def is_finished(self, t):
        return t >= self.duration

    def sample(self, t) -> ReferenceState:
        if not self.periodic and t >= self.duration:
            x, y = self.path(np.array([1.0]))
            return ReferenceState(float(x[0]), float(y[0]), self._theta_end)
        s, sd, sdd = self.profile(t)
        if self.periodic and math.isfinite(self.duration) and t >= self.duration:
            s, sd, sdd = self.total_length, 0.0, 0.0
        u = self._u_of_s(s)
        x, y = self.path(np.array([u]))
        theta, kappa = self._tangent(u)
        return ReferenceState(x=float(x[0]), y=float(y[0]), theta=theta,
                              v=sd, w=kappa * sd, dv=sdd)

    def end_point(self):
        x, y = self.path(np.array([1.0]))
        return float(x[0]), float(y[0])

    def sample_path(self, n=400):
        """Dense (x, y) polyline of the geometric path for visualisation."""
        x, y = self.path(np.linspace(0.0, 1.0, n))
        return np.asarray(x), np.asarray(y)


def make_trajectory(kind, start, start_yaw=0.0, goal=(2.0, 0.0), v_ref=0.15,
                    a_ref=0.2, radius=1.0, size=1.5, amplitude=0.4,
                    periods=1.0, n_random=4, spread=1.0, seed=None,
                    waypoints=None, laps=0) -> Trajectory:
    """Factory used by the ROS node, offline simulator and tests."""
    start = (float(start[0]), float(start[1]))
    goal = (float(goal[0]), float(goal[1]))
    if kind in ('line', 'sine', 'random') and math.hypot(
            goal[0] - start[0], goal[1] - start[1]) < 1e-3:
        raise ValueError('goal must differ from start for a %s trajectory' % kind)

    if kind == 'line':
        path, periodic = line_path(start, goal), False
    elif kind == 'sine':
        path, periodic = sine_path(start, goal, amplitude, periods), False
    elif kind == 'random':
        wps = random_waypoints(start, goal, n_random, spread, seed)
        path, periodic = catmull_rom_path(wps), False
    elif kind == 'waypoints':
        if not waypoints or len(waypoints) < 1:
            raise ValueError('waypoints trajectory needs at least one waypoint')
        pts = [start] + [tuple(p) for p in waypoints]
        if len(pts) == 2:
            path = line_path(pts[0], pts[1])
        else:
            path = catmull_rom_path(pts)
        periodic = False
    elif kind == 'circle':
        path, periodic = circle_path(start, start_yaw, radius), True
    elif kind == 'figure8':
        path, periodic = figure8_path(start, start_yaw, size), True
    else:
        raise ValueError('unknown trajectory type %r (choose from %s)'
                         % (kind, ', '.join(TRAJECTORY_TYPES)))
    return Trajectory(path, v_cruise=v_ref, a_max=a_ref, periodic=periodic,
                      laps=laps, name=kind)

