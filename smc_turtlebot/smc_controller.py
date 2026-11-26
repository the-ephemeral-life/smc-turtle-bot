"""Sliding Mode Controller for trajectory tracking of a differential-drive
(unicycle) robot such as the TurtleBot3.

Model
-----
Kinematics of the robot (pose q = [x, y, theta], inputs u = [v, w])::

    x_dot     = v cos(theta)
    y_dot     = v sin(theta)
    theta_dot = w

A reference robot (x_r, y_r, theta_r, v_r, w_r) obeys the same model.  The
tracking error expressed in the robot frame (Kanayama et al., 1990) is::

    | x_e |   |  cos(th)  sin(th)  0 | | x_r - x   |
    | y_e | = | -sin(th)  cos(th)  0 | | y_r - y   |
    | th_e|   |    0        0      1 | | th_r - th |

with error dynamics::

    x_e_dot  =  w y_e - v + v_r cos(th_e)
    y_e_dot  = -w x_e     + v_r sin(th_e)
    th_e_dot =  w_r - w

Sliding surfaces
----------------
::

    s1 = x_e
    s2 = th_e + atan(k0 * sigma(v_r) * y_e),   sigma(v) = v / sqrt(v^2 + eps^2)

sigma is a smooth sign function of the reference speed.  On s1 = 0 the
longitudinal error is zero.  On s2 = 0 the heading error is
th_e = -atan(k0 sigma y_e), which gives

    y_e_dot = -v_r sin(atan(k0 sigma(v_r) y_e)) ~= -k0 |v_r| y_e

whose sign is opposite to y_e for any v_r != 0 (forward *or* reverse), so the
lateral error also converges, with rate k0 |v_r|.  (The textbook choice
atan(k0 v_r y_e) only gives a rate of k0 v_r^2, i.e. ~7x slower at TurtleBot
speeds of 0.15 m/s.)

Reaching law
------------
Each surface is forced to obey ``s_dot = -Q s - P sw(s / phi)`` where sw is a
switching function (sign, saturation or tanh).  The saturation/tanh versions
form a boundary layer of width phi that suppresses chattering.  Solving
s1_dot and s2_dot for the inputs gives (A_y = d atan/d y_e, A_v = d atan/d v_r)::

    w = ( w_r + A_y v_r sin(th_e) + A_v v_r_dot + Q2 s2 + P2 sw(s2/phi2) )
        / ( 1 + A_y x_e )
    v = w y_e + v_r cos(th_e) + Q1 s1 + P1 sw(s1/phi1)

With V = 0.5 (s1^2 + s2^2) this gives V_dot = -sum(Q_i s_i^2 + P_i |s_i|) < 0
outside the boundary layer, so the surfaces are reached in finite time and
stay robust to matched bounded disturbances smaller than P_i.
"""

from dataclasses import dataclass
import math

from .utils import wrap_angle, clamp


@dataclass
class SMCGains:
    k0: float = 3.0      # lateral-error shaping gain in s2 [1/m]
    eps: float = 0.02    # smoothing of sigma(v_r) [m/s]
    q1: float = 1.0      # proportional reaching gain, s1
    p1: float = 0.15     # switching gain, s1  [m/s]
    q2: float = 3.0      # proportional reaching gain, s2
    p2: float = 0.6      # switching gain, s2  [rad/s]
    phi1: float = 0.05   # boundary layer width, s1 [m]
    phi2: float = 0.10   # boundary layer width, s2 [rad]
    switching: str = 'sat'   # 'sign' | 'sat' | 'tanh'


@dataclass
class RobotLimits:
    v_max: float = 0.22   # TurtleBot3 Burger max linear speed [m/s]
    v_min: float = -0.22  # allow reversing (set to 0.0 to forbid)
    w_max: float = 2.84   # TurtleBot3 Burger max angular speed [rad/s]


@dataclass
class ReferenceState:
    x: float
    y: float
    theta: float
    v: float = 0.0
    w: float = 0.0
    dv: float = 0.0       # reference linear acceleration


@dataclass
class SMCOutput:
    v: float
    w: float
    x_e: float
    y_e: float
    th_e: float
    s1: float
    s2: float


def switching_function(s: float, phi: float, kind: str) -> float:
    if kind == 'sign':
        return math.copysign(1.0, s) if s != 0.0 else 0.0
    if kind == 'tanh':
        return math.tanh(s / phi)
    # boundary-layer saturation (default)
    return clamp(s / phi, -1.0, 1.0)


def tracking_error(x, y, theta, ref: ReferenceState):
    """Kanayama tracking error in the robot frame."""
    dx, dy = ref.x - x, ref.y - y
    c, s = math.cos(theta), math.sin(theta)
    x_e = c * dx + s * dy
    y_e = -s * dx + c * dy
    th_e = wrap_angle(ref.theta - theta)
    return x_e, y_e, th_e


class SlidingModeController:
    """Kinematic sliding mode trajectory-tracking controller."""

    # lower bound on the (1 + A_y x_e) denominator to avoid singularities when
    # the robot is far ahead of the reference
    MIN_DENOMINATOR = 0.3

    def __init__(self, gains: SMCGains = None, limits: RobotLimits = None):
        self.gains = gains or SMCGains()
        self.limits = limits or RobotLimits()

    def sigma(self, v_r):
        """Smooth sign of the reference speed and its derivative."""
        e2 = self.gains.eps ** 2
        r = math.sqrt(v_r * v_r + e2)
        return v_r / r, e2 / (r ** 3)

    def surfaces(self, x_e, y_e, th_e, v_r):
        s1 = x_e
        s2 = th_e + math.atan(self.gains.k0 * self.sigma(v_r)[0] * y_e)
        return s1, s2

    def compute(self, x: float, y: float, theta: float,
                ref: ReferenceState) -> SMCOutput:
        g, lim = self.gains, self.limits
        x_e, y_e, th_e = tracking_error(x, y, theta, ref)
        s1, s2 = self.surfaces(x_e, y_e, th_e, ref.v)

        # partial derivatives of atan(k0 * sigma(v_r) * y_e)
        sig, dsig = self.sigma(ref.v)
        arg = g.k0 * sig * y_e
        den = 1.0 + arg * arg
        a_y = g.k0 * sig / den
        a_v = g.k0 * y_e * dsig / den

        num_w = (ref.w + a_y * ref.v * math.sin(th_e) + a_v * ref.dv
                 + g.q2 * s2 + g.p2 * switching_function(s2, g.phi2, g.switching))
        den_w = max(1.0 + a_y * x_e, self.MIN_DENOMINATOR)
        w = clamp(num_w / den_w, -lim.w_max, lim.w_max)

        v = (w * y_e + ref.v * math.cos(th_e)
             + g.q1 * s1 + g.p1 * switching_function(s1, g.phi1, g.switching))
        v = clamp(v, lim.v_min, lim.v_max)

        return SMCOutput(v=v, w=w, x_e=x_e, y_e=y_e, th_e=th_e, s1=s1, s2=s2)


@dataclass
class GoalGains:
    k_rho: float = 0.8      # linear gain on distance
    q: float = 2.0          # reaching gain on bearing surface
    p: float = 0.5          # switching gain on bearing surface
    phi: float = 0.15
    switching: str = 'sat'


class GoalRegulator:
    """Sliding-mode point stabiliser used once a finite trajectory has ended
    (v_r = 0 makes the tracking surface s2 lose authority over y_e).

    Polar error: rho = distance to goal, alpha = bearing of goal in robot
    frame.  Sliding surface s = alpha with reaching law
    w = Q s + P sw(s/phi);  v = k_rho * rho * cos(alpha) (drives forward only
    when roughly facing the goal).  A final in-place rotation aligns the
    heading if a goal yaw is requested.
    """

    def __init__(self, gains: GoalGains = None, limits: RobotLimits = None):
        self.gains = gains or GoalGains()
        self.limits = limits or RobotLimits()

    def compute(self, x, y, theta, gx, gy):
        g, lim = self.gains, self.limits
        dx, dy = gx - x, gy - y
        rho = math.hypot(dx, dy)
        alpha = wrap_angle(math.atan2(dy, dx) - theta)
        w = g.q * alpha + g.p * switching_function(alpha, g.phi, g.switching)
        v = g.k_rho * rho * max(0.0, math.cos(alpha)) ** 2
        return (clamp(v, 0.0, lim.v_max), clamp(w, -lim.w_max, lim.w_max),
                rho, alpha)

    def align(self, theta, goal_yaw):
        g, lim = self.gains, self.limits
        e = wrap_angle(goal_yaw - theta)
        w = g.q * e + g.p * switching_function(e, g.phi, g.switching)
        return clamp(w, -lim.w_max, lim.w_max), e
