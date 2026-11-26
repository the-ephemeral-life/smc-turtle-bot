# SMC Turtle-Bot: Sliding Mode trajectory tracking for TurtleBot3

Trajectory tracking control of a differential-drive TurtleBot3 using **Sliding
Mode Control (SMC)**, with LiDAR-based **obstacle avoidance**. It runs in
**ROS 2 Jazzy + Gazebo Harmonic** and deploys to a **real TurtleBot3** with the
same node; only the parameter file changes.

![Gazebo: figure-8 through obstacles](docs/images/gazebo_figure8_obstacles.png)

| Requirement | Where it is handled |
|---|---|
| Initial and goal positions may vary | `x y yaw` spawn and `goal_x goal_y goal_yaw` launch arguments. The trajectory is generated from the robot's actual pose at start-up ([`trajectories.py`](smc_turtlebot/trajectories.py)) |
| Random and desired trajectories | `line`, `sine`, `circle`, `figure8`, user `waypoints`, and `random` (smooth spline through random waypoints, seedable). Random obstacle worlds via `world:=random` |
| Obstacle avoidance | LiDAR corridor-check safety filter with a reference-time governor ([`obstacle_avoidance.py`](smc_turtlebot/obstacle_avoidance.py), [`tracker.py`](smc_turtlebot/tracker.py)) |
| Modelling and formulation | Unicycle model, Kanayama error dynamics, sliding surfaces, reaching law, Lyapunov proof (see [Modelling and control design](#modelling-and-control-design)) |
| Sensor data acquisition and feedback | `/odom` pose feedback, `/imu` gyro fusion, `/scan` LiDAR with TF-resolved mounting pose, sensor watchdogs, CSV logging and live `smc/*` topics ([`smc_node.py`](smc_turtlebot/smc_node.py)) |

---

## Contents

- [Repository layout](#repository-layout)
- [Installation](#installation)
- [Running the simulation](#running-the-simulation)
- [Running on a real TurtleBot3](#running-on-a-real-turtlebot3)
- [Modelling and control design](#modelling-and-control-design)
- [Sensor data and feedback](#sensor-data-and-feedback)
- [Results](#results)
- [Parameters](#parameters)
- [Testing](#testing)
- [Troubleshooting](#troubleshooting)

---

## Repository layout

```
smc-turtle-bot/                    ament_python package "smc_turtlebot"
├── smc_turtlebot/
│   ├── smc_controller.py          SMC tracking law + SMC goal regulator (no ROS)
│   ├── trajectories.py            reference generation (line/sine/random/waypoints/circle/figure8)
│   ├── obstacle_avoidance.py      LiDAR safety filter (no ROS)
│   ├── tracker.py                 phases, reference-time governor, rate limits (no ROS)
│   ├── smc_node.py                ROS 2 node: sensors -> tracker -> cmd_vel, feedback topics
│   ├── simulation.py              offline closed-loop simulator (same code as the node)
│   ├── world_gen.py               Gazebo world generator (fixed and random obstacles)
│   └── plot_log.py                plots + metrics from the node's CSV logs
├── launch/
│   ├── sim.launch.py              Gazebo + bridge + robot + controller + RViz
│   └── real_robot.launch.py       controller for a physical TurtleBot3
├── config/
│   ├── sim.yaml                   controller parameters (simulation)
│   ├── real_robot.yaml            controller parameters (hardware, conservative)
│   └── bridge.yaml                ros_gz_bridge topic map
├── urdf/smc_burger.urdf.xacro     TurtleBot3-Burger-sized robot with Gazebo plugins
├── worlds/                        empty, obstacles, random_example
├── rviz/                          RViz configs (sim: world frame, real: odom frame)
├── test/                          pytest suite (52 tests)
└── docs/images/                   figures used in this README
```

The control logic (`smc_controller`, `trajectories`, `obstacle_avoidance`,
`tracker`) has **no ROS dependency**. The ROS node, the offline simulator and
the unit tests all run the exact same code.

## Installation

Tested on **Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic (gz-sim 8)**.

```bash
# ROS 2 Jazzy desktop + Gazebo Harmonic integration
sudo apt install ros-jazzy-desktop ros-jazzy-ros-gz ros-jazzy-xacro \
                 ros-jazzy-robot-state-publisher python3-numpy python3-matplotlib

mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
git clone https://github.com/the-ephemeral-life/smc-turtle-bot.git
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

> **Python virtualenvs:** deactivate any active venv before `colcon build` and
> before launching. ROS 2 must use the system `/usr/bin/python3`, which has
> `rclpy`.

The repo ships its own robot model, so the `turtlebot3_*` packages are **not**
required for simulation. On the real robot you need the standard
`turtlebot3_bringup` (see below).

## Running the simulation

```bash
# default: obstacle course, random trajectory from (0,0) to (4,1.5), Gazebo GUI + RViz
ros2 launch smc_turtlebot sim.launch.py
```

**Different initial and goal positions:**

```bash
ros2 launch smc_turtlebot sim.launch.py x:=-1 y:=-1 yaw:=0.8 \
    trajectory:=line goal_x:=3 goal_y:=2 goal_yaw:=1.57
```

**Desired trajectories:**

```bash
ros2 launch smc_turtlebot sim.launch.py world:=empty trajectory:=figure8 laps:=2
ros2 launch smc_turtlebot sim.launch.py world:=empty trajectory:=circle
ros2 launch smc_turtlebot sim.launch.py trajectory:=sine goal_x:=4 goal_y:=0
# user waypoints (world frame): set them in config/sim.yaml or your own params_file, e.g.
#   trajectory: {type: waypoints, waypoints_x: [1.0, 2.0, 3.0], waypoints_y: [1.0, -0.5, 0.5]}
ros2 launch smc_turtlebot sim.launch.py trajectory:=waypoints params_file:=my_waypoints.yaml
```

**Random trajectories and random worlds:**

```bash
ros2 launch smc_turtlebot sim.launch.py trajectory:=random            # new path every run
ros2 launch smc_turtlebot sim.launch.py trajectory:=random traj_seed:=3   # reproducible
ros2 launch smc_turtlebot sim.launch.py world:=random n_obstacles:=10 world_seed:=7 \
    x:=-1 y:=0.5 goal_x:=3.5 goal_y:=-0.5
```

The launch file warns if the spawn pose or goal lies inside an obstacle of the
chosen world.

**Other options:** `avoidance:=false`, `v_ref:=0.2`, `gui:=false` (headless),
`rviz:=false`, `controller:=false` (only the robot in Gazebo),
`log_csv:=/tmp/run.csv`, `params_file:=my.yaml`. Run
`ros2 launch smc_turtlebot sim.launch.py --show-args` for the full list.

In RViz the grey line is the reference path, blue is the driven path, the green
arrow is the moving reference pose, red dots are the LiDAR scan, and the orange
arrow appears while the avoidance filter is steering.

**Analysing a run:**

```bash
ros2 launch smc_turtlebot sim.launch.py log_csv:=/tmp/run.csv
ros2 run smc_turtlebot plot_log /tmp/run.csv --world src/smc-turtle-bot/worlds/obstacles.sdf --out run.png
```

**Offline simulator** (no Gazebo, useful for tuning gains in seconds):

```bash
ros2 run smc_turtlebot offline_sim --traj figure8 --offset -0.5 0.4 1.5 \
    --disturbance 0.3 --noise 0.005 --plot fig8.png
ros2 run smc_turtlebot offline_sim --traj random --obstacles 7 --seed 3 --show
```

## Running on a real TurtleBot3

The controller node is the same one used in simulation. Only the parameter
file changes: [`config/real_robot.yaml`](config/real_robot.yaml) lowers
speeds and gains, widens the boundary layers and safety margins, and works in
the `odom` frame.

### What runs where

```
 TurtleBot3 (Raspberry Pi, "SBC")            Remote PC (your laptop)
 ┌──────────────────────────────┐   Wi-Fi    ┌──────────────────────────────┐
 │ turtlebot3_bringup           │  ROS 2 DDS │ smc_turtlebot                │
 │  - turtlebot3_node (OpenCR)  │ ─────────► │  real_robot.launch.py        │
 │      /odom  /imu  /tf        │  /odom     │   smc_tracker node           │
 │  - LiDAR driver   /scan      │  /scan     │  RViz (optional)             │
 │  - robot_state_publisher     │ ◄───────── │                              │
 │      subscribes /cmd_vel     │  /cmd_vel  │                              │
 └──────────────────────────────┘            └──────────────────────────────┘
```

The controller normally runs on the PC. It can also run on the Raspberry Pi
itself (install this package there too); that removes Wi-Fi latency from the
control loop.

### 1. Prerequisites

| | |
|---|---|
| Robot | TurtleBot3 Burger (default config). Waffle / Waffle Pi: see [Other models](#other-turtlebot3-models) |
| Robot software | Ubuntu 24.04 + ROS 2 Jazzy + TurtleBot3 packages on the SBC, OpenCR firmware flashed. Follow the official **ROBOTIS TurtleBot3 e-Manual → Quick Start Guide (Jazzy)**: "SBC Setup" and "OpenCR Setup". Humble also works; the node then publishes `Twist` automatically |
| Remote PC | Ubuntu 24.04 + ROS 2 Jazzy, this package built as in [Installation](#installation) (Gazebo is not needed) |
| Network | Robot and PC on the same Wi-Fi network; a router that allows multicast, so DDS discovery works |
| Space | At least 2 m × 2 m of flat, clear floor; a battery above ~11 V |

### 2. One-time setup

**On the robot (SBC)**, add to `~/.bashrc`:

```bash
source /opt/ros/jazzy/setup.bash
source ~/turtlebot3_ws/install/setup.bash
export ROS_DOMAIN_ID=30             # any number 0-101, same on both machines
export TURTLEBOT3_MODEL=burger
export LDS_MODEL=LDS-02             # or LDS-01, the LiDAR fitted to your robot
```

**On the PC**, add to `~/.bashrc`:

```bash
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=30             # must match the robot
```

Deactivate any Python virtualenv on the PC before running ROS commands.

### 3. Bring up the robot

Place the robot where you want the trajectory to **start**, facing the
direction you want to be **+x**. The odometry frame is created at this pose
when bringup starts. All goals and waypoints are given in this frame, in
metres: x forward, y to the left.

SSH into the robot and start the drivers:

```bash
ssh ubuntu@<robot-ip>
ros2 launch turtlebot3_bringup robot.launch.py
```

To restart from a new start pose, stop bringup with Ctrl-C, move the robot,
and launch it again. This resets odometry to zero.

### 4. Check the connection (on the PC)

```bash
ros2 topic list                      # must show /odom /scan /imu /cmd_vel /tf
ros2 topic hz /odom                  # roughly 20-30 Hz
ros2 topic hz /scan                  # roughly 5 Hz
ros2 topic info /cmd_vel -v          # shows Twist (Humble) or TwistStamped (Jazzy)
ros2 run tf2_ros tf2_echo base_footprint base_scan   # LiDAR mounting pose
```

If `ros2 topic list` shows nothing from the robot, see
[Real-robot troubleshooting](#real-robot-troubleshooting).

Optional: test that the robot obeys commands by driving it with the
keyboard (`ros2 run turtlebot3_teleop teleop_keyboard`, from the
`turtlebot3_teleop` package), then restart bringup to reset odometry.

### 5. Pre-flight checklist

- [ ] Robot on the floor (not on a table), wheels free, battery charged.
- [ ] The whole trajectory area is clear, plus ~0.5 m around it.
- [ ] Obstacles you want avoided are **taller than the LiDAR** (≈ 18-20 cm
      above the floor on a Burger). Lower objects (cables, books, door sills)
      are invisible to the LiDAR and will be hit.
- [ ] No glass, mirrors or very dark/shiny surfaces near the path; the
      LDS LiDAR does not see them reliably.
- [ ] A second terminal is open with the stop command ready (step 7).
- [ ] Someone can physically catch / lift the robot.

### 6. Start the controller

```bash
ros2 launch smc_turtlebot real_robot.launch.py trajectory:=line goal_x:=1.0 goal_y:=0.0 rviz:=true
```

The node starts in the **stopped** state (`auto_start: false`) and waits.
Watch the log for:

```
Publishing geometry_msgs/TwistStamped on /cmd_vel
LiDAR frame base_scan at (-0.032, 0.000, 0.00 rad) in base_footprint
Stopping robot: disabled via smc/enable
```

In RViz (fixed frame `odom`) you should see the robot model and the laser
scan. The reference path appears once tracking starts.

### 7. Go / stop

In a second terminal:

```bash
# start tracking
ros2 topic pub --once /smc/enable std_msgs/msg/Bool "data: true"

# stop immediately (tracking pauses; publishing true again resumes)
ros2 topic pub --once /smc/enable std_msgs/msg/Bool "data: false"

# watch progress: TRACK -> (REJOIN) -> GOAL -> (ALIGN) -> DONE
ros2 topic echo /smc/status
```

Pressing Ctrl-C in the controller terminal also stops the robot: the node
sends a zero-velocity command before it exits. The robot also stops by itself
if `/odom` or `/scan` stop arriving (e.g. a Wi-Fi dropout) and resumes when
they come back.

After the robot reports `DONE`, it stays stopped. To run again, stop the
controller, reposition the robot, restart bringup (resets odometry) and
start from step 6.

### 8. Trajectories on the real robot

Start small and increase difficulty:

```bash
# 1 m straight line
ros2 launch smc_turtlebot real_robot.launch.py trajectory:=line goal_x:=1.0 goal_y:=0.0

# line to a point at the side, ending facing +y
ros2 launch smc_turtlebot real_robot.launch.py trajectory:=line goal_x:=1.2 goal_y:=0.8 goal_yaw:=1.57

# sine wave (amplitude 0.25 m)
ros2 launch smc_turtlebot real_robot.launch.py trajectory:=sine goal_x:=2.0 goal_y:=0.0

# random smooth path (fixed seed makes it repeatable)
ros2 launch smc_turtlebot real_robot.launch.py trajectory:=random goal_x:=2.0 goal_y:=0.5 traj_seed:=4

# circle: starts at the robot and curves to the LEFT (radius 0.6 m), keep ~1.3 m free on the left
ros2 launch smc_turtlebot real_robot.launch.py trajectory:=circle
# figure-8: centred on the start point, lobes reach ~0.8 m diagonally in front of
# AND behind the robot, keep a 2 m x 2 m area around the robot free
ros2 launch smc_turtlebot real_robot.launch.py trajectory:=figure8
```

Other launch arguments: `v_ref:=0.08` (slower), `avoidance:=false`,
`auto_start:=true`, `cmd_vel_stamped:=true|false`, `params_file:=my.yaml`.

For **custom waypoints**, or to change circle radius, figure-8 size, sine
amplitude and so on, copy `config/real_robot.yaml`, edit it, and pass it with
`params_file:=`:

```yaml
smc_tracker:
  ros__parameters:
    trajectory:
      type: waypoints
      waypoints_x: [0.8, 1.6, 2.0]   # odom frame, metres
      waypoints_y: [0.4, -0.3, 0.5]
      radius: 0.6                    # circle
      size: 0.8                      # figure-8
```

(Copy the whole file; it carries all the other parameters too.)

### 9. Obstacle avoidance test

Place a box (taller than ~20 cm, at least ~15 cm wide) on the path of a 2 m
line, about 1 m in front of the robot:

```bash
ros2 launch smc_turtlebot real_robot.launch.py trajectory:=line goal_x:=2.0 goal_y:=0.0 rviz:=true
```

In RViz an orange arrow shows the detour heading while avoidance is active.
The robot should go around the box and rejoin the line. If it detours too
early or too close, adjust `avoidance.check_distance` and
`avoidance.safety_margin`.

### 10. Logs and plots

Every run is logged to `~/smc_logs/run_<date>_<time>.csv` on the machine
running the controller:

```bash
ros2 run smc_turtlebot plot_log ~/smc_logs/run_20261126_150000.csv --out real_run.png
```

This prints RMS / max tracking error, time spent avoiding, closest obstacle
and final phase, and plots the path, errors, sliding surfaces and commands.
Positions come from odometry. For an independent measurement, mark the
start and goal on the floor with tape and measure the final position with a
tape measure.

### Deployment safety features

- **cmd_vel type auto-detection.** TurtleBot3 on Jazzy subscribes to
  `geometry_msgs/TwistStamped`, on Humble to `Twist`. The node inspects the
  subscriber on `/cmd_vel` and publishes the matching type. If bringup is not
  running yet it waits 3 s, then falls back on `ROS_DISTRO`. Override with
  `cmd_vel_stamped:=true|false`.
- **Watchdogs.** The robot stops if `/odom` is older than 0.3 s or `/scan`
  older than 0.6 s, and resumes when data returns.
- **Software enable** (`/smc/enable`), with `auto_start: false` by default on
  hardware.
- **Limits.** Velocity and acceleration limits sit below the hardware limits
  (0.15 m/s, 1.5 rad/s). Braking is allowed three times harder than
  accelerating.
- **LiDAR handling.** Invalid LiDAR returns (0, inf, NaN, out of range) are
  ignored, which matters on LDS-01/LDS-02. The LiDAR mounting pose is read
  from TF (`base_footprint -> base_scan`), with a fallback parameter.

### Tuning on hardware

| Symptom | Change |
|---|---|
| Robot wiggles / chatters around the path | increase `smc.phi2` and `smc.phi1` (boundary layer), or decrease `smc.p2` |
| Robot lags behind or cuts corners | increase `smc.q2` and `smc.k0`; lower `v_ref` |
| Slow to correct sideways offset | increase `smc.k0` |
| Jerky starts / stops | lower `limits.a_lin_max` and `limits.a_ang_max` |
| Stops short of the goal | increase `goal.tolerance` slightly (wheel slip), or `goal.k_rho` |
| Turns away from obstacles too early | lower `avoidance.check_distance` |
| Gets too close to obstacles | increase `avoidance.safety_margin` / `avoidance.stop_distance` |

Wheel odometry drifts a few centimetres per metre, more on smooth or dusty
floors. The node takes its pose from an `nav_msgs/Odometry` topic. For
room-scale accuracy, publish a map-referenced odometry (for example from
`robot_localization` fusing AMCL), point `topics.odom` at it, and set
`world_frame: map`.

### Other TurtleBot3 models

For a **Waffle / Waffle Pi**, set `TURTLEBOT3_MODEL=waffle` (or `waffle_pi`)
on the robot. In your copy of `real_robot.yaml` set:

```yaml
    avoidance:
      robot_radius: 0.22
    limits:
      w_max: 1.5          # hardware limit 1.82 rad/s
```

If the `base_footprint -> base_scan` transform is unavailable, also set
`avoidance.scan_frame_fallback` to the LiDAR position `[x, y, yaw]`.

### Real-robot troubleshooting

| Problem | Fix |
|---|---|
| PC does not see the robot's topics | same `ROS_DOMAIN_ID` on both machines; both on the same subnet; `ROS_AUTOMATIC_DISCOVERY_RANGE` must not be `LOCALHOST`/`OFF`; check the firewall (`sudo ufw status`); some campus / guest Wi-Fi block multicast, so use a dedicated router or phone hotspot |
| Log says `Stopping robot: laser scan timeout` | LiDAR not running: check `LDS_MODEL` on the robot and `ros2 topic hz /scan`; on a weak Wi-Fi link raise `scan_timeout` |
| Log says `odometry timeout` | bringup not running or OpenCR not connected (`ls /dev/ttyACM0` on the robot) |
| Node publishes but robot does not move | wrong message type: compare the log line `Publishing ... on /cmd_vel` with `ros2 topic info /cmd_vel -v` and set `cmd_vel_stamped:=true` or `false` |
| Robot never starts | it waits for `/smc/enable` (step 7), or the start delay is still running |
| Robot drives in the wrong direction | goals are in the odom frame created at bringup; restart bringup at the intended start pose |
| `Package 'smc_turtlebot' not found` | `source ~/ros2_ws/install/setup.bash` in that terminal |

---

## Modelling and control design

### Kinematic model

The TurtleBot3 is a differential-drive robot. With pose $q=[x, y, \theta]^T$
and inputs $u=[v, \omega]^T$ (linear and angular velocity), the nonholonomic
unicycle model is

$$
\dot x = v\cos\theta,\qquad \dot y = v\sin\theta,\qquad \dot\theta = \omega .
$$

The wheel speeds follow from $\omega_{R,L} = (v \pm \omega\,b/2)/r$, with
$r = 0.033$ m and $b = 0.160$ m (Burger). This conversion is done by the
TurtleBot3 firmware and by the Gazebo `DiffDrive` plugin.

### Reference trajectory

A virtual reference robot $(x_r, y_r, \theta_r)$ with inputs $(v_r, \omega_r)$
obeys the same model. Every trajectory is a smooth geometric path $P(u)$,
re-parameterised by arc length $s$ and timed with a smooth trapezoidal speed
profile $s(t)$, where the ramps use a smoothstep so acceleration is continuous.
This gives

$$
\theta_r = \operatorname{atan2}(P'_y, P'_x),\qquad v_r = \dot s,\qquad
\omega_r = \kappa(s)\,\dot s,\qquad \dot v_r = \ddot s ,
$$

where $\kappa$ is the path curvature. The random trajectory is a centripetal
Catmull-Rom spline through random waypoints scattered around the start-goal
line.

### Error dynamics

The tracking error expressed in the robot frame (Kanayama et al., 1990) is

$$
\begin{bmatrix} x_e \\ y_e \\ \theta_e \end{bmatrix} =
\begin{bmatrix} \cos\theta & \sin\theta & 0 \\ -\sin\theta & \cos\theta & 0 \\ 0 & 0 & 1 \end{bmatrix}
\begin{bmatrix} x_r - x \\ y_r - y \\ \theta_r - \theta \end{bmatrix}
$$

and its derivative gives the error dynamics

$$
\dot x_e = \omega y_e - v + v_r\cos\theta_e,\qquad
\dot y_e = -\omega x_e + v_r\sin\theta_e,\qquad
\dot\theta_e = \omega_r - \omega .
$$

### Sliding surfaces

$$
s_1 = x_e, \qquad s_2 = \theta_e + \arctan\big(k_0\,\sigma(v_r)\,y_e\big), \qquad
\sigma(v_r) = \frac{v_r}{\sqrt{v_r^2+\varepsilon^2}} .
$$

On $s_1 = 0$ the along-track error is zero. On $s_2 = 0$ the heading error is
forced to $\theta_e = -\arctan(k_0\sigma y_e)$. Substituting this gives

$$
\dot y_e = -v_r \sin\!\big(\arctan(k_0\sigma(v_r) y_e)\big) \approx -k_0 |v_r|\, y_e ,
$$

so the cross-track error decays whenever $v_r \neq 0$, **driving forwards or
backwards**. $\sigma$ is a smooth sign function. The common textbook choice
$\arctan(k_0 v_r y_e)$ only gives a decay rate of $k_0 v_r^2$, about 7× slower
at TurtleBot speeds (0.15 m/s). In testing that version took about 50 s to
remove a 0.5 m lateral offset; this one takes about 7 s.

### Reaching law and control law

Each surface is forced to obey the exponential-plus-constant reaching law

$$
\dot s_i = -Q_i s_i - P_i\,\mathrm{sat}(s_i/\phi_i), \qquad Q_i, P_i > 0 .
$$

Differentiating the surfaces and solving for the inputs (with
$A_y = \partial s_2/\partial y_e$ and $A_v = \partial s_2/\partial v_r$) gives

$$
\omega = \frac{\omega_r + A_y v_r \sin\theta_e + A_v \dot v_r + Q_2 s_2 + P_2\,\mathrm{sat}(s_2/\phi_2)}{1 + A_y x_e}
$$

$$
v = \omega y_e + v_r\cos\theta_e + Q_1 s_1 + P_1\,\mathrm{sat}(s_1/\phi_1),
$$

followed by saturation to the robot's velocity limits. The denominator is
bounded below (0.3) to avoid a singularity when the robot is far ahead of the
reference. The unit test `test_reaching_law_holds_without_saturation` checks
numerically that the implemented law produces exactly this $\dot s$.

### Stability

With $V = \tfrac12(s_1^2 + s_2^2)$,

$$
\dot V = -\sum_i \big(Q_i s_i^2 + P_i |s_i|\big) < 0 \quad \text{outside the boundary layer},
$$

so the surfaces are reached in finite time. They stay invariant despite
bounded matched disturbances $|d_i| < P_i$ (wheel slip, actuator lag,
unmodelled dynamics). On the surfaces, the reduced dynamics above make
$(x_e, y_e, \theta_e) \to 0$.

### Chattering

The ideal `sign` function makes the input switch at high frequency, which
excites the motors and the gearbox. The default is a **boundary-layer
saturation** `sat(s/φ)`; `tanh` and `sign` are also available through
`smc.switching`. Inside the layer the law becomes a high-gain linear
feedback. The real-robot config uses wider layers.

### Goal regulation

When a finite trajectory ends, $v_r = 0$ and $s_2$ loses authority over $y_e$
(the nonholonomic constraint). The tracker then switches to a sliding-mode
**point stabiliser** in polar coordinates. The sliding surface is the bearing
$\alpha$ to the goal, with $\omega = Q\alpha + P\,\mathrm{sat}(\alpha/\phi)$
and $v = k_\rho \rho \cos^2\alpha$. If `goal_yaw` is set, the tracker finishes
with an in-place rotation.
Phases: `TRACK → (REJOIN) → GOAL → ALIGN → DONE`.

### Obstacle avoidance and the reference-time governor

The avoidance is a **minimally invasive safety filter** on the SMC output:

1. The direction the SMC command is about to drive in is checked against a
   corridor of width $2(r_{robot} + \text{margin})$ built from the LiDAR
   points. If it is clear, the SMC command passes **unchanged**, so tracking is
   unaffected when there are no obstacles.
2. If blocked, a fan of candidate headings is scored by angular distance to a
   **look-ahead point on the reference** (2 s ahead). The robot then steers
   around the obstacle towards where the trajectory continues. A
   side-switching penalty and a low-pass filter on the heading stop the robot
   dithering between left and right.
3. The filter stays latched until there is a clear line of sight to the
   target. Speed scales with free distance, the robot stops when something is
   inside `stop_distance`, and it rotates in place if fully boxed in.

During a detour the robot falls behind, so the **reference time is governed**:
it advances at rate $r \in [0, 1]$. The rate drops from 1 to 0 as the
position error grows from `e_slow` to `e_pause`, and stays at least
`min_rate_avoiding` while avoiding, so a reference that passes *through* an
obstacle cannot deadlock. If the robot is more than `e_pause` from the
reference (large initial offset, long detour), it enters **REJOIN**: the
point stabiliser drives it back to the paused reference, and SMC tracking
resumes once it is within $0.75\,e_{pause}$.

![Offline: obstacle on a straight line](docs/images/offline_blocked_line.png)

## Sensor data and feedback

| Topic | Type | Use |
|---|---|---|
| `/odom` | `nav_msgs/Odometry` | pose feedback $(x, y, \theta)$ for the SMC (wheel odometry, IMU-fused on TurtleBot3) |
| `/imu` | `sensor_msgs/Imu` | optional complementary filter: integrate the gyro yaw rate and correct slowly with odometry yaw (`imu.use`, `imu.alpha`) |
| `/scan` | `sensor_msgs/LaserScan` | obstacle points, transformed to `base_footprint` using the TF of the scan frame |
| `/tf`, `/tf_static` | | LiDAR mounting pose; in simulation also `world → odom` (spawn pose) |
| `/ground_truth/odom` | `nav_msgs/Odometry` | simulation only: Gazebo true pose, for evaluation |
| `/cmd_vel` | `Twist` / `TwistStamped` | output |
| `/smc/state` | `std_msgs/Float64MultiArray` | live feedback: `t_ref, x_r, y_r, theta_r, v_r, w_r, x, y, theta, x_e, y_e, theta_e, s1, s2, v_cmd, w_cmd, v_smc, w_smc, avoid_active, min_obstacle_dist, governor_rate, phase` (labels in `layout.dim[0].label`) |
| `/smc/status` | `std_msgs/String` | current phase / stop reason |
| `/smc/reference_path`, `/smc/actual_path`, `/smc/reference_pose`, `/smc/markers` | | RViz visualisation |
| `/smc/enable` | `std_msgs/Bool` (input) | start / stop |

All sensor subscriptions use the sensor-data QoS (best effort), which is
compatible with both reliable and best-effort publishers. The simulated
sensors match the real ones: 360-sample LiDAR (0.12–3.5 m, σ = 1 cm noise),
100 Hz IMU with gyro noise, and 30 Hz wheel odometry.

## Results

**Offline closed loop** (actuator lag τ = 0.1 s, `python3 -m smc_turtlebot.simulation`):

| Trajectory | RMS position error | Max error | Final goal error |
|---|---|---|---|
| line | 1.2 mm | 5.3 mm | 3.5 mm |
| circle | 0.8 mm | 5.2 mm | 1.5 mm |
| figure-8 | 0.9 mm | 5.2 mm | 0.8 mm |
| sine | 3.3 mm | 15.9 mm | 3.7 mm |
| random | 3.1 mm | 16.8 mm | 3.5 mm |
| figure-8, initial error (−0.5 m, 0.4 m, 1.5 rad) + 0.3 rad/s disturbance + noise | 10.3 mm (steady state) | | 9 mm |

Across 100 random obstacle fields (5 trajectory types × 20 seeds, with noise
and disturbances) there were **no collisions** and every run reached its goal.
The minimum clearance was 6.9 cm.

![Offline: figure-8 with initial error and disturbance](docs/images/offline_figure8_disturbance.png)

**Gazebo Harmonic** (CSV logs from `smc_tracker`; the error statistics include
the intentional deviations during detours):

| Scenario | RMS error | Max error | Time avoiding | Closest LiDAR return | Result |
|---|---|---|---|---|---|
| line (−1,−1,0.8) → (3,2), goal yaw 1.57, empty world | 1.4 mm | 4.3 mm | 0 % | | DONE; ground-truth goal error 7 mm |
| random trajectory, obstacle course | 0.14 m | 0.34 m | 23 % | 0.26 m | DONE, no contact |
| figure-8, obstacle course | 0.22 m | 0.51 m | 38 % | 0.17 m | DONE, no contact |
| random world (9 obstacles), random trajectory | 0.30 m | 0.50 m | 50 % | 0.17 m | DONE, no contact |
| circle (r = 1 m) from (0.3, −1.0), `random_example` world | 0.24 m | 0.56 m | 30 % | 0.17 m | DONE, no contact |

| | |
|---|---|
| ![](docs/images/gazebo_random_obstacles.png) | ![](docs/images/gazebo_random_world.png) |
| ![](docs/images/gazebo_line_offset.png) | ![](docs/images/gazebo_circle_random_example.png) |

The real-robot configuration and launch file were exercised end to end
against Gazebo standing in for the hardware: wall-clock time, `odom` frame,
cmd_vel type auto-detection, the `/smc/enable` start/stop gate, and logging.
Results on a physical TurtleBot3 depend on floor, battery and odometry
quality; add your own runs here.

## Parameters

All parameters are in [`config/sim.yaml`](config/sim.yaml) and
[`config/real_robot.yaml`](config/real_robot.yaml). The most important ones:

| Parameter | Meaning |
|---|---|
| `smc.k0` | cross-track convergence gain in $s_2$ (rate ≈ $k_0 \lvert v_r\rvert$) |
| `smc.q1`, `smc.q2` | proportional reaching gains |
| `smc.p1`, `smc.p2` | switching gains: robustness margin against disturbances |
| `smc.phi1`, `smc.phi2` | boundary-layer widths (chattering vs. precision) |
| `smc.switching` | `sat` (default), `tanh`, `sign` |
| `trajectory.*` | type, goal, `v_ref`, `a_ref`, shape parameters, `random_seed`, `laps` |
| `limits.*` | velocity and acceleration limits |
| `avoidance.*` | robot radius, safety margin, check/stop/slow distances, detour speed |
| `governor.*` | `e_slow`, `e_pause`, `min_rate_avoiding` |
| `goal.*` | goal tolerance, final yaw, point-stabiliser gains |
| `odom_origin.*` | pose of the odom frame in the world frame (set automatically in simulation) |
| `cmd_vel_stamped` | `auto` / `true` / `false` |
| `auto_start`, `start_delay`, `odom_timeout`, `scan_timeout`, `log_csv` | execution and safety |

## Testing

```bash
cd ~/ros2_ws && colcon test --packages-select smc_turtlebot && colcon test-result --verbose
# or directly:
cd src/smc-turtle-bot && python3 -m pytest -q test
```

The 52 tests cover:
- the error transform and the exact reaching law;
- convergence from large initial errors under disturbance, and reverse tracking;
- consistency between trajectory and kinematics for every trajectory type;
- different start and goal positions;
- the avoidance filter (detour side, boxed-in case, invalid ranges, sensor offset);
- collision-free runs over random obstacle fields;
- goal-yaw alignment and the governor.

## Troubleshooting

- **The robot doesn't move in Gazebo.** Check `ros2 topic echo /smc/status`.
  `STOPPED: laser scan timeout` means the GPU LiDAR isn't rendering: check
  your GPU drivers, or try `export LIBGL_ALWAYS_SOFTWARE=1`.
- **`ModuleNotFoundError: rclpy` / `catkin_pkg`.** A Python venv is active;
  deactivate it and rebuild.
- **The real robot ignores commands.** Check `ros2 topic info /cmd_vel -v`. If
  both `Twist` and `TwistStamped` appear, set `cmd_vel_stamped` explicitly.
  Also check that the `ROS_DOMAIN_ID` matches on both machines.
- **Oscillation on hardware.** Increase `smc.phi2`, decrease `smc.p2` /
  `smc.q2`, or lower `v_ref`.
- **The robot detours too early or too late.** Tune
  `avoidance.check_distance` and `avoidance.safety_margin`.

## License

MIT, see [LICENSE](LICENSE).
