"""ROS 2 node: SMC trajectory tracking with LiDAR obstacle avoidance.

Subscribes
    odom   (nav_msgs/Odometry)       pose + velocity feedback
    scan   (sensor_msgs/LaserScan)   obstacle detection
    imu    (sensor_msgs/Imu)         optional yaw-rate fusion
    smc/enable (std_msgs/Bool)       software run/stop switch

Publishes
    cmd_vel (geometry_msgs/Twist or TwistStamped, auto-detected)
    smc/reference_path, smc/actual_path (nav_msgs/Path)
    smc/reference_pose (geometry_msgs/PoseStamped)
    smc/state   (std_msgs/Float64MultiArray, layout in STATE_FIELDS)
    smc/status  (std_msgs/String)
    smc/markers (visualization_msgs/MarkerArray)

The same node runs in Gazebo and on a real TurtleBot3; only parameters
change (see config/sim.yaml and config/real_robot.yaml).
"""

import csv
import math
import os
import signal
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.qos import (QoSProfile, QoSDurabilityPolicy, QoSReliabilityPolicy,
                       QoSHistoryPolicy, qos_profile_sensor_data)
from rclpy.duration import Duration
from rclpy.time import Time

from geometry_msgs.msg import Twist, TwistStamped, PoseStamped, Point
from nav_msgs.msg import Odometry, Path
from sensor_msgs.msg import LaserScan, Imu
from std_msgs.msg import Bool, String, Float64MultiArray, MultiArrayDimension
from visualization_msgs.msg import Marker, MarkerArray
from tf2_ros import Buffer, TransformListener

from .smc_controller import (SlidingModeController, SMCGains, RobotLimits,
                             GoalRegulator, GoalGains)
from .obstacle_avoidance import ObstacleAvoidance, AvoidanceParams
from .trajectories import make_trajectory
from .tracker import TrajectoryTracker, TrackerConfig
from .utils import (wrap_angle, yaw_from_quaternion, quaternion_from_yaw,
                    transform_pose)

STATE_FIELDS = ['t_ref', 'x_r', 'y_r', 'theta_r', 'v_r', 'w_r',
                'x', 'y', 'theta', 'x_e', 'y_e', 'theta_e', 's1', 's2',
                'v_cmd', 'w_cmd', 'v_smc', 'w_smc', 'avoid_active',
                'min_obstacle_dist', 'governor_rate', 'phase']
PHASES = {'WAIT': -1.0, 'TRACK': 0.0, 'REJOIN': 0.5, 'GOAL': 1.0, 'ALIGN': 2.0, 'DONE': 3.0,
          'STOPPED': 4.0}


class SMCTrackerNode(Node):

    def __init__(self):
        super().__init__('smc_tracker')
        self._declare_parameters()
        P = self.get_parameter

        # ---- controller objects -----------------------------------------
        self.limits = RobotLimits(v_max=P('limits.v_max').value,
                                  v_min=P('limits.v_min').value,
                                  w_max=P('limits.w_max').value)
        self.gains = SMCGains(k0=P('smc.k0').value, eps=P('smc.eps').value,
                              q1=P('smc.q1').value, p1=P('smc.p1').value,
                              q2=P('smc.q2').value, p2=P('smc.p2').value,
                              phi1=P('smc.phi1').value, phi2=P('smc.phi2').value,
                              switching=P('smc.switching').value)
        self.smc = SlidingModeController(self.gains, self.limits)
        self.goal_reg = GoalRegulator(GoalGains(
            k_rho=P('goal.k_rho').value, q=P('goal.q').value,
            p=P('goal.p').value, phi=P('goal.phi').value,
            switching=P('smc.switching').value), self.limits)
        self.avoid = ObstacleAvoidance(AvoidanceParams(
            robot_radius=P('avoidance.robot_radius').value,
            safety_margin=P('avoidance.safety_margin').value,
            check_distance=P('avoidance.check_distance').value,
            stop_distance=P('avoidance.stop_distance').value,
            slow_distance=P('avoidance.slow_distance').value,
            v_avoid=P('avoidance.v_avoid').value,
            heading_gain=P('avoidance.heading_gain').value,
            hysteresis=P('avoidance.hysteresis').value,
            w_max=min(P('avoidance.w_max').value, self.limits.w_max)))
        self.tracker_cfg = TrackerConfig(
            lookahead_time=P('avoidance.lookahead_time').value,
            e_slow=P('governor.e_slow').value,
            e_pause=P('governor.e_pause').value,
            min_rate_avoiding=P('governor.min_rate_avoiding').value,
            use_governor=P('governor.enabled').value,
            goal_tolerance=P('goal.tolerance').value,
            yaw_tolerance=P('goal.yaw_tolerance').value,
            goal_yaw=P('goal.yaw').value,
            a_lin_max=P('limits.a_lin_max').value,
            a_ang_max=P('limits.a_ang_max').value,
            avoidance_enabled=P('avoidance.enabled').value,
            regulate_to_goal=P('goal.regulate').value)

        # world <- odom transform (spawn pose in simulation, identity on robot)
        self.odom_origin = (P('odom_origin.x').value, P('odom_origin.y').value,
                            P('odom_origin.yaw').value)
        self.world_frame = P('world_frame').value
        self.base_frame = P('base_frame').value

        # ---- state -------------------------------------------------------
        self.tracker = None
        self.pose = None              # (x, y, yaw) in world frame
        self.pose_stamp = None
        self.scan_stamp = None
        self.imu_yaw_rate = None
        self.fused_yaw = None
        self.enabled = P('auto_start').value
        self.first_pose_time = None
        self.last_ctrl_time = None
        self.stopped_reason = ''
        self.scan_offset = None       # (x, y, yaw) of the lidar in base frame
        self.cmd_pub = None
        self.cmd_stamped = None
        self._cmd_type_deadline = None
        self.actual_path = Path()
        self.actual_path.header.frame_id = self.world_frame
        self._last_path_pub = 0.0
        self._csv = None
        self._last_phase = 'WAIT'

        # ---- ROS interfaces ----------------------------------------------
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_subscription(Odometry, P('topics.odom').value,
                                 self.on_odom, qos_profile_sensor_data)
        self.create_subscription(LaserScan, P('topics.scan').value,
                                 self.on_scan, qos_profile_sensor_data)
        if P('imu.use').value:
            self.create_subscription(Imu, P('topics.imu').value, self.on_imu,
                                     qos_profile_sensor_data)
        self.create_subscription(Bool, 'smc/enable', self.on_enable, 10)

        latched = QoSProfile(depth=1, history=QoSHistoryPolicy.KEEP_LAST,
                             reliability=QoSReliabilityPolicy.RELIABLE,
                             durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
        self.ref_path_pub = self.create_publisher(Path, 'smc/reference_path', latched)
        self.act_path_pub = self.create_publisher(Path, 'smc/actual_path', 10)
        self.ref_pose_pub = self.create_publisher(PoseStamped, 'smc/reference_pose', 10)
        self.state_pub = self.create_publisher(Float64MultiArray, 'smc/state', 10)
        self.status_pub = self.create_publisher(String, 'smc/status', latched)
        self.marker_pub = self.create_publisher(MarkerArray, 'smc/markers', 10)

        self._setup_cmd_publisher()
        rate = P('control_rate').value
        self.timer = self.create_timer(1.0 / rate, self.control_loop)
        self.get_logger().info(
            'SMC tracker ready: trajectory=%s, control rate %.0f Hz, avoidance %s'
            % (P('trajectory.type').value, rate,
               'on' if self.tracker_cfg.avoidance_enabled else 'off'))
        self._publish_status('WAIT: waiting for odometry')

    # ------------------------------------------------------------------
    def _declare_parameters(self):
        d = self.declare_parameter
        nan = float('nan')
        # trajectory
        d('trajectory.type', 'figure8')
        d('trajectory.start_from_robot_pose', True)
        d('trajectory.start_x', 0.0)
        d('trajectory.start_y', 0.0)
        d('trajectory.start_yaw', 0.0)
        d('trajectory.goal_x', 3.0)
        d('trajectory.goal_y', 1.0)
        d('trajectory.v_ref', 0.15)
        d('trajectory.a_ref', 0.2)
        d('trajectory.radius', 1.0)
        d('trajectory.size', 1.5)
        d('trajectory.amplitude', 0.4)
        d('trajectory.periods', 1.0)
        d('trajectory.random_waypoints', 4)
        d('trajectory.random_spread', 1.0)
        d('trajectory.random_seed', -1)
        d('trajectory.waypoints_x', [0.0])
        d('trajectory.waypoints_y', [0.0])
        d('trajectory.laps', 1)
        # gains
        d('smc.k0', 3.0)
        d('smc.eps', 0.02)
        d('smc.q1', 1.0)
        d('smc.p1', 0.15)
        d('smc.q2', 3.0)
        d('smc.p2', 0.6)
        d('smc.phi1', 0.05)
        d('smc.phi2', 0.1)
        d('smc.switching', 'sat')
        d('goal.regulate', True)
        d('goal.tolerance', 0.05)
        d('goal.yaw', nan)
        d('goal.yaw_tolerance', 0.05)
        d('goal.k_rho', 0.8)
        d('goal.q', 2.0)
        d('goal.p', 0.5)
        d('goal.phi', 0.15)
        # limits
        d('limits.v_max', 0.22)
        d('limits.v_min', -0.22)
        d('limits.w_max', 2.84)
        d('limits.a_lin_max', 0.5)
        d('limits.a_ang_max', 4.0)
        # avoidance
        d('avoidance.enabled', True)
        d('avoidance.robot_radius', 0.105)
        d('avoidance.safety_margin', 0.07)
        d('avoidance.check_distance', 0.55)
        d('avoidance.stop_distance', 0.16)
        d('avoidance.slow_distance', 0.45)
        d('avoidance.v_avoid', 0.12)
        d('avoidance.heading_gain', 2.0)
        d('avoidance.hysteresis', 1.0)
        d('avoidance.w_max', 2.0)
        d('avoidance.lookahead_time', 2.0)
        d('avoidance.scan_frame_fallback', [-0.032, 0.0, 0.0])
        # governor
        d('governor.enabled', True)
        d('governor.e_slow', 0.2)
        d('governor.e_pause', 0.6)
        d('governor.min_rate_avoiding', 0.35)
        # sensors / frames
        d('topics.odom', 'odom')
        d('topics.scan', 'scan')
        d('topics.imu', 'imu')
        d('topics.cmd_vel', 'cmd_vel')
        d('cmd_vel_stamped', 'auto')      # 'auto' | 'true' | 'false'
        d('imu.use', False)
        d('imu.alpha', 0.02)              # complementary filter weight on odom yaw
        d('world_frame', 'odom')
        d('base_frame', 'base_footprint')
        d('odom_origin.x', 0.0)
        d('odom_origin.y', 0.0)
        d('odom_origin.yaw', 0.0)
        # execution / safety
        d('control_rate', 30.0)
        d('auto_start', True)
        d('start_delay', 1.0)
        d('odom_timeout', 0.5)
        d('scan_timeout', 1.0)
        d('require_scan', True)
        d('log_csv', '')

    # ------------------------------------------------------------------
    # cmd_vel publisher (Twist on ROS 2 Humble TurtleBot3 / Gazebo bridge,
    # TwistStamped on Jazzy TurtleBot3) - detected from the graph.
    # ------------------------------------------------------------------
    def _setup_cmd_publisher(self):
        mode = str(self.get_parameter('cmd_vel_stamped').value).lower()
        if mode in ('true', 'false'):
            self._create_cmd_pub(mode == 'true')
        else:
            self._cmd_type_deadline = time.monotonic() + 3.0

    def _create_cmd_pub(self, stamped):
        topic = self.get_parameter('topics.cmd_vel').value
        self.cmd_stamped = stamped
        self.cmd_pub = self.create_publisher(
            TwistStamped if stamped else Twist, topic, 10)
        self.get_logger().info('Publishing %s on %s' % (
            'geometry_msgs/TwistStamped' if stamped else 'geometry_msgs/Twist',
            self.resolve_topic_name(topic)))

    def _try_detect_cmd_type(self):
        topic = self.resolve_topic_name(self.get_parameter('topics.cmd_vel').value)
        for info in self.get_subscriptions_info_by_topic(topic):
            t = info.topic_type
            if t.endswith('TwistStamped'):
                return self._create_cmd_pub(True)
            if t.endswith('Twist'):
                return self._create_cmd_pub(False)
        if time.monotonic() > self._cmd_type_deadline:
            distro = os.environ.get('ROS_DISTRO', 'jazzy')
            stamped = distro not in ('humble', 'iron', 'galactic', 'foxy')
            self.get_logger().warn(
                'No subscriber on %s yet; assuming %s for ROS %s'
                % (topic, 'TwistStamped' if stamped else 'Twist', distro))
            self._create_cmd_pub(stamped)

    def publish_cmd(self, v, w):
        if self.cmd_pub is None:
            return
        if self.cmd_stamped:
            msg = TwistStamped()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = self.base_frame
            msg.twist.linear.x = float(v)
            msg.twist.angular.z = float(w)
        else:
            msg = Twist()
            msg.linear.x = float(v)
            msg.angular.z = float(w)
        self.cmd_pub.publish(msg)

    # ------------------------------------------------------------------
    # sensor callbacks
    # ------------------------------------------------------------------
    def on_odom(self, msg: Odometry):
        p = msg.pose.pose
        yaw = yaw_from_quaternion(p.orientation.x, p.orientation.y,
                                  p.orientation.z, p.orientation.w)
        x, y, yaw = transform_pose(p.position.x, p.position.y, yaw,
                                   *self.odom_origin)
        if self.get_parameter('imu.use').value and self.imu_yaw_rate is not None:
            # complementary filter: integrate gyro, correct slowly with odom
            now = self._now()
            if self.fused_yaw is None or self.pose_stamp is None:
                self.fused_yaw = yaw
            else:
                dt = max(0.0, min(0.2, now - self.pose_stamp))
                a = self.get_parameter('imu.alpha').value
                pred = self.fused_yaw + self.imu_yaw_rate * dt
                self.fused_yaw = wrap_angle(pred + a * wrap_angle(yaw - pred))
            yaw = self.fused_yaw
        self.pose = (x, y, yaw)
        self.pose_stamp = self._now()

    def on_imu(self, msg: Imu):
        self.imu_yaw_rate = msg.angular_velocity.z

    def on_scan(self, msg: LaserScan):
        if self.scan_offset is None:
            self.scan_offset = self._lookup_scan_offset(msg.header.frame_id)
        sx, sy, syaw = self.scan_offset
        self.avoid.set_scan(msg.ranges, msg.angle_min, msg.angle_increment,
                            msg.range_min, msg.range_max, sx, sy, syaw)
        self.scan_stamp = self._now()

    def _lookup_scan_offset(self, frame):
        try:
            tf = self.tf_buffer.lookup_transform(self.base_frame, frame, Time(),
                                                 timeout=Duration(seconds=0.5))
            t, q = tf.transform.translation, tf.transform.rotation
            off = (t.x, t.y, yaw_from_quaternion(q.x, q.y, q.z, q.w))
            self.get_logger().info('LiDAR frame %s at (%.3f, %.3f, %.2f rad) in %s'
                                   % (frame, off[0], off[1], off[2], self.base_frame))
            return off
        except Exception as e:  # noqa: BLE001 - any tf failure -> fallback
            fb = tuple(self.get_parameter('avoidance.scan_frame_fallback').value)
            self.get_logger().warn('TF %s->%s unavailable (%s); using fallback %s'
                                   % (self.base_frame, frame, e, fb))
            return fb

    def on_enable(self, msg: Bool):
        self.enabled = msg.data
        self.get_logger().info('Tracking %s' % ('ENABLED' if msg.data else 'DISABLED'))
        if not msg.data:
            self.publish_cmd(0.0, 0.0)

    # ------------------------------------------------------------------
    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _build_tracker(self):
        P = self.get_parameter
        x, y, yaw = self.pose
        if P('trajectory.start_from_robot_pose').value:
            start, syaw = (x, y), yaw
        else:
            start, syaw = (P('trajectory.start_x').value,
                           P('trajectory.start_y').value), P('trajectory.start_yaw').value
        seed = P('trajectory.random_seed').value
        wx, wy = P('trajectory.waypoints_x').value, P('trajectory.waypoints_y').value
        traj = make_trajectory(
            P('trajectory.type').value, start, syaw,
            (P('trajectory.goal_x').value, P('trajectory.goal_y').value),
            v_ref=min(P('trajectory.v_ref').value, 0.9 * self.limits.v_max),
            a_ref=P('trajectory.a_ref').value,
            radius=P('trajectory.radius').value, size=P('trajectory.size').value,
            amplitude=P('trajectory.amplitude').value,
            periods=P('trajectory.periods').value,
            n_random=P('trajectory.random_waypoints').value,
            spread=P('trajectory.random_spread').value,
            seed=None if seed < 0 else seed,
            waypoints=list(zip(wx, wy)), laps=P('trajectory.laps').value)
        self.tracker = TrajectoryTracker(traj, self.smc, self.goal_reg,
                                         self.avoid, self.tracker_cfg)
        self.get_logger().info(
            'Trajectory "%s": start (%.2f, %.2f), end (%.2f, %.2f), length %.2f m, '
            'duration %s' % (traj.name, start[0], start[1], *traj.end_point(),
                             traj.length, '%.1f s' % traj.duration
                             if math.isfinite(traj.duration) else 'infinite'))
        self._publish_reference_path()
        self._open_csv()

    def _publish_reference_path(self):
        px, py = self.tracker.traj.sample_path(600)
        path = Path()
        path.header.frame_id = self.world_frame
        path.header.stamp = self.get_clock().now().to_msg()
        for xx, yy in zip(px, py):
            ps = PoseStamped()
            ps.header = path.header
            ps.pose.position.x, ps.pose.position.y = float(xx), float(yy)
            ps.pose.orientation.w = 1.0
            path.poses.append(ps)
        self.ref_path_pub.publish(path)

    def _open_csv(self):
        fn = self.get_parameter('log_csv').value
        if not fn:
            return
        fn = os.path.expanduser(time.strftime(fn))
        os.makedirs(os.path.dirname(os.path.abspath(fn)), exist_ok=True)
        self._csv_file = open(fn, 'w', newline='')
        self._csv = csv.writer(self._csv_file)
        self._csv.writerow(['time'] + STATE_FIELDS)
        self.get_logger().info('Logging to %s' % fn)

    def _publish_status(self, text):
        self.status_pub.publish(String(data=text))

    def _stop(self, reason):
        if self.stopped_reason != reason:
            self.get_logger().warn('Stopping robot: %s' % reason)
            self._publish_status('STOPPED: %s' % reason)
            self.stopped_reason = reason
        self.publish_cmd(0.0, 0.0)
        if self.tracker is not None:
            self.tracker.v_prev = self.tracker.w_prev = 0.0

    # ------------------------------------------------------------------
    def control_loop(self):
        if self.cmd_pub is None:
            self._try_detect_cmd_type()
            return
        P = self.get_parameter
        now = self._now()
        if self.pose is None:
            return
        if self.first_pose_time is None:
            self.first_pose_time = now
        if now - self.first_pose_time < P('start_delay').value:
            return

        # ---- sensor watchdogs ------------------------------------------
        if now - self.pose_stamp > P('odom_timeout').value:
            return self._stop('odometry timeout')
        need_scan = self.tracker_cfg.avoidance_enabled and P('require_scan').value
        if need_scan and (self.scan_stamp is None or
                          now - self.scan_stamp > P('scan_timeout').value):
            return self._stop('laser scan timeout')
        if not self.enabled:
            self.last_ctrl_time = None
            return self._stop('disabled via smc/enable')

        if self.tracker is None:
            self._build_tracker()
        if self.stopped_reason:
            self.get_logger().info('Resuming tracking')
            self.stopped_reason = ''
            self.last_ctrl_time = None

        dt = 0.0 if self.last_ctrl_time is None else now - self.last_ctrl_time
        dt = max(0.0, min(dt, 0.2))  # guard against clock jumps
        self.last_ctrl_time = now

        x, y, th = self.pose
        out = self.tracker.step(x, y, th, dt)
        self.publish_cmd(out.v, out.w)
        phase = out.phase if self.tracker.phase == 'TRACK' else self.tracker.phase
        if phase != self._last_phase:
            self.get_logger().info('Phase %s -> %s' % (self._last_phase, phase))
            self._publish_status(phase)
            self._last_phase = phase
        self._publish_feedback(out, x, y, th, now)

    # ------------------------------------------------------------------
    def _publish_feedback(self, out, x, y, th, now):
        ref, s, av = out.ref, out.smc, out.avoid
        nan = float('nan')
        row = [out.t_ref, ref.x, ref.y, ref.theta, ref.v, ref.w, x, y, th,
               s.x_e if s else nan, s.y_e if s else nan, s.th_e if s else nan,
               s.s1 if s else nan, s.s2 if s else nan, out.v, out.w,
               out.v_nominal, out.w_nominal,
               1.0 if (av and av.active) else 0.0,
               av.min_distance if av else nan, out.rate,
               PHASES.get(out.phase, nan)]
        msg = Float64MultiArray()
        msg.layout.dim.append(MultiArrayDimension(label=','.join(STATE_FIELDS),
                                                  size=len(row), stride=len(row)))
        msg.data = [float(v) for v in row]
        self.state_pub.publish(msg)
        if self._csv is not None:
            self._csv.writerow(['%.4f' % now] + ['%.5f' % v for v in row])

        stamp = self.get_clock().now().to_msg()
        rp = PoseStamped()
        rp.header.frame_id = self.world_frame
        rp.header.stamp = stamp
        rp.pose.position.x, rp.pose.position.y = ref.x, ref.y
        qx, qy, qz, qw = quaternion_from_yaw(ref.theta)
        rp.pose.orientation.z, rp.pose.orientation.w = qz, qw
        self.ref_pose_pub.publish(rp)

        if now - self._last_path_pub > 0.2:
            self._last_path_pub = now
            ps = PoseStamped()
            ps.header.frame_id = self.world_frame
            ps.header.stamp = stamp
            ps.pose.position.x, ps.pose.position.y = x, y
            ps.pose.orientation.w = 1.0
            self.actual_path.poses.append(ps)
            self.actual_path.poses = self.actual_path.poses[-3000:]
            self.actual_path.header.stamp = stamp
            self.act_path_pub.publish(self.actual_path)
            self._publish_markers(out, x, y, th, stamp)
            # re-publish the reference so late RViz instances see it
            if int(now) % 5 == 0:
                self._publish_reference_path()

    def _publish_markers(self, out, x, y, th, stamp):
        ma = MarkerArray()
        gx, gy = self.tracker.goal
        goal = Marker()
        goal.header.frame_id = self.world_frame
        goal.header.stamp = stamp
        goal.ns, goal.id, goal.type = 'goal', 0, Marker.CYLINDER
        goal.pose.position.x, goal.pose.position.y = gx, gy
        goal.pose.orientation.w = 1.0
        goal.scale.x = goal.scale.y = 0.12
        goal.scale.z = 0.02
        goal.color.r, goal.color.g, goal.color.b, goal.color.a = 1.0, 0.75, 0.0, 0.9
        ma.markers.append(goal)

        arrow = Marker()
        arrow.header = goal.header
        arrow.ns, arrow.id, arrow.type = 'avoidance', 1, Marker.ARROW
        av = out.avoid
        if av and av.active and math.isfinite(av.heading):
            arrow.action = Marker.ADD
            h = th + av.heading
            arrow.points = [Point(x=x, y=y, z=0.2),
                            Point(x=x + 0.5 * math.cos(h), y=y + 0.5 * math.sin(h), z=0.2)]
            arrow.scale.x, arrow.scale.y, arrow.scale.z = 0.03, 0.06, 0.08
            arrow.color.r, arrow.color.g, arrow.color.b, arrow.color.a = 1.0, 0.3, 0.0, 1.0
        else:
            arrow.action = Marker.DELETE
        ma.markers.append(arrow)
        self.marker_pub.publish(ma)

    def shutdown(self):
        try:
            for _ in range(3):
                self.publish_cmd(0.0, 0.0)
                time.sleep(0.02)
            self.get_logger().info('Sent zero velocity, shutting down')
        except Exception:  # noqa: BLE001 - context may already be invalid
            pass
        if self._csv is not None:
            self._csv_file.close()


def _raise_keyboard_interrupt(signum, frame):
    raise KeyboardInterrupt


def main(args=None):
    # Handle SIGINT/SIGTERM ourselves: rclpy's default handler invalidates the
    # context first, which would make it impossible to send the final
    # zero-velocity command to the robot.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, _raise_keyboard_interrupt)
    signal.signal(signal.SIGTERM, _raise_keyboard_interrupt)
    node = SMCTrackerNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        # ignore repeated Ctrl-C while stopping the robot
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        signal.signal(signal.SIGTERM, signal.SIG_IGN)
        node.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
