#!/usr/bin/env python3
"""Autonomous PX4 offboard trajectory: no keyboard input, arms itself, flies a
lap of a road-side "track" loop, transits to the map center, flies a breathing
"S-spiral" loop there, then lands. Built for repeatable, long-duration drift
testing -- a human flying keyboard_offboard can't reliably reproduce the same
path twice, which makes it hard to tell whether a change in reported error
came from the pipeline or just from flying differently.

Two distinct legs on purpose: TRACK is a single, mostly-circular lap near the
road (short enough that SLAM tracking should stay solid throughout) meant to
demonstrate short-term accuracy; SPIRAL keeps the vehicle flying for several
more minutes with continuously varying radius and altitude, long enough for
ORB-SLAM3's relative-pose drift to actually show up in the accumulated error.
Run each phase's recording through offline_evaluator separately (segment the
CSV by phase, or just run this controller twice with `--ros-args -p
track_duration_sec:=0.0` for a spiral-only short run) to get a clean
short-term-accuracy result independent of the long-term-drift result.

TRACK geometry: a near-circular loop at `track_radius_m` (7.7m) with one
smooth outward bulge to `track_bulge_radius_m` (9.6m) centered at world
bearing `track_bulge_center_deg` (258 deg). Both radius and bulge were solved
numerically against simple_city.sdf's actual obstacle layout (12 trees in a
ring at radius 6.3m with 0.75m canopy radius, plus 4 corner buildings added
for the earlier rectangular test path -- see below), not hand-picked:
  - A uniform circle at 7.7m already clears the tree ring (0.55m margin) and
    3 of the 4 corner buildings. Only corner_building_bl (nearest point to
    origin at radius 7.156m, bearing -96.5 deg) is close enough to the tree
    ring to pinch off a plain circle there entirely (checked directly: from
    r=7.2m to r=8.5m at that bearing, clearance is ~0). The single bulge
    (9.6m, +-20 deg full-strength, 10 deg cosine taper back to 7.7m) routes
    around that one building from outside instead. Worst-case clearance
    anywhere on the resulting loop, swept at 0.1 deg resolution against all
    12 trees and all 4 buildings: 0.55m (at corner_building_tl's bearing).
  - The loop's fixed start/end bearing (15 deg) was chosen to sit exactly
    between tree_1 (bearing 0 deg) and tree_2 (bearing 30 deg) -- the transit
    legs to/from this point are straight lines flown at base_altitude_m,
    which needs its own tree clearance independent of the loop itself.
  - TRACK always completes exactly one lap (its angular rate is derived from
    track_duration_sec, not from speed_m_s), so the loop always hands off
    back to the transit logic from the same, pre-verified start point,
    regardless of what duration is configured.

Transit legs (TRACK start <-> SPIRAL start) are flown at constant altitude
with a smooth cosine ease-in/ease-out (zero velocity at both ends -- no
instantaneous setpoint jumps anywhere in this state machine, including the
CLIMB->TRACK and TRACK->SPIRAL handoffs, unlike an earlier version of this
file that jumped straight from a CLIMB hover onto the SPIRAL's t=0 point).
The return leg (track start -> spiral start) routes through one intermediate
waypoint (5.0m out on the same 15 deg bearing) rather than a direct line --
verified numerically that the direct line clips a tree (0.40m clearance,
under this file's 0.5m target) while the two-leg route clears comfortably
(0.88m and 1.19m).

SPIRAL default radius band (3.0m-5.0m) and altitude band (1.5m-4.0m AGL) were
chosen against the same obstacle layout:
  - kiosk_wall is a 0.30x1.40x1.50m box centered at (2.5, 0); its farthest
    corner from the origin is sqrt(0.15^2 + 0.70^2) = ~2.74m. Because the
    radius keeps changing while the angle keeps advancing, the path sweeps
    through *every* radius in its band at *every* angle over time -- unlike a
    fixed circle, there's no single safe radius to dodge the kiosk with here.
    radius_min_m=3.0 sits strictly above 2.74m, so the spiral cannot clip the
    kiosk at any phase, independent of timing.
  - the 12-tree ring's canopies reach in to 5.55m; radius_max_m=5.0m keeps
    ~0.55m clearance from that, the same margin used throughout this file.

State machine: WARMUP (stream setpoints so PX4 accepts an OFFBOARD switch) ->
ARMING (request OFFBOARD + arm, hover at spawn) -> CLIMB (settle at base
altitude) -> TRANSIT (to the track's start point) -> TRACK (one lap) ->
TRANSIT (via one waypoint, to the spiral's start point) -> SPIRAL (fly for
`spiral_duration_sec`, radius and altitude each oscillating on their own
independent period) -> LAND (request NAV_LAND) -> DONE (stop publishing).

Every timed phase (CLIMB settle aside) is paced against Gazebo's own simulated
clock, read directly off a plain subscription to /clock (see sim_time() below)
-- make sure /clock is bridged (see uav_simulation/config/bridge.yaml) or every
timed phase falls back to system wall-clock time and everything below about
clock domains applies again. Deliberately *not* done via ROS's global
use_sim_time mechanism: that would also re-pace this node's setpoint-publish
timer (currently a real 20Hz via time.monotonic()) onto simulated time, and
since simulated time itself runs slower than real time under this pipeline's
load (see point 1 below), that risks publishing setpoints too slowly in *real*
terms for PX4's offboard-mode watchdog, which times out in real time. A plain
/clock subscription gets simulated time for the trajectory math only, leaving
the publish timer's real-time cadence untouched.

Two clock-domain pitfalls were found and fixed here, in order:
  1. Wall-clock pacing (time.monotonic()): this machine runs the full
     pipeline (Gazebo rendering+physics, PX4 lockstep SITL, ORB-SLAM3 stereo
     tracking, all competing for CPU) at only ~0.20-0.25x real time under
     load, so a wall-clock-paced trajectory silently turned
     "spiral_duration_sec=190" into a fraction of that in simulated flight
     while still taking the full real time, commanding positions the vehicle
     hadn't had simulated time to reach yet (measured directly: this once
     made ground-truth radius overshoot the spiral's own 5.0m safety bound
     out to 6.6m).
  2. PX4's own clock (vehicle_status.timestamp): switching to this fixed (1)
     but introduced a subtler version of the same problem. PX4's internal
     clock tracks close to real time even under this pipeline's load, but
     the camera/stereo-processing pipeline's effective sim-time throughput
     lags well behind it -- measured directly on a 260s-commanded spiral:
     PX4's clock reached the full 260s (landing correctly requested at
     ~269s of real time), but the camera-clock-stamped recording had only
     reached ~158s of simulated time by then, so 40% of the configured
     flight duration produced no usable recording at all. Pacing off
     Gazebo's own /clock instead (the same clock domain every recorded
     pose/image is actually stamped in) closes that gap at the source,
     rather than needing to guess a large enough duration to compensate.
"""
import math
import time

import rclpy
from px4_msgs.msg import OffboardControlMode, TrajectorySetpoint, VehicleCommand, VehicleCommandAck, VehicleStatus
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock

# See keyboard_offboard.py for why this exact profile is required against PX4's
# Micro XRCE-DDS agent.
PX4_QOS = QoSProfile(
    reliability=ReliabilityPolicy.BEST_EFFORT,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
)

WARMUP, ARMING, CLIMB, TRANSIT, TRACK, SPIRAL, LAND, DONE = range(8)


def wrap_to_pi(angle):
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


class AutonomousOffboard(Node):
    def __init__(self):
        super().__init__('autonomous_offboard')
        self.declare_parameter('radius_min_m', 3.0)
        self.declare_parameter('radius_max_m', 5.0)
        self.declare_parameter('radial_period_sec', 50.0)
        self.declare_parameter('speed_m_s', 1.0)
        self.declare_parameter('spiral_duration_sec', 190.0)
        self.declare_parameter('base_altitude_m', 2.75)
        self.declare_parameter('altitude_amplitude_m', 1.25)
        self.declare_parameter('altitude_period_sec', 33.0)
        self.declare_parameter('climb_settle_sec', 6.0)
        # Track loop geometry -- see module docstring for how these were derived.
        self.declare_parameter('track_duration_sec', 60.0)
        self.declare_parameter('track_radius_m', 7.7)
        self.declare_parameter('track_bulge_radius_m', 9.6)
        self.declare_parameter('track_bulge_center_deg', 258.0)
        self.declare_parameter('track_bulge_half_width_deg', 20.0)
        self.declare_parameter('track_bulge_taper_deg', 10.0)
        self.declare_parameter('fmu_prefix', '/fmu/in')
        prefix = self.get_parameter('fmu_prefix').value.rstrip('/')
        output_prefix = prefix[:-3] + '/out' if prefix.endswith('/in') else '/fmu/out'
        self.mode_pub = self.create_publisher(OffboardControlMode, prefix + '/offboard_control_mode', PX4_QOS)
        self.setpoint_pub = self.create_publisher(TrajectorySetpoint, prefix + '/trajectory_setpoint', PX4_QOS)
        self.command_pub = self.create_publisher(VehicleCommand, prefix + '/vehicle_command', PX4_QOS)
        # See keyboard_offboard.py: PX4's uxrce_dds_client appends "_v{VERSION}" to
        # a topic name once a message has had a breaking-change version bump.
        status_topic = '/vehicle_status'
        if getattr(VehicleStatus, 'MESSAGE_VERSION', 0):
            status_topic += '_v%d' % VehicleStatus.MESSAGE_VERSION
        self.create_subscription(VehicleStatus, output_prefix + status_topic, self.status_callback, PX4_QOS)
        self.create_subscription(VehicleCommandAck, output_prefix + '/vehicle_command_ack', self.ack_callback, PX4_QOS)
        # Plain subscription, not ROS's global use_sim_time -- see module docstring
        # for why the publish timer needs to stay on real (wall-clock) time.
        self.create_subscription(Clock, '/clock', self.clock_callback, 10)

        self.state = WARMUP
        self.warmup_count = 0
        self.offboard_requested_at = None
        self.armed_and_offboard_since = None
        self.status_seen = False
        self.last_status = None
        self.last_position = None
        self.last_sim_time = None

        r_min = self.get_parameter('radius_min_m').value
        r_max = self.get_parameter('radius_max_m').value
        speed = self.get_parameter('speed_m_s').value
        self.r_mid = (r_min + r_max) / 2.0
        self.r_amp = (r_max - r_min) / 2.0
        self.radial_period = self.get_parameter('radial_period_sec').value
        # Angular rate held constant (not tangential speed) -- exact constant-speed
        # tracking through a varying radius needs integrating a nonlinear ODE for
        # theta(t); a constant angular rate is closed-form and the resulting speed
        # variation (faster at r_max, slower at r_min) is harmless for a drift test.
        self.omega = speed / self.r_mid
        self.total_spiral_sec = self.get_parameter('spiral_duration_sec').value

        # Fixed start/end bearing for the track loop -- see module docstring.
        self.track_theta0 = math.radians(15.0)
        track_radius = self.get_parameter('track_radius_m').value
        self.track_duration = self.get_parameter('track_duration_sec').value
        # One full lap takes exactly track_duration_sec, so TRACK always hands off
        # from the same pre-verified point regardless of configured duration.
        self.track_omega = (2.0 * math.pi / self.track_duration) if self.track_duration > 0 else 0.0
        track_start = (track_radius * math.cos(self.track_theta0), track_radius * math.sin(self.track_theta0))
        via_point = (5.0 * math.cos(self.track_theta0), 5.0 * math.sin(self.track_theta0))
        spiral_start = (self.r_mid, 0.0)
        self.track_start_point = track_start
        self.spiral_start_point = spiral_start
        self.return_via_point = via_point
        self.track_start_time = None
        self.spiral_start = None

        # Generic multi-waypoint TRANSIT state -- see enter_transit()/transit_setpoint().
        self.transit_waypoints = []
        self.transit_index = 0
        self.transit_next_state = None
        self.transit_leg_start_pos = None
        self.transit_leg_start_time = None
        self.transit_leg_duration = None

        self.get_logger().info(
            'Track loop: radius=%.2fm bulge=%.2fm@%.0fdeg, one lap in %.0fs, start bearing=15deg' % (
                track_radius, self.get_parameter('track_bulge_radius_m').value,
                self.get_parameter('track_bulge_center_deg').value, self.track_duration))
        self.get_logger().info(
            'Spiral: radius %.2fm +/- %.2fm (period %.1fs), angular rate %.2f deg/s '
            '(~%.1fs/revolution at mid-radius), duration=%.0fs, altitude %.2fm +/- %.2fm (period %.1fs)' % (
                self.r_mid, self.r_amp, self.radial_period, math.degrees(self.omega), 2.0 * math.pi / self.omega,
                self.total_spiral_sec, self.get_parameter('base_altitude_m').value,
                self.get_parameter('altitude_amplitude_m').value, self.get_parameter('altitude_period_sec').value))
        total = (self.get_parameter('climb_settle_sec').value + self.track_duration
                 + self.total_spiral_sec + 15.0)  # +15s: rough transit-leg allowance
        self.get_logger().info('Approximate total flight time (excluding arming): %.0fs (~%.1f min)' % (total, total / 60.0))
        self.create_timer(0.05, self.tick)

    def clock_callback(self, message):
        self.last_sim_time = message.clock.sec + message.clock.nanosec / 1e9

    def status_callback(self, message):
        previous = self.last_status
        self.status_seen, self.last_status = True, message
        if previous is None or previous.arming_state != message.arming_state or previous.nav_state != message.nav_state:
            armed = 'ARMED' if message.arming_state == VehicleStatus.ARMING_STATE_ARMED else 'DISARMED'
            mode = 'OFFBOARD' if message.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD else str(message.nav_state)
            self.get_logger().info('PX4 status: %s, mode=%s, preflight=%s, failsafe=%s' % (
                armed, mode, message.pre_flight_checks_pass, message.failsafe))

    def ack_callback(self, message):
        results = {0: 'accepted', 1: 'temporarily rejected', 2: 'denied', 3: 'unsupported', 4: 'failed',
                   5: 'in progress', 6: 'cancelled'}
        self.get_logger().info('PX4 command %d: %s' % (message.command, results.get(message.result, str(message.result))))

    def timestamp_us(self):
        return self.get_clock().now().nanoseconds // 1000

    def sim_time(self):
        """Elapsed-time source for pacing every flight phase: Gazebo's own simulated
        clock, read directly off a plain /clock subscription -- not
        time.monotonic() and not PX4's own clock. See module docstring for why
        both of those were tried and rejected. Only used from CLIMB onward,
        after Gazebo (and therefore /clock) has certainly been running for a
        while, so no fallback for last_sim_time still being None is needed."""
        return self.last_sim_time

    def command(self, command, param1=0.0, param2=0.0):
        msg = VehicleCommand()
        msg.timestamp = self.timestamp_us()
        msg.command = command
        msg.param1, msg.param2 = float(param1), float(param2)
        msg.target_system = 1
        msg.target_component = 1
        msg.source_system = 1
        msg.source_component = 1
        msg.from_external = True
        self.command_pub.publish(msg)

    def is_armed_and_offboard(self):
        s = self.last_status
        return bool(s) and s.arming_state == VehicleStatus.ARMING_STATE_ARMED and \
            s.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD

    def track_polar(self, theta):
        """Radius and dr/dtheta at absolute world bearing theta, for the track loop's
        single outward bulge (see module docstring for how the bulge parameters were
        derived). Flat top within half_width of the bulge center, cosine taper over
        the next taper degrees back to the nominal radius, nominal everywhere else."""
        r_nom = self.get_parameter('track_radius_m').value
        r_bulge = self.get_parameter('track_bulge_radius_m').value
        center = math.radians(self.get_parameter('track_bulge_center_deg').value)
        half_width = math.radians(self.get_parameter('track_bulge_half_width_deg').value)
        taper = math.radians(self.get_parameter('track_bulge_taper_deg').value)

        d = wrap_to_pi(theta - center)
        ad = abs(d)
        if ad <= half_width:
            return r_bulge, 0.0
        if ad <= half_width + taper:
            frac = (ad - half_width) / taper
            r = r_nom + (r_bulge - r_nom) * (0.5 + 0.5 * math.cos(math.pi * frac))
            dr_dad = (r_bulge - r_nom) * (-0.5 * math.pi / taper) * math.sin(math.pi * frac)
            dr_dtheta = dr_dad * (1.0 if d >= 0.0 else -1.0)
            return r, dr_dtheta
        return r_nom, 0.0

    def track_setpoint(self, t):
        """Position/velocity/yaw at t seconds into the TRACK phase: a near-circular
        loop (see track_polar()) at constant base_altitude_m -- no altitude variation
        here, so this phase only ever demands lateral motion, not a combined climb+
        turn maneuver (altitude variation is exclusively the SPIRAL phase's job)."""
        theta = self.track_theta0 + self.track_omega * t
        radius, dr_dtheta = self.track_polar(theta)
        cos_t, sin_t = math.cos(theta), math.sin(theta)
        x = radius * cos_t
        y = radius * sin_t
        dr_dt = dr_dtheta * self.track_omega
        vx = dr_dt * cos_t - radius * self.track_omega * sin_t
        vy = dr_dt * sin_t + radius * self.track_omega * cos_t
        yaw = math.atan2(vy, vx)
        base_alt = self.get_parameter('base_altitude_m').value
        return (x, y, -base_alt), (vx, vy, 0.0), yaw

    def spiral_setpoint(self, t):
        """Position/velocity/yaw at t seconds into the SPIRAL phase: radius breathes
        sinusoidally between radius_min_m and radius_max_m once per radial_period_sec
        while the angle keeps advancing at a constant rate, altitude oscillates on its
        own independent period, and yaw follows the true direction of travel (tangent
        to the actual, non-circular path) so the forward-facing stereo camera always
        looks where the vehicle is going."""
        base_alt = self.get_parameter('base_altitude_m').value
        alt_amplitude = self.get_parameter('altitude_amplitude_m').value
        alt_period = self.get_parameter('altitude_period_sec').value

        theta = self.omega * t
        radial_omega = 2.0 * math.pi / self.radial_period
        radius = self.r_mid + self.r_amp * math.sin(radial_omega * t)
        d_radius = self.r_amp * radial_omega * math.cos(radial_omega * t)

        cos_t, sin_t = math.cos(theta), math.sin(theta)
        x = radius * cos_t
        y = radius * sin_t
        vx = d_radius * cos_t - radius * self.omega * sin_t
        vy = d_radius * sin_t + radius * self.omega * cos_t

        alt_omega = 2.0 * math.pi / alt_period
        altitude = base_alt + alt_amplitude * math.sin(alt_omega * t)
        # d(altitude)/dt, NED so climbing (altitude increasing) is vz negative.
        vz = -alt_amplitude * alt_omega * math.cos(alt_omega * t)

        yaw = math.atan2(vy, vx)
        return (x, y, -altitude), (vx, vy, vz), yaw

    def enter_transit(self, waypoints, next_state):
        self.transit_waypoints = waypoints
        self.transit_index = 0
        self.transit_next_state = next_state
        self.start_transit_leg(self.last_position[:2])

    def start_transit_leg(self, start_xy):
        target = self.transit_waypoints[self.transit_index]
        distance = math.hypot(target[0] - start_xy[0], target[1] - start_xy[1])
        speed = self.get_parameter('speed_m_s').value
        self.transit_leg_duration = max(2.0, distance / speed)
        self.transit_leg_start_pos = start_xy
        self.transit_leg_start_time = self.sim_time()

    def transit_setpoint(self):
        """Smooth cosine ease-in/ease-out between the current leg's start and target
        (zero velocity at both ends) -- avoids the instantaneous position jumps an
        earlier version of this file had at every phase handoff."""
        elapsed = self.sim_time() - self.transit_leg_start_time
        frac = min(1.0, elapsed / self.transit_leg_duration)
        start = self.transit_leg_start_pos
        target = self.transit_waypoints[self.transit_index]
        smooth = 0.5 - 0.5 * math.cos(math.pi * frac)
        x = start[0] + (target[0] - start[0]) * smooth
        y = start[1] + (target[1] - start[1]) * smooth
        d_smooth_dt = (0.5 * math.pi / self.transit_leg_duration) * math.sin(math.pi * frac) if frac < 1.0 else 0.0
        vx = (target[0] - start[0]) * d_smooth_dt
        vy = (target[1] - start[1]) * d_smooth_dt
        yaw = math.atan2(vy, vx) if (vx or vy) else None
        base_alt = self.get_parameter('base_altitude_m').value
        return (x, y, -base_alt), (vx, vy, 0.0), yaw, frac >= 1.0

    def publish_setpoint(self, position, velocity, yaw):
        self.last_position = tuple(position)
        now = self.timestamp_us()
        mode = OffboardControlMode(timestamp=now, position=True, velocity=True, acceleration=False,
                                    attitude=False, body_rate=False, thrust_and_torque=False, direct_actuator=False)
        point = TrajectorySetpoint()
        point.timestamp = now
        point.position = [float(v) for v in position]
        point.velocity = [float(v) for v in velocity]
        point.acceleration = [math.nan, math.nan, math.nan]
        point.yaw = float(yaw) if yaw is not None else math.nan
        point.yawspeed = math.nan
        self.mode_pub.publish(mode)
        self.setpoint_pub.publish(point)

    def tick(self):
        base_alt = self.get_parameter('base_altitude_m').value
        hover = ((0.0, 0.0, -base_alt), (0.0, 0.0, 0.0), 0.0)

        if self.state == WARMUP:
            self.publish_setpoint(*hover)
            self.warmup_count += 1
            if self.warmup_count >= 20:
                self.state = ARMING
            return

        if self.state == ARMING:
            self.publish_setpoint(*hover)
            if self.is_armed_and_offboard():
                self.armed_and_offboard_since = time.monotonic()
                self.state = CLIMB
                self.get_logger().info('Armed and in OFFBOARD -- climbing to base altitude')
            elif self.offboard_requested_at is None:
                if not self.status_seen:
                    self.get_logger().warning('Waiting for PX4 status on /fmu/out...')
                    return
                self.command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1.0, 6.0)
                self.command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0)
                self.offboard_requested_at = time.monotonic()
                self.get_logger().info('Requested OFFBOARD mode and arming')
            elif time.monotonic() - self.offboard_requested_at > 3.0:
                # Retry -- a request can land before PX4 finishes its own boot/preflight sequence.
                self.offboard_requested_at = None
            return

        if self.state == CLIMB:
            self.publish_setpoint(*hover)
            if time.monotonic() - self.armed_and_offboard_since > self.get_parameter('climb_settle_sec').value:
                if self.track_duration > 0:
                    self.enter_transit([self.track_start_point], TRACK)
                else:
                    self.enter_transit([self.spiral_start_point], SPIRAL)
                self.state = TRANSIT
                self.get_logger().info('Climbed -- transiting to %s start' % ('track' if self.track_duration > 0 else 'spiral'))
            return

        if self.state == TRANSIT:
            position, velocity, yaw, leg_done = self.transit_setpoint()
            self.publish_setpoint(position, velocity, yaw)
            if leg_done:
                self.transit_index += 1
                if self.transit_index >= len(self.transit_waypoints):
                    self.state = self.transit_next_state
                    if self.state == TRACK:
                        self.track_start_time = self.sim_time()
                        self.get_logger().info('Starting track loop')
                    elif self.state == SPIRAL:
                        self.spiral_start = self.sim_time()
                        self.get_logger().info('Starting S-spiral trajectory')
                else:
                    self.start_transit_leg(position[:2])
            return

        if self.state == TRACK:
            elapsed = self.sim_time() - self.track_start_time
            if elapsed >= self.track_duration:
                self.enter_transit([self.return_via_point, self.spiral_start_point], SPIRAL)
                self.state = TRANSIT
                self.get_logger().info('Track lap complete -- transiting to spiral start')
                return
            self.publish_setpoint(*self.track_setpoint(elapsed))
            return

        if self.state == SPIRAL:
            elapsed = self.sim_time() - self.spiral_start
            if elapsed >= self.total_spiral_sec:
                self.state = LAND
                self.command(VehicleCommand.VEHICLE_CMD_NAV_LAND)
                self.get_logger().info('Spiral complete -- landing requested')
                return
            self.publish_setpoint(*self.spiral_setpoint(elapsed))
            return

        if self.state == LAND:
            self.state = DONE
            return

        # DONE: nothing further to publish: PX4 handles the landing itself, and
        # continuing to stream OFFBOARD setpoints would just fight it.


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = AutonomousOffboard()
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if node:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
