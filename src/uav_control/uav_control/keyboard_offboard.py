#!/usr/bin/env python3
"""Deliberate, terminal-only PX4 offboard keyboard controller (NED frame)."""
import math
import select
import sys
import termios
import time
import tty

import rclpy
from px4_msgs.msg import OffboardControlMode, TrajectorySetpoint, VehicleCommand, VehicleCommandAck, VehicleStatus
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

# PX4's Micro XRCE-DDS agent publishes/subscribes with BEST_EFFORT + TRANSIENT_LOCAL.
# rclpy's default QoS is RELIABLE + VOLATILE, which never matches PX4's endpoints and
# silently drops every message, so every /fmu topic here must use this profile explicitly.
PX4_QOS = QoSProfile(
    reliability=ReliabilityPolicy.BEST_EFFORT,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
)


HELP = '''\nKeyboard PX4 offboard control (local NED frame)
  w/s: north/south     a/d: west/east     r/f: climb/descend
  q/e: yaw left/right  space: stop motion
  o: request OFFBOARD + arm (after setpoint warm-up)
  l: land              x: disarm         Ctrl-C: exit\n'''


class KeyboardOffboard(Node):
    def __init__(self):
        super().__init__('keyboard_offboard')
        self.declare_parameter('speed_m_s', 1.0)
        self.declare_parameter('yaw_rate_rad_s', 0.6)
        self.declare_parameter('fmu_prefix', '/fmu/in')
        prefix = self.get_parameter('fmu_prefix').value.rstrip('/')
        output_prefix = prefix[:-3] + '/out' if prefix.endswith('/in') else '/fmu/out'
        self.mode_pub = self.create_publisher(OffboardControlMode, prefix + '/offboard_control_mode', PX4_QOS)
        self.setpoint_pub = self.create_publisher(TrajectorySetpoint, prefix + '/trajectory_setpoint', PX4_QOS)
        self.command_pub = self.create_publisher(VehicleCommand, prefix + '/vehicle_command', PX4_QOS)
        # PX4's uxrce_dds_client appends "_v{MESSAGE_VERSION}" to a topic name at
        # runtime whenever the message has been through a breaking-change version
        # bump (see generate_topic_name() in PX4-Autopilot's
        # src/modules/uxrce_dds_client/utilities.hpp) -- VehicleStatus is at
        # version 1 in this px4_msgs branch, so the real topic is vehicle_status_v1,
        # not the plain name.
        status_topic = '/vehicle_status'
        if getattr(VehicleStatus, 'MESSAGE_VERSION', 0):
            status_topic += '_v%d' % VehicleStatus.MESSAGE_VERSION
        self.create_subscription(VehicleStatus, output_prefix + status_topic, self.status_callback, PX4_QOS)
        self.create_subscription(VehicleCommandAck, output_prefix + '/vehicle_command_ack', self.ack_callback, PX4_QOS)
        self.velocity = [0.0, 0.0, 0.0]
        self.yaw_rate = 0.0
        self.warmup_count = 0
        self.last_key_time = time.monotonic()
        self.terminal_state = None
        self.status_seen = False
        self.last_status = None
        if not sys.stdin.isatty():
            raise RuntimeError('keyboard_offboard must be started from an interactive terminal')
        self.terminal_state = termios.tcgetattr(sys.stdin)
        tty.setcbreak(sys.stdin.fileno())
        self.get_logger().info(HELP)
        self.create_timer(0.05, self.tick)

    def status_callback(self, message):
        previous = self.last_status
        self.status_seen, self.last_status = True, message
        if previous is None or previous.arming_state != message.arming_state or previous.nav_state != message.nav_state:
            armed = 'ARMED' if message.arming_state == VehicleStatus.ARMING_STATE_ARMED else 'DISARMED'
            mode = 'OFFBOARD' if message.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD else str(message.nav_state)
            self.get_logger().info('PX4 status: %s, mode=%s, preflight=%s, failsafe=%s' % (armed, mode, message.pre_flight_checks_pass, message.failsafe))

    def ack_callback(self, message):
        results = {0: 'accepted', 1: 'temporarily rejected', 2: 'denied', 3: 'unsupported', 4: 'failed', 5: 'in progress', 6: 'cancelled'}
        self.get_logger().info('PX4 command %d: %s' % (message.command, results.get(message.result, str(message.result))))

    def timestamp_us(self):
        return self.get_clock().now().nanoseconds // 1000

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

    def start_offboard(self):
        if not self.status_seen:
            self.get_logger().error('No PX4 status received on /fmu/out. Start PX4 SITL and the Micro XRCE-DDS agent first.')
            return
        if self.warmup_count < 20:
            self.get_logger().warning('Still warming up setpoints; press o again in one second')
            return
        self.command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1.0, 6.0)
        self.command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0)
        self.get_logger().info('Requested OFFBOARD mode and arming')

    def handle_key(self, key):
        speed = float(self.get_parameter('speed_m_s').value)
        yaw = float(self.get_parameter('yaw_rate_rad_s').value)
        actions = {'w': (0, speed), 's': (0, -speed), 'a': (1, -speed), 'd': (1, speed), 'r': (2, -speed), 'f': (2, speed)}
        self.velocity, self.yaw_rate = [0.0, 0.0, 0.0], 0.0
        if key in actions:
            axis, value = actions[key]
            self.velocity[axis] = value
        elif key == 'q': self.yaw_rate = -yaw
        elif key == 'e': self.yaw_rate = yaw
        elif key == 'o': self.start_offboard()
        elif key == 'l': self.command(VehicleCommand.VEHICLE_CMD_NAV_LAND); self.get_logger().info('Landing requested')
        elif key == 'x': self.command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 0.0); self.get_logger().info('Disarm requested')
        elif key not in (' ',): self.get_logger().info(HELP)
        self.last_key_time = time.monotonic()

    def tick(self):
        ready, _, _ = select.select([sys.stdin], [], [], 0)
        if ready:
            self.handle_key(sys.stdin.read(1))
        # Dead-man switch: do not continue a movement after key input stops.
        if time.monotonic() - self.last_key_time > 0.35:
            self.velocity, self.yaw_rate = [0.0, 0.0, 0.0], 0.0
        now = self.timestamp_us()
        mode = OffboardControlMode(timestamp=now, position=False, velocity=True,
                                  acceleration=False, attitude=False, body_rate=False,
                                  thrust_and_torque=False, direct_actuator=False)
        point = TrajectorySetpoint()
        point.timestamp = now
        point.position = [math.nan, math.nan, math.nan]
        point.velocity = self.velocity
        point.acceleration = [math.nan, math.nan, math.nan]
        point.yaw = math.nan
        point.yawspeed = self.yaw_rate
        self.mode_pub.publish(mode)
        self.setpoint_pub.publish(point)
        self.warmup_count += 1

    def destroy_node(self):
        if self.terminal_state:
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self.terminal_state)
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = KeyboardOffboard()
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if node:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
