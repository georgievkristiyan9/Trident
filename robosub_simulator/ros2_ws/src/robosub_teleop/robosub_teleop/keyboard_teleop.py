#!/usr/bin/env python3
"""
keyboard_teleop.py
Keyboard teleoperation for the RoboSub simulator.

Controls:
  W/S   : Surge   (forward/backward)
  A/D   : Yaw     (left/right rotation)
  Q/E   : Sway    (lateral left/right)
  R/F   : Heave   (up/down depth)
  Z/X   : Roll    (left/right roll tilt)
  T/G   : Pitch   (nose up/down)

  SPACE : Emergency stop (all zero)
  +/-   : Speed scaling up/down
  H     : Help / show controls

Publishes:
  /<namespace>/cmd_vel_raw  (geometry_msgs/Twist)
  /<namespace>/setpoints/depth   (std_msgs/Float32)
  /<namespace>/setpoints/heading (std_msgs/Float32)
"""

import sys
import select
import tty
import termios
import threading

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Float32
from rclpy.qos import QoSProfile

# Key bindings: key -> (axis, direction)
KEY_BINDINGS = {
    'w': ('surge',   +1),
    's': ('surge',   -1),
    'a': ('yaw',     +1),  # Port turn
    'd': ('yaw',     -1),  # Starboard turn
    'q': ('sway',    +1),
    'e': ('sway',    -1),
    'r': ('heave',   +1),  # Surface
    'f': ('heave',   -1),  # Dive
    'z': ('roll',    +1),
    'x': ('roll',    -1),
    't': ('pitch',   +1),
    'g': ('pitch',   -1),
}

SPEED_SCALE_DEFAULT = 0.5
SPEED_SCALE_MIN     = 0.1
SPEED_SCALE_MAX     = 1.0
SPEED_SCALE_STEP    = 0.1

HELP_MSG = """
=============================================================
  RoboSub Keyboard Teleoperation
=============================================================
  W / S        : Surge     (forward / backward)
  A / D        : Yaw       (turn port / starboard)
  Q / E        : Sway      (lateral left / right)
  R / F        : Heave     (ascend / descend)
  Z / X        : Roll      (port / starboard roll)
  T / G        : Pitch     (nose up / nose down)

  SPACE        : Emergency STOP
  + / -        : Increase / Decrease speed scale
  H            : Show this help

  CTRL+C       : Quit
=============================================================
"""


def get_key(timeout=0.1):
    """Read a single keypress from stdin (non-blocking with timeout)."""
    fd = sys.stdin.fileno()
    old_settings = termios.tcgetattr(fd)
    try:
        tty.setraw(fd)
        rlist, _, _ = select.select([sys.stdin], [], [], timeout)
        if rlist:
            key = sys.stdin.read(1)
        else:
            key = ''
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)
    return key


class KeyboardTeleop(Node):
    def __init__(self):
        super().__init__('keyboard_teleop')

        self.declare_parameter('namespace',         'bluerov2')
        self.declare_parameter('publish_rate_hz',    20.0)
        self.declare_parameter('speed_scale',        SPEED_SCALE_DEFAULT)

        ns          = self.get_parameter('namespace').get_parameter_value().string_value
        publish_rate = self.get_parameter('publish_rate_hz').get_parameter_value().double_value
        self.speed_scale = self.get_parameter('speed_scale').get_parameter_value().double_value

        qos = QoSProfile(depth=10)
        self.cmd_pub = self.create_publisher(Twist, f'/{ns}/cmd_vel_raw', qos)
        self.depth_sp_pub  = self.create_publisher(Float32, f'/{ns}/setpoints/depth',   qos)
        self.heading_sp_pub= self.create_publisher(Float32, f'/{ns}/setpoints/heading', qos)

        self.twist = Twist()
        self.active_keys: set = set()
        self.running = True

        # Timer publishes current twist at fixed rate
        period = 1.0 / publish_rate
        self.timer = self.create_timer(period, self._publish_twist)

        self.get_logger().info(HELP_MSG)
        self.get_logger().info(
            f"Keyboard teleop started (namespace={ns}, scale={self.speed_scale:.1f})")

    def _publish_twist(self):
        """Publish the current twist command."""
        self.cmd_pub.publish(self.twist)

    def process_key(self, key: str):
        if not key:
            # Key released — stop all motion
            self.twist = Twist()
            return

        key_lower = key.lower()

        # Emergency stop
        if key == ' ':
            self.twist = Twist()
            self.get_logger().info("EMERGENCY STOP")
            return

        # Help
        if key_lower == 'h':
            print(HELP_MSG)
            return

        # Speed scaling
        if key in ('+', '='):
            self.speed_scale = min(SPEED_SCALE_MAX, self.speed_scale + SPEED_SCALE_STEP)
            self.get_logger().info(f"Speed scale: {self.speed_scale:.1f}")
            return
        if key == '-':
            self.speed_scale = max(SPEED_SCALE_MIN, self.speed_scale - SPEED_SCALE_STEP)
            self.get_logger().info(f"Speed scale: {self.speed_scale:.1f}")
            return

        # Motion keys
        if key_lower in KEY_BINDINGS:
            axis, direction = KEY_BINDINGS[key_lower]
            value = direction * self.speed_scale
            twist = Twist()
            if axis == 'surge':
                twist.linear.x  = value
            elif axis == 'sway':
                twist.linear.y  = value
            elif axis == 'heave':
                twist.linear.z  = value
            elif axis == 'roll':
                twist.angular.x = value
            elif axis == 'pitch':
                twist.angular.y = value
            elif axis == 'yaw':
                twist.angular.z = value
            self.twist = twist
        else:
            # Unknown key → stop
            self.twist = Twist()

    def spin_keyboard(self):
        """Blocking loop that reads keypresses in main thread."""
        print(HELP_MSG)
        try:
            while self.running and rclpy.ok():
                key = get_key(timeout=0.05)
                self.process_key(key)
        except Exception as e:
            self.get_logger().error(f"Keyboard error: {e}")
        finally:
            # Send stop command on exit
            self.twist = Twist()
            self.cmd_pub.publish(self.twist)


def main(args=None):
    rclpy.init(args=args)
    node = KeyboardTeleop()

    # Spin ROS in a background thread
    spin_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin_thread.start()

    try:
        node.spin_keyboard()
    except KeyboardInterrupt:
        pass
    finally:
        node.running = False
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
