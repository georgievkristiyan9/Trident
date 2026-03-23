#!/usr/bin/env python3
"""
joystick_teleop.py
Gamepad/joystick teleoperation for the RoboSub simulator.

Default mapping (PlayStation / Xbox style):
  Left stick Y     : Surge       (forward/backward)
  Left stick X     : Yaw         (turn)
  Right stick Y    : Heave       (ascend/descend)
  Right stick X    : Sway        (lateral)
  L2 / R2 (axes)   : Roll        (L2=port, R2=starboard)
  L1 / R1 (buttons): Pitch       (L1=down, R1=up)
  SHARE / SELECT   : Emergency stop
  OPTIONS / START  : Toggle depth-hold mode

Publishes:
  /<namespace>/cmd_vel_raw          (geometry_msgs/Twist)
  /<namespace>/setpoints/depth      (std_msgs/Float32)
  /<namespace>/setpoints/heading    (std_msgs/Float32)
"""

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Joy
from std_msgs.msg import Float32, Bool
from rclpy.qos import QoSProfile


class JoystickTeleop(Node):
    """Translates Joy messages to AUV velocity commands."""

    def __init__(self):
        super().__init__('joystick_teleop')

        # Declare parameters
        self.declare_parameter('namespace',         'bluerov2')
        self.declare_parameter('joy_topic',          '/joy')
        self.declare_parameter('publish_rate_hz',     50.0)
        self.declare_parameter('deadband',            0.05)
        self.declare_parameter('max_speed_scale',     1.0)

        # Axis mapping (0-indexed, from Joy.axes)
        self.declare_parameter('axis_surge',          1)   # Left stick Y
        self.declare_parameter('axis_sway',           0)   # Left stick X
        self.declare_parameter('axis_heave',          4)   # Right stick Y
        self.declare_parameter('axis_yaw',            3)   # Right stick X
        self.declare_parameter('axis_roll_port',      2)   # L2 trigger
        self.declare_parameter('axis_roll_stbd',      5)   # R2 trigger

        # Button mapping (0-indexed, from Joy.buttons)
        self.declare_parameter('btn_pitch_up',        5)   # R1
        self.declare_parameter('btn_pitch_down',      4)   # L1
        self.declare_parameter('btn_estop',           8)   # SHARE / SELECT
        self.declare_parameter('btn_depth_hold',      9)   # OPTIONS / START

        # Scale factors
        self.declare_parameter('scale_surge',         1.0)
        self.declare_parameter('scale_sway',          1.0)
        self.declare_parameter('scale_heave',         0.5)
        self.declare_parameter('scale_yaw',           0.8)
        self.declare_parameter('scale_roll',          0.3)
        self.declare_parameter('scale_pitch',         0.3)

        ns           = self.get_parameter('namespace').value
        joy_topic    = self.get_parameter('joy_topic').value
        publish_rate = self.get_parameter('publish_rate_hz').value

        self.deadband      = self.get_parameter('deadband').value
        self.max_scale     = self.get_parameter('max_speed_scale').value

        # Axis / button indices
        self.ax_surge      = self.get_parameter('axis_surge').value
        self.ax_sway       = self.get_parameter('axis_sway').value
        self.ax_heave      = self.get_parameter('axis_heave').value
        self.ax_yaw        = self.get_parameter('axis_yaw').value
        self.ax_roll_port  = self.get_parameter('axis_roll_port').value
        self.ax_roll_stbd  = self.get_parameter('axis_roll_stbd').value
        self.btn_pitch_up  = self.get_parameter('btn_pitch_up').value
        self.btn_pitch_dn  = self.get_parameter('btn_pitch_down').value
        self.btn_estop     = self.get_parameter('btn_estop').value
        self.btn_depth_hld = self.get_parameter('btn_depth_hold').value

        # Scale factors
        self.scale = {
            'surge': self.get_parameter('scale_surge').value,
            'sway':  self.get_parameter('scale_sway').value,
            'heave': self.get_parameter('scale_heave').value,
            'yaw':   self.get_parameter('scale_yaw').value,
            'roll':  self.get_parameter('scale_roll').value,
            'pitch': self.get_parameter('scale_pitch').value,
        }

        qos = QoSProfile(depth=10)
        self.cmd_pub       = self.create_publisher(Twist,  f'/{ns}/cmd_vel_raw',        qos)
        self.depth_sp_pub  = self.create_publisher(Float32, f'/{ns}/setpoints/depth',   qos)
        self.heading_sp_pub= self.create_publisher(Float32, f'/{ns}/setpoints/heading', qos)

        self.joy_sub = self.create_subscription(
            Joy, joy_topic, self._joy_callback, rclpy.qos.qos_profile_sensor_data)

        self.current_twist = Twist()
        self.estop_active  = False
        self.prev_buttons  = []

        # Publish at fixed rate
        period = 1.0 / publish_rate
        self.timer = self.create_timer(period, self._publish_twist)

        self.get_logger().info(
            f"Joystick teleop ready (namespace={ns}, joy={joy_topic})")
        self.get_logger().info(
            "Controls: LeftStick=surge/yaw, RightStick=heave/sway, "
            "L2/R2=roll, L1/R1=pitch, SHARE=estop")

    def _deadband(self, value: float) -> float:
        if abs(value) < self.deadband:
            return 0.0
        # Scale to 0-1 after deadband
        sign = 1.0 if value > 0 else -1.0
        return sign * (abs(value) - self.deadband) / (1.0 - self.deadband)

    def _joy_callback(self, msg: Joy):
        axes    = msg.axes
        buttons = msg.buttons

        # Emergency stop toggle
        if (len(buttons) > self.btn_estop and
                buttons[self.btn_estop] == 1 and
                (len(self.prev_buttons) <= self.btn_estop or
                 self.prev_buttons[self.btn_estop] == 0)):
            self.estop_active = not self.estop_active
            self.get_logger().warn(
                f"E-STOP {'ACTIVATED' if self.estop_active else 'RELEASED'}")

        self.prev_buttons = list(buttons)

        if self.estop_active:
            self.current_twist = Twist()
            return

        twist = Twist()

        def safe_axis(idx, invert=False):
            if idx < len(axes):
                v = self._deadband(axes[idx])
                return -v if invert else v
            return 0.0

        def safe_btn(idx):
            return float(buttons[idx]) if idx < len(buttons) else 0.0

        # Build twist
        twist.linear.x  = safe_axis(self.ax_surge) * self.scale['surge'] * self.max_scale
        twist.linear.y  = safe_axis(self.ax_sway)  * self.scale['sway']  * self.max_scale
        twist.linear.z  = safe_axis(self.ax_heave, invert=True) * self.scale['heave'] * self.max_scale
        twist.angular.z = safe_axis(self.ax_yaw, invert=True)   * self.scale['yaw']   * self.max_scale

        # Roll: difference between L2 and R2 (triggers return -1 to 1 on PS4)
        # Normalise: trigger at rest = 1.0, fully pressed = -1.0
        l2 = (1.0 - safe_axis(self.ax_roll_port)) / 2.0   # 0=rest, 1=full press
        r2 = (1.0 - safe_axis(self.ax_roll_stbd)) / 2.0
        twist.angular.x = (r2 - l2) * self.scale['roll'] * self.max_scale

        # Pitch: shoulder buttons
        pitch_up = safe_btn(self.btn_pitch_up)
        pitch_dn = safe_btn(self.btn_pitch_dn)
        twist.angular.y = (pitch_up - pitch_dn) * self.scale['pitch'] * self.max_scale

        self.current_twist = twist

    def _publish_twist(self):
        self.cmd_pub.publish(self.current_twist)


def main(args=None):
    rclpy.init(args=args)
    node = JoystickTeleop()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # Send stop on exit
        node.cmd_pub.publish(Twist())
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
