#!/usr/bin/env python3
"""
teleop_keyboard.py — Keyboard teleop for BlueROV2 in Gazebo Harmonic.

Publishes thrust commands directly to the 6 thruster topics via ros_gz_bridge.

BlueROV2 Heavy thruster layout (top-down view, forward = +X):

        1 (FL,45°)       2 (FR,-45°)
            \\           /
             \\  FRONT  /
              +-------+
              |       |     5 (vertical right, -Y)
              |  CG   |     6 (vertical left,  +Y)
              +-------+
             /  REAR   \\
            /           \\
        3 (RL,-45°)      4 (RR,45°)

Controls:
    W / S   — forward / backward   (surge)
    A / D   — turn left / right    (yaw)
    Q / E   — strafe left / right  (sway)
    R / F   — ascend / descend     (heave)
    X       — emergency stop (zero all thrusters)
    +/-     — increase / decrease thrust power
    Ctrl+C  — quit
"""

from __future__ import annotations

import sys
import termios
import tty

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64


HELP_TEXT = """
--------------------------------------------------
  BlueROV2 Keyboard Teleop
--------------------------------------------------
  W/S : forward / backward
  A/D : turn left / right
  Q/E : strafe left / right
  R/F : ascend / descend
  X   : emergency stop
  +/- : increase / decrease power
  Ctrl+C : quit
--------------------------------------------------
"""

# Thruster mixing matrix: maps [surge, sway, yaw, heave] → 6 thruster forces.
# Signs derived from the BlueROV2 Heavy thruster geometry.
# Rows: thruster 1-6.  Columns: surge, sway, yaw, heave.
# Mixer for BlueROV2 Heavy vectored 6-DOF.
# Empirically tested: all horizontal thrusters with positive input push backward.
# T1 positive → backward + -Y    T2 positive → backward + +Y
# T3 positive → backward + +Y    T4 positive → backward + -Y
# So for forward: all negative.  Sway/yaw use differential signs.
# T3/T4 have reversed thrust_coefficient (-0.02 vs +0.02 on T1/T2).
# Same input value → opposite force direction. So T3/T4 surge sign
# must be flipped relative to T1/T2 for all thrusters to push the same way.
MIXER = [
    # surge  sway   yaw   heave
    [-1.0,  -1.0,  -1.0,  0.0],   # T1 — front-right (+coeff)
    [-1.0,   1.0,   1.0,  0.0],   # T2 — front-left  (+coeff)
    [ 1.0,   1.0,  -1.0,  0.0],   # T3 — rear-right  (-coeff, surge flipped)
    [ 1.0,  -1.0,   1.0,  0.0],   # T4 — rear-left   (-coeff, surge flipped)
    [ 0.0,   0.0,   0.0, -1.0],   # T5 — right vertical
    [ 0.0,   0.0,   0.0, -1.0],   # T6 — left  vertical
]


def get_key(settings) -> str:
    """Read a single keypress from stdin."""
    tty.setraw(sys.stdin.fileno())
    try:
        key = sys.stdin.read(1)
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
    return key


class TeleopNode(Node):

    def __init__(self) -> None:
        super().__init__("teleop_keyboard")

        self.declare_parameter("model_name", "bluerov2")
        self.declare_parameter("thrust_force", 15.0)
        self.declare_parameter("thrust_step", 5.0)

        model = self.get_parameter("model_name").value
        self._thrust = self.get_parameter("thrust_force").value
        self._step = self.get_parameter("thrust_step").value

        # Create publishers for each thruster
        self._pubs: list[rclpy.publisher.Publisher] = []
        for i in range(1, 7):
            topic = f"/model/{model}/joint/thruster{i}_joint/cmd_thrust"
            self._pubs.append(self.create_publisher(Float64, topic, 10))

        self.get_logger().info(f"Teleop ready — thrust={self._thrust:.0f} N")

    def publish_thrusts(self, surge: float, sway: float, yaw: float, heave: float) -> None:
        for i, row in enumerate(MIXER):
            force = (
                row[0] * surge +
                row[1] * sway +
                row[2] * yaw +
                row[3] * heave
            )
            msg = Float64()
            msg.data = force
            self._pubs[i].publish(msg)

    def stop(self) -> None:
        for pub in self._pubs:
            msg = Float64()
            msg.data = 0.0
            pub.publish(msg)

    def run(self) -> None:
        settings = termios.tcgetattr(sys.stdin)
        print(HELP_TEXT)
        print(f"  Thrust: {self._thrust:.0f} N")

        try:
            while True:
                key = get_key(settings)

                surge = sway = yaw = heave = 0.0

                if key == 'w':
                    surge = self._thrust
                elif key == 's':
                    surge = -self._thrust
                elif key == 'a':
                    yaw = self._thrust
                elif key == 'd':
                    yaw = -self._thrust
                elif key == 'q':
                    sway = self._thrust
                elif key == 'e':
                    sway = -self._thrust
                elif key == 'r':
                    heave = self._thrust
                elif key == 'f':
                    heave = -self._thrust
                elif key == 'x':
                    self.stop()
                    print("\r  STOP                    ")
                    continue
                elif key == '+' or key == '=':
                    self._thrust = min(self._thrust + self._step, 50.0)
                    print(f"\r  Thrust: {self._thrust:.0f} N           ")
                    continue
                elif key == '-':
                    self._thrust = max(self._thrust - self._step, 10.0)
                    print(f"\r  Thrust: {self._thrust:.0f} N           ")
                    continue
                elif key == '\x03':  # Ctrl+C
                    break
                else:
                    # Release — stop
                    self.stop()
                    continue

                self.publish_thrusts(surge, sway, yaw, heave)
                direction = {
                    'w': 'FORWARD', 's': 'BACKWARD',
                    'a': 'YAW LEFT', 'd': 'YAW RIGHT',
                    'q': 'STRAFE LEFT', 'e': 'STRAFE RIGHT',
                    'r': 'ASCEND', 'f': 'DESCEND',
                }.get(key, '')
                print(f"\r  {direction:15s} @ {self._thrust:.0f} N", end="")

        finally:
            self.stop()
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
            print("\n  Teleop stopped.")


def main(args=None):
    rclpy.init(args=args)
    node = TeleopNode()
    try:
        node.run()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
