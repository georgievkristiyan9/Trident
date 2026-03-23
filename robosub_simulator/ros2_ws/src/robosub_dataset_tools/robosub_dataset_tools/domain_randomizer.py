#!/usr/bin/env python3
"""
domain_randomizer.py
Domain randomization node for generating diverse training data.

Randomizes:
  - Water turbidity (visual degradation coefficient)
  - Ambient lighting intensity and color temperature
  - Task object positions (within bounds)
  - Water current magnitude and direction
  - Sensor noise levels

Publishes randomization parameters to the simulation environment.
A new randomization episode is triggered via service call or timer.

Usage:
  ros2 run robosub_dataset_tools domain_randomizer
  ros2 service call /robosub/randomize std_srvs/srv/Trigger
"""

import random
import math
import json
from dataclasses import dataclass, asdict
from typing import Optional

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32, ColorRGBA, String
from std_srvs.srv import Trigger
from rcl_interfaces.msg import ParameterEvent


@dataclass
class RandomizationConfig:
    """Full randomization parameter set for one episode."""
    episode_id: int
    seed: int

    # Water properties
    turbidity_coeff: float      # 0.0 (clear) to 1.0 (murky)
    water_current_x: float      # m/s
    water_current_y: float      # m/s
    water_density: float        # kg/m^3 (1000 - 1035)

    # Lighting
    ambient_intensity: float    # 0.0 - 1.0
    sun_azimuth_deg: float
    sun_elevation_deg: float
    color_temperature_k: float  # 4000K (warm) - 7000K (cool)

    # Sensor noise scaling (multiplier on base noise)
    imu_noise_scale: float
    camera_noise_scale: float
    depth_noise_scale: float

    # Task object offsets (applied on top of configured positions)
    gate_x_offset: float
    gate_y_offset: float
    gate_yaw_offset_deg: float

    slalom_y_offset: float
    pinger_x_offset: float
    pinger_y_offset: float


class DomainRandomizer(Node):
    """
    Publishes environment randomization parameters each episode.
    Designed to work with the ML training pipeline.
    """

    def __init__(self):
        super().__init__('domain_randomizer')

        self.declare_parameter('auto_randomize_sec',     0.0)   # 0=manual only
        self.declare_parameter('randomize_on_start',     True)
        self.declare_parameter('config_path',            '')
        self.declare_parameter('fixed_seed',             -1)    # -1 = random

        auto_sec  = self.get_parameter('auto_randomize_sec').value
        on_start  = self.get_parameter('randomize_on_start').value
        self.fixed_seed = self.get_parameter('fixed_seed').value

        # Load randomization bounds from YAML (or use defaults)
        self.bounds = self._default_bounds()

        # Publishers
        self.config_pub = self.create_publisher(
            String, '/robosub/randomization/config', 10)
        self.turbidity_pub = self.create_publisher(
            Float32, '/robosub/env/turbidity', 10)
        self.current_x_pub = self.create_publisher(
            Float32, '/robosub/env/current_x', 10)
        self.current_y_pub = self.create_publisher(
            Float32, '/robosub/env/current_y', 10)

        # Service to trigger randomization manually
        self.randomize_srv = self.create_service(
            Trigger, '/robosub/randomize', self._handle_randomize)

        self.episode_id = 0

        if on_start:
            self._randomize()

        if auto_sec > 0:
            self.timer = self.create_timer(auto_sec, self._randomize)
            self.get_logger().info(
                f"Domain randomizer: auto-randomizing every {auto_sec:.1f}s")

        self.get_logger().info("Domain randomizer ready. Call /robosub/randomize to trigger.")

    def _default_bounds(self) -> dict:
        return {
            'turbidity':          (0.02, 0.40),
            'water_current_x':    (-0.3, 0.3),
            'water_current_y':    (-0.2, 0.2),
            'water_density':      (1020.0, 1030.0),
            'ambient_intensity':  (0.3, 1.0),
            'sun_azimuth':        (0.0, 360.0),
            'sun_elevation':      (10.0, 80.0),
            'color_temp_k':       (4500.0, 7000.0),
            'imu_noise_scale':    (0.7, 1.5),
            'camera_noise_scale': (0.5, 2.0),
            'depth_noise_scale':  (0.8, 1.2),
            'gate_x_offset':      (-0.5, 0.5),
            'gate_y_offset':      (-0.5, 0.5),
            'gate_yaw_offset':    (-15.0, 15.0),
            'slalom_y_offset':    (-0.3, 0.3),
            'pinger_x_offset':    (-2.0, 2.0),
            'pinger_y_offset':    (-2.0, 2.0),
        }

    def _uniform(self, key: str, rng: random.Random) -> float:
        lo, hi = self.bounds[key]
        return rng.uniform(lo, hi)

    def _randomize(self):
        seed = self.fixed_seed if self.fixed_seed >= 0 else random.randint(0, 2**31)
        rng  = random.Random(seed)

        self.episode_id += 1
        config = RandomizationConfig(
            episode_id = self.episode_id,
            seed       = seed,

            turbidity_coeff     = self._uniform('turbidity', rng),
            water_current_x     = self._uniform('water_current_x', rng),
            water_current_y     = self._uniform('water_current_y', rng),
            water_density       = self._uniform('water_density', rng),

            ambient_intensity   = self._uniform('ambient_intensity', rng),
            sun_azimuth_deg     = self._uniform('sun_azimuth', rng),
            sun_elevation_deg   = self._uniform('sun_elevation', rng),
            color_temperature_k = self._uniform('color_temp_k', rng),

            imu_noise_scale     = self._uniform('imu_noise_scale', rng),
            camera_noise_scale  = self._uniform('camera_noise_scale', rng),
            depth_noise_scale   = self._uniform('depth_noise_scale', rng),

            gate_x_offset       = self._uniform('gate_x_offset', rng),
            gate_y_offset       = self._uniform('gate_y_offset', rng),
            gate_yaw_offset_deg = self._uniform('gate_yaw_offset', rng),

            slalom_y_offset     = self._uniform('slalom_y_offset', rng),
            pinger_x_offset     = self._uniform('pinger_x_offset', rng),
            pinger_y_offset     = self._uniform('pinger_y_offset', rng),
        )

        # Publish full config as JSON
        msg = String()
        msg.data = json.dumps(asdict(config))
        self.config_pub.publish(msg)

        # Also publish individual params for easy consumption
        turb = Float32(); turb.data = config.turbidity_coeff
        self.turbidity_pub.publish(turb)

        cx = Float32(); cx.data = config.water_current_x
        self.current_x_pub.publish(cx)

        cy = Float32(); cy.data = config.water_current_y
        self.current_y_pub.publish(cy)

        self.get_logger().info(
            f"Episode {self.episode_id} | seed={seed} | "
            f"turbidity={config.turbidity_coeff:.3f} | "
            f"current=({config.water_current_x:.2f}, {config.water_current_y:.2f}) m/s")

        return config

    def _handle_randomize(self, request, response):
        self._randomize()
        response.success = True
        response.message = f"Episode {self.episode_id} randomized"
        return response


def main(args=None):
    rclpy.init(args=args)
    node = DomainRandomizer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
