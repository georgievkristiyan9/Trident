#!/usr/bin/env python3
"""
spawn_vehicle.py — Spawns an AUV into Gazebo Harmonic via ros_gz_sim create.

Steps:
  1. Runs xacro on the .urdf.xacro file to produce URDF XML.
  2. Writes URDF to a temp file.
  3. Calls ``ros2 run ros_gz_sim create`` which handles URDF→SDF conversion
     and calls the Gazebo Transport spawn service internally.
  4. Exits.
"""

from __future__ import annotations

import math
import os
import subprocess
import sys
import tempfile
import time
from pathlib import Path

import rclpy
from rclpy.node import Node


class VehicleSpawner(Node):

    def __init__(self) -> None:
        super().__init__("vehicle_spawner")

        self.declare_parameter("active_vehicle",  "bluerov2")
        self.declare_parameter("namespace",       "auv")
        self.declare_parameter("model_name",      "bluerov2")
        self.declare_parameter("urdf_path",       "")
        self.declare_parameter("spawn_x",         0.0)
        self.declare_parameter("spawn_y",         0.0)
        self.declare_parameter("spawn_z",         -0.5)
        self.declare_parameter("spawn_roll",      0.0)
        self.declare_parameter("spawn_pitch",     0.0)
        self.declare_parameter("spawn_yaw",       0.0)
        self.declare_parameter("world_name",      "robosub_pool")
        self.declare_parameter("spawn_timeout_s", 60.0)

        self._active_vehicle = self.get_parameter("active_vehicle").value
        self._namespace      = self.get_parameter("namespace").value
        self._model_name     = self.get_parameter("model_name").value
        self._urdf_path      = self.get_parameter("urdf_path").value
        self._spawn_x        = float(self.get_parameter("spawn_x").value)
        self._spawn_y        = float(self.get_parameter("spawn_y").value)
        self._spawn_z        = float(self.get_parameter("spawn_z").value)
        self._spawn_roll     = float(self.get_parameter("spawn_roll").value)
        self._spawn_pitch    = float(self.get_parameter("spawn_pitch").value)
        self._spawn_yaw      = float(self.get_parameter("spawn_yaw").value)
        self._world_name     = self.get_parameter("world_name").value
        self._timeout        = float(self.get_parameter("spawn_timeout_s").value)

        self.get_logger().info(
            f"VehicleSpawner: vehicle={self._active_vehicle} "
            f"model={self._model_name}  ns={self._namespace}"
        )
        self._do_spawn()

    # ------------------------------------------------------------------

    def _resolve_model(self) -> tuple[str, str]:
        """
        Return (tmp_file_path, file_content) ready to pass to ros_gz_sim create.

        - .sdf        : used as-is, written to a temp .sdf file
        - .urdf       : used as-is, written to a temp .urdf file
        - .urdf.xacro : processed with xacro, written to a temp .urdf file
        """
        path = Path(self._urdf_path)
        if not path.exists():
            raise FileNotFoundError(f"Model file not found: {self._urdf_path}")

        if path.suffix == ".sdf":
            self.get_logger().info(f"Using SDF directly: {path}")
            return str(path), path.read_text()

        if path.suffix == ".xacro":
            self.get_logger().info(f"Running xacro: {path}")
            r = subprocess.run(
                ["xacro", str(path), f"namespace:={self._namespace}"],
                capture_output=True, text=True, timeout=30,
            )
            if r.returncode != 0:
                raise RuntimeError(f"xacro failed:\n{r.stdout}\n{r.stderr}")
            return "urdf", r.stdout

        # plain .urdf
        return "urdf", path.read_text()

    def _wait_for_gz_world(self) -> None:
        """Poll gz service -l until /world/<name>/create appears."""
        svc = f"/world/{self._world_name}/create"
        deadline = time.monotonic() + self._timeout
        self.get_logger().info(f"Waiting for Gazebo world '{self._world_name}' ...")
        while True:
            r = subprocess.run(
                ["gz", "service", "-l"],
                capture_output=True, text=True, timeout=10,
            )
            if svc in r.stdout:
                self.get_logger().info("Gazebo world ready.")
                return
            if time.monotonic() > deadline:
                raise TimeoutError(f"Timed out waiting for {svc}")
            self.get_logger().info("  still waiting ...")
            time.sleep(2.0)

    def _do_spawn(self) -> None:
        # 1. Resolve model file (SDF used as-is; xacro → URDF XML)
        try:
            src_hint, model_xml = self._resolve_model()
        except Exception as exc:
            self.get_logger().error(f"Model resolution failed: {exc}")
            sys.exit(1)

        # 2. Write to temp file (keep correct extension for ros_gz_sim create)
        suffix = ".sdf" if src_hint.endswith(".sdf") else ".urdf"
        fd, model_tmp = tempfile.mkstemp(suffix=suffix)
        os.close(fd)
        with open(model_tmp, "w") as f:
            f.write(model_xml)
        urdf_tmp = model_tmp  # reuse variable name for cleanup block below

        try:
            # 3. Wait for Gazebo to have the world loaded
            try:
                self._wait_for_gz_world()
            except TimeoutError as exc:
                self.get_logger().error(str(exc))
                sys.exit(1)

            # 4. Spawn via ros2 run ros_gz_sim create
            #    This tool handles URDF → SDF conversion internally and
            #    calls the Gazebo Transport /world/<world>/create service.
            cmd = [
                "ros2", "run", "ros_gz_sim", "create",
                "-world", self._world_name,
                "-file",  model_tmp,
                "-name",  self._model_name,
                "-x",     str(self._spawn_x),
                "-y",     str(self._spawn_y),
                "-z",     str(self._spawn_z),
                "-R",     str(self._spawn_roll),
                "-P",     str(self._spawn_pitch),
                "-Y",     str(self._spawn_yaw),
            ]

            self.get_logger().info(
                f"Spawning '{self._model_name}' at "
                f"({self._spawn_x:.2f}, {self._spawn_y:.2f}, {self._spawn_z:.2f}) "
                f"yaw={self._spawn_yaw:.2f} via ros_gz_sim create"
            )
            self.get_logger().info("cmd: " + " ".join(cmd))

            r = subprocess.run(cmd, capture_output=True, text=True, timeout=60)

            self.get_logger().info(f"stdout: {r.stdout.strip()}")
            if r.stderr.strip():
                self.get_logger().warn(f"stderr: {r.stderr.strip()}")

            if r.returncode != 0:
                self.get_logger().error(
                    f"ros_gz_sim create failed (rc={r.returncode})"
                )
                sys.exit(1)

            self.get_logger().info(
                f"Successfully spawned '{self._model_name}' in '{self._world_name}'"
            )

        finally:
            try:
                os.unlink(urdf_tmp)
            except OSError:
                pass


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = VehicleSpawner()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
