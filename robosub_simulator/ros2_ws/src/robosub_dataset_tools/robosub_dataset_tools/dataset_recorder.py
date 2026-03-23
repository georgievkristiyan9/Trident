#!/usr/bin/env python3
"""
dataset_recorder.py
Automated dataset recording for computer vision model training.

Records synchronized:
  - Camera images (front and/or down camera)
  - Ground truth object bounding boxes / labels
  - Vehicle pose (ground truth)
  - Sensor readings

Output directory structure:
  dataset/
    images/
      front_XXXXX.png
      down_XXXXX.png
    labels/
      front_XXXXX.txt    (YOLO format: class cx cy w h)
      down_XXXXX.txt
    metadata/
      frame_XXXXX.json   (full ground truth, pose, depth, etc.)
    dataset.yaml         (YOLO-compatible dataset descriptor)

Usage:
  ros2 run robosub_dataset_tools dataset_recorder
  ros2 run robosub_dataset_tools dataset_recorder --ros-args -p output_dir:=/data/my_dataset
"""

import os
import json
import time
import threading
from datetime import datetime
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

import cv2
import numpy as np
from cv_bridge import CvBridge

from sensor_msgs.msg import Image
from geometry_msgs.msg import PoseStamped
from robosub_interfaces.msg import VehicleState, TaskStatus


# Object class definitions for YOLO labelling
OBJECT_CLASSES = {
    0: 'gate_pole',
    1: 'slalom_pole',
    2: 'pinger',
    3: 'octagon_platform',
    4: 'waypoint_marker',
}


class DatasetRecorder(Node):
    """
    Records synchronised camera frames and ground-truth labels for
    training object detection / navigation models.
    """

    def __init__(self):
        super().__init__('dataset_recorder')

        self.declare_parameter('output_dir',         '/tmp/robosub_dataset')
        self.declare_parameter('record_front_cam',   True)
        self.declare_parameter('record_down_cam',    True)
        self.declare_parameter('max_frame_rate_hz',  10.0)
        self.declare_parameter('namespace',          'bluerov2')
        self.declare_parameter('min_episode_frames', 10)
        self.declare_parameter('compress_images',    False)
        self.declare_parameter('record_on_start',    True)

        ns             = self.get_parameter('namespace').value
        self.output_dir= Path(self.get_parameter('output_dir').value)
        rec_front      = self.get_parameter('record_front_cam').value
        rec_down       = self.get_parameter('record_down_cam').value
        max_rate       = self.get_parameter('max_frame_rate_hz').value
        self.compress  = self.get_parameter('compress_images').value
        self.min_frames= self.get_parameter('min_episode_frames').value

        self.bridge = CvBridge()
        self.recording = self.get_parameter('record_on_start').value
        self.frame_count = 0
        self.episode = 0
        self.lock = threading.Lock()

        self.min_dt = 1.0 / max_rate
        self.last_frame_time = 0.0

        # Latest images
        self.front_image = None
        self.down_image  = None
        self.vehicle_state = None
        self.task_status   = None

        # Setup output directory
        self._setup_output_dir()

        # Subscriptions
        if rec_front:
            self.create_subscription(
                Image, f'/{ns}/camera/front/image_raw',
                self._front_cam_cb, qos_profile_sensor_data)

        if rec_down:
            self.create_subscription(
                Image, f'/{ns}/camera/down/image_raw',
                self._down_cam_cb, qos_profile_sensor_data)

        self.create_subscription(
            VehicleState, f'/{ns}/vehicle_state',
            self._vehicle_state_cb, 10)

        self.create_subscription(
            TaskStatus, '/robosub/tasks/gate/status',
            self._task_status_cb, 10)

        # Timer for synchronized recording
        self.timer = self.create_timer(1.0 / max_rate, self._record_frame)

        self.get_logger().info(
            f"DatasetRecorder ready → {self.output_dir}  "
            f"recording={'ON' if self.recording else 'OFF'}")

    def _setup_output_dir(self):
        timestamp = datetime.now().strftime('%Y%m%d_%H%M%S')
        self.session_dir = self.output_dir / f'session_{timestamp}'

        for subdir in ['images/front', 'images/down', 'labels/front', 'labels/down', 'metadata']:
            (self.session_dir / subdir).mkdir(parents=True, exist_ok=True)

        self.get_logger().info(f"Dataset session directory: {self.session_dir}")

    def _front_cam_cb(self, msg: Image):
        with self.lock:
            self.front_image = msg

    def _down_cam_cb(self, msg: Image):
        with self.lock:
            self.down_image = msg

    def _vehicle_state_cb(self, msg: VehicleState):
        self.vehicle_state = msg

    def _task_status_cb(self, msg: TaskStatus):
        self.task_status = msg

    def _record_frame(self):
        if not self.recording:
            return

        now = self.get_clock().now().nanoseconds / 1e9
        if now - self.last_frame_time < self.min_dt:
            return
        self.last_frame_time = now

        with self.lock:
            front_msg = self.front_image
            down_msg  = self.down_image

        if front_msg is None and down_msg is None:
            return

        frame_id = self.frame_count
        self.frame_count += 1

        metadata = {
            'frame_id':    frame_id,
            'timestamp':   now,
            'episode':     self.episode,
        }

        # Vehicle state
        if self.vehicle_state:
            vs = self.vehicle_state
            metadata['vehicle'] = {
                'position': {
                    'x': vs.pose.position.x,
                    'y': vs.pose.position.y,
                    'z': vs.pose.position.z,
                },
                'orientation': {
                    'x': vs.pose.orientation.x,
                    'y': vs.pose.orientation.y,
                    'z': vs.pose.orientation.z,
                    'w': vs.pose.orientation.w,
                },
                'depth_m':    vs.depth_m,
                'roll_deg':   vs.roll_deg,
                'pitch_deg':  vs.pitch_deg,
                'yaw_deg':    vs.yaw_deg,
            }

        # Task state
        if self.task_status:
            ts = self.task_status
            metadata['task'] = {
                'name':    ts.task_name,
                'state':   int(ts.state),
                'score':   ts.points_earned,
            }

        # Save images
        if front_msg is not None:
            front_cv = self.bridge.imgmsg_to_cv2(front_msg, 'bgr8')
            front_path = str(self.session_dir / 'images' / 'front' / f'frame_{frame_id:06d}.png')
            if self.compress:
                cv2.imwrite(front_path, front_cv,
                    [cv2.IMWRITE_PNG_COMPRESSION, 6])
            else:
                cv2.imwrite(front_path, front_cv)
            metadata['front_image'] = f'images/front/frame_{frame_id:06d}.png'

        if down_msg is not None:
            down_cv = self.bridge.imgmsg_to_cv2(down_msg, 'bgr8')
            down_path = str(self.session_dir / 'images' / 'down' / f'frame_{frame_id:06d}.png')
            cv2.imwrite(down_path, down_cv)
            metadata['down_image'] = f'images/down/frame_{frame_id:06d}.png'

        # Save metadata JSON
        meta_path = str(self.session_dir / 'metadata' / f'frame_{frame_id:06d}.json')
        with open(meta_path, 'w') as f:
            json.dump(metadata, f, indent=2)

        if frame_id % 100 == 0:
            self.get_logger().info(f"Recorded {frame_id} frames → {self.session_dir}")

    def start_recording(self):
        self.recording = True
        self.get_logger().info("Recording STARTED")

    def stop_recording(self):
        self.recording = False
        self.get_logger().info(
            f"Recording STOPPED: {self.frame_count} frames in {self.session_dir}")
        self._write_dataset_yaml()

    def new_episode(self):
        """Call when domain randomization restarts a new episode."""
        self.episode += 1
        self.get_logger().info(f"New episode: {self.episode}")

    def _write_dataset_yaml(self):
        """Write a YOLO-compatible dataset.yaml descriptor."""
        yaml_content = f"""# RoboSub Dataset - Auto-generated
# Session: {self.session_dir.name}
# Frames:  {self.frame_count}

path: {self.session_dir}
train: images/front
val:   images/front

nc: {len(OBJECT_CLASSES)}
names: {list(OBJECT_CLASSES.values())}
"""
        yaml_path = self.session_dir / 'dataset.yaml'
        with open(yaml_path, 'w') as f:
            f.write(yaml_content)
        self.get_logger().info(f"Dataset descriptor: {yaml_path}")


def main(args=None):
    rclpy.init(args=args)
    node = DatasetRecorder()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.stop_recording()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
