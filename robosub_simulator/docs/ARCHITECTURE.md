# RoboSub Simulator Architecture

## Package Dependency Graph

```
robosub_interfaces   (no ROS deps — pure message definitions)
       │
       ├──► robosub_tasks          (task plugin library)
       │         │
       │         └──► robosub_simulation    (mission manager)
       │
       ├──► robosub_control        (thruster alloc + PID)
       │
       ├──► robosub_teleop         (keyboard/joystick)
       │
       └──► robosub_dataset_tools  (recording + randomization)

vehicles/bluerov2 ──────────────────────────────► robosub_simulation
vehicles/example_custom_auv ────────────────────► (standalone)
```

## Data Flow

```
Simulation Physics (Stonefish)
        │
        ▼ sensor topics
 /bluerov2/imu/data
 /bluerov2/depth
 /bluerov2/odom
 /bluerov2/camera/front/image_raw
 /bluerov2/camera/down/image_raw
        │
        ▼ consumed by
 ┌──────────────────────────────────┐
 │   DepthHeadingController         │
 │   (50 Hz PID loop)               │
 │                                  │
 │   cmd_vel_raw ──► cmd_vel        │
 │   (adds depth/heading correction)│
 └──────────────┬───────────────────┘
                │
                ▼ cmd_vel
 ┌──────────────────────────────────┐
 │   ThrusterManager                │
 │   (TAM pseudo-inverse)           │
 │                                  │
 │   cmd_vel ──► thruster_commands  │
 │   (6-DOF wrench → 6 forces)      │
 └──────────────┬───────────────────┘
                │
                ▼ thruster_commands
        Stonefish Thrusters
```

## Task State Machine

```
IDLE ──activate()──► ACTIVE ──success──► COMPLETED
                       │
                       ├── timeout ──► TIMEOUT
                       │
                       └── failure ──► FAILED

TaskBase.update() is called at update_rate_hz.
State transitions trigger publishStatus() and MissionManager.onTaskStatusUpdate().
```

## Thrust Allocation

The BlueROV2 6-thruster configuration uses a Thrust Allocation Matrix (TAM):

```
TAM (6×6 matrix):
  rows = [surge, sway, heave, roll, pitch, yaw]
  cols = [T1, T2, T3, T4, T5, T6]

forces = TAM⁺ · wrench

where TAM⁺ is the Moore-Penrose pseudo-inverse computed via SVD.
Forces are then saturated to [min_force, max_force] with uniform scaling
to preserve thrust direction under saturation.
```

## Vehicle Plugin System

The vehicle spawner reads `vehicle_config.yaml` from the vehicle package.
It automatically:
1. Loads and parses the URDF/XACRO model
2. Reads thruster positions and builds the TAM
3. Configures sensor parameters
4. Launches the control stack with vehicle-specific gains
5. Sets ROS2 topic remappings under the vehicle namespace

Adding a new vehicle requires zero changes to framework code.

## Scoring System

Scoring is event-driven:
- Tasks call `addPoints()` / `addPenalty()` as criteria are met
- `TaskBase.publishStatus()` sends `TaskStatus` to `/robosub/tasks/<name>/status`
- `MissionManager.onTaskStatusUpdate()` receives these and accumulates `total_score_`
- `Score` message is published at 5 Hz to `/robosub/score`

## Domain Randomization Pipeline

```
DomainRandomizer ──► /robosub/randomization/config  (JSON string)
                 ──► /robosub/env/turbidity          (Float32)
                 ──► /robosub/env/current_x          (Float32)
                 ──► /robosub/env/current_y          (Float32)

Stonefish bridge (future work) subscribes to these and applies
environment changes at the physics level between episodes.

For ML training, the recommended pipeline:
  1. ros2 service call /robosub/randomize → new episode begins
  2. DatasetRecorder records camera + metadata
  3. After N frames, call /robosub/randomize again
  4. Export dataset with export_dataset.py
```
