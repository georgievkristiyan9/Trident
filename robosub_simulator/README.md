# RoboSub Simulator

A complete, production-quality RoboSub competition simulator built on **ROS2 Humble** and the **Stonefish** underwater physics engine. Designed for university teams to test autonomy algorithms, practice manual control, and generate synthetic training data before competition.

---

## Features

- **Realistic underwater physics** via Stonefish (hydrodynamics, buoyancy, drag, thrusters)
- **BlueROV2 digital twin** with 6-thruster vectored configuration and full sensor suite
- **Plug-and-play vehicle system** — add any AUV by dropping 4 config files
- **5 competition tasks**: Gate, Slalom, Pinger, Octagon, Waypoint
- **Modular task plugin system** — each task is an independent C++ plugin
- **YAML-driven mission configuration** — full mission in one file
- **Automatic scoring** — real-time score tracking with criteria, penalties, time bonuses
- **Keyboard and joystick teleoperation**
- **Autonomous control interface** — clean ROS2 topics for any navigation stack
- **Domain randomization** — turbidity, lighting, current, object positions
- **Dataset recording** — synchronized camera images + ground truth labels
- **Docker environment** — one command to get running

---

## Repository Structure

```
robosub_simulator/
│
├── ros2_ws/src/
│   ├── robosub_interfaces/          # Custom ROS2 msgs, srvs, actions
│   ├── robosub_simulation/          # Mission manager, core coordinator
│   ├── robosub_tasks/               # Task plugins (gate, slalom, pinger, octagon, waypoint)
│   ├── robosub_control/             # Thruster manager, PID stabilization
│   ├── robosub_scoring/             # (integrated in mission_manager)
│   ├── robosub_teleop/              # Keyboard + joystick teleop
│   ├── robosub_dataset_tools/       # Dataset recorder, domain randomizer
│   └── vehicles/
│       ├── bluerov2/                # BlueROV2 URDF, thrusters, sensors, config
│       └── example_custom_auv/      # Template for adding custom AUVs
│
├── stonefish_worlds/
│   └── competition_pool.scn         # Full competition pool scenario
│
├── mission_configs/
│   ├── robosub_2026.yaml            # Full 5-task competition mission
│   ├── training_mission.yaml        # Simplified training mission
│   └── single_gate.yaml             # Single task for development
│
├── launch/
│   ├── start_simulation.launch.py   # Full simulation bringup
│   ├── run_mission.launch.py        # Start a mission
│   ├── dataset_record.launch.py     # Dataset recording
│   └── (teleop in robosub_teleop)
│
├── scripts/
│   ├── install_dependencies.sh      # Install all system deps
│   └── build.sh                     # Build ROS2 workspace
│
├── docker/
│   ├── Dockerfile                   # Ubuntu 22.04 + ROS2 Humble + Stonefish
│   └── docker-compose.yml          # Multi-service deployment
│
└── docs/
    └── ARCHITECTURE.md
```

---

## Installation

### Option A: Native Ubuntu 22.04

```bash
# Clone the repository
git clone https://github.com/your-team/robosub_simulator.git
cd robosub_simulator

# Install all dependencies (ROS2 Humble, Stonefish, etc.)
./scripts/install_dependencies.sh

# Build the workspace
source /opt/ros/humble/setup.bash
./scripts/build.sh

# Source the workspace
source ros2_ws/install/setup.bash
```

### Option B: Docker

```bash
# Build the Docker image (first time ~15 minutes)
cd docker
docker-compose build

# Start the simulation
docker-compose up sim

# In another terminal, launch teleoperation
docker-compose run --rm teleop
```

---

## Quick Start

### 1. Start the simulation

```bash
source /opt/ros/humble/setup.bash
source ros2_ws/install/setup.bash

ros2 launch robosub_simulator start_simulation.launch.py
```

This launches:
- Stonefish physics simulator with the competition pool
- BlueROV2 vehicle
- Depth + heading stabilization controller
- Thruster allocation manager
- Mission manager
- RViz2 visualizer

### 2. Teleoperation

**Keyboard control:**
```bash
ros2 launch robosub_teleop teleop.launch.py mode:=keyboard
```

| Key     | Action           |
|---------|-----------------|
| W / S   | Surge (forward/back) |
| A / D   | Yaw (turn left/right) |
| Q / E   | Sway (strafe) |
| R / F   | Heave (ascend/descend) |
| Z / X   | Roll |
| T / G   | Pitch |
| SPACE   | Emergency stop |
| + / -   | Speed scale up/down |

**Joystick control:**
```bash
ros2 launch robosub_teleop teleop.launch.py mode:=joystick
```

### 3. Run a competition mission

```bash
# Full 2026 competition mission
ros2 launch robosub_simulator run_mission.launch.py mission:=robosub_2026

# Quick training mission
ros2 launch robosub_simulator run_mission.launch.py mission:=training_mission

# Or use the action client directly
ros2 action send_goal /robosub/run_mission robosub_interfaces/action/RunMission \
    "{mission_config_path: '/path/to/mission.yaml'}"
```

### 4. Monitor score

```bash
# Watch live score
ros2 topic echo /robosub/score

# Watch task status
ros2 topic echo /robosub/tasks/gate/status
ros2 topic echo /robosub/tasks/slalom/status
ros2 topic echo /robosub/tasks/pinger/status

# Full mission state
ros2 topic echo /robosub/mission_state
```

### 5. Record a training dataset

```bash
ros2 launch robosub_simulator dataset_record.launch.py \
    output_dir:=/path/to/dataset \
    rate:=10 \
    randomize:=true \
    randomize_interval:=30.0
```

### 6. Domain randomization (standalone)

```bash
ros2 run robosub_dataset_tools domain_randomizer

# Trigger a new episode
ros2 service call /robosub/randomize std_srvs/srv/Trigger
```

---

## ROS2 Topic Reference

### Vehicle Topics (under `/bluerov2/`)

| Topic | Type | Direction | Description |
|-------|------|-----------|-------------|
| `cmd_vel_raw` | `geometry_msgs/Twist` | INPUT | Raw velocity from teleop/autonomy |
| `cmd_vel` | `geometry_msgs/Twist` | INPUT | Stabilized velocity → thruster manager |
| `thruster_commands` | `ThrusterCommand` | OUTPUT | Per-thruster force commands |
| `imu/data` | `sensor_msgs/Imu` | OUTPUT | 200 Hz IMU |
| `depth` | `std_msgs/Float32` | OUTPUT | Depth sensor (metres) |
| `odom` | `nav_msgs/Odometry` | OUTPUT | Ground-truth odometry |
| `ve

cont/image_raw` | `sensor_msgs/Image` | OUTPUT | 640×480 front camera @ 30Hz |

| `camera/down/image_raw` | `sensor_msgs/Image` | OUTPUT | 640×480 downward camera @ 30Hz |
| `setpoints/depth` | `std_msgs/Float32` | INPUT | Depth hold target (metres) |
| `setpoints/heading` | `std_msgs/Float32` | INPUT | Heading hold target (degrees) |

### Pinger Topic

| Topic | Type | Description |
|-------|------|-------------|
| `/pinger/direction` | `PingerDirection` | Simulated acoustic direction + TDOA |

### Mission Topics

| Topic | Type | Description |
|-------|------|-------------|
| `/robosub/mission_state` | `MissionState` | Overall mission status |
| `/robosub/score` | `Score` | Live competition score |
| `/robosub/tasks/*/status` | `TaskStatus` | Per-task status |

### Services

| Service | Type | Description |
|---------|------|-------------|
| `/robosub/set_mission` | `SetMission` | Load mission from YAML |
| `/robosub/spawn_task` | `SpawnTask` | Spawn individual task |
| `/robosub/randomize` | `std_srvs/Trigger` | Trigger domain randomization |

### Actions

| Action | Type | Description |
|--------|------|-------------|
| `/robosub/run_mission` | `RunMission` | Execute full mission with feedback |

---

## Adding a Custom AUV

The simulator supports plug-and-play AUVs. A new vehicle requires only 4 files:

```
my_auv/
├── package.xml
├── CMakeLists.txt
├── urdf/my_auv.urdf.xacro    # Robot model
└── config/
    ├── vehicle_config.yaml    # Physics, spawn pose, topics
    ├── thrusters.yaml         # Thruster layout + TAM
    └── sensors.yaml           # Sensor configuration
```

### Steps:

1. **Copy the example package:**
   ```bash
   cp -r ros2_ws/src/vehicles/example_custom_auv ros2_ws/src/vehicles/my_auv
   # Update package name in package.xml and CMakeLists.txt
   ```

2. **Define your URDF model** in `urdf/my_auv.urdf.xacro`

3. **Configure thrusters** in `config/thrusters.yaml`:
   - List thruster positions and orientations in body frame
   - Provide the Thrust Allocation Matrix (TAM)
   - The framework auto-computes the pseudo-inverse

4. **Configure sensors** in `config/sensors.yaml`:
   - Enable/disable each sensor
   - Set update rates and noise parameters

5. **Set vehicle properties** in `config/vehicle_config.yaml`:
   - Mass, volume, drag coefficients
   - Spawn position

6. **Build and launch:**
   ```bash
   colcon build --packages-select my_auv
   ros2 launch robosub_simulator start_simulation.launch.py vehicle:=my_auv
   ```

No changes to the core framework are needed.

---

## Adding a Custom Task

Each task is a C++ class deriving from `TaskBase`:

```cpp
class MyTask : public robosub_tasks::TaskBase {
public:
  MyTask(rclcpp::Node::SharedPtr node, uint8_t task_id);
  void configure(/* your params */);

protected:
  void onActivate()   override;  // Called once when task starts
  void onUpdate()     override;  // Called at update_rate_hz
  void onDeactivate() override;  // Called on completion/failure
  void onReset()      override;  // Called to restore state
};
```

Register in `MissionManager::createTask()` and add a YAML entry in your mission config.

---

## Task Scoring Summary

| Task | Max Points | Criteria |
|------|-----------|---------|
| **Gate** | 100 | Cross gate (+40), time bonus (+30), depth maintained (+10), -20 per collision |
| **Slalom** | 120 | +15 per pole correct, depth bonus (+10), -10 wrong side, -15 collision |
| **Pinger** | 100 | Signal (+20), coarse loc (+30), fine loc (+30), hold position (+20) |
| **Waypoint** | variable | +20 per WP, +5 precision, +20 all done, +15 time bonus |
| **Octagon** | 100 | Enter region (+20), surface inside (+40), centre precision (+20), fast approach (+20) |

---

## Autonomy Interface

The simulator is designed as a drop-in testing environment. Connect any navigation stack:

```python
# Python autonomy example
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Imu
from std_msgs.msg import Float32

class MyAutonomyNode(Node):
    def __init__(self):
        super().__init__('my_autonomy')

        # Subscribe to sensors
        self.create_subscription(Imu, '/bluerov2/imu/data', self.imu_cb, 10)
        self.create_subscription(Float32, '/bluerov2/depth', self.depth_cb, 10)

        # Publish velocity commands
        self.cmd_pub = self.create_publisher(Twist, '/bluerov2/cmd_vel_raw', 10)

        # Set depth and heading targets
        self.depth_pub   = self.create_publisher(Float32, '/bluerov2/setpoints/depth', 10)
        self.heading_pub = self.create_publisher(Float32, '/bluerov2/setpoints/heading', 10)
```

---

## Architecture Overview

```
┌─────────────────────────────────────────────────────────────────┐
│                    RoboSub Simulator                             │
│                                                                  │
│  ┌──────────────┐    ┌────────────────┐    ┌──────────────────┐ │
│  │  Stonefish   │    │  MissionManager│    │  ScoringSystem   │ │
│  │  Physics     │◄──►│  (YAML-driven) │───►│  /robosub/score  │ │
│  │  Simulator   │    │                │    └──────────────────┘ │
│  └──────┬───────┘    │  ┌──────────┐  │                         │
│         │            │  │ GateTask │  │                         │
│  ┌──────▼───────┐    │  │SlalomTask│  │                         │
│  │  BlueROV2    │    │  │PingerTask│  │                         │
│  │  Vehicle     │    │  │OctagonT. │  │                         │
│  │              │    │  │WaypointT.│  │                         │
│  │  /imu/data   │    │  └──────────┘  │                         │
│  │  /depth      │    └────────────────┘                         │
│  │  /camera/*   │                                               │
│  │  /odom       │    ┌──────────────────────────────────────┐   │
│  └──────┬───────┘    │         Control Stack                │   │
│         │            │  DepthHeadingController (50Hz PID)   │   │
│  ┌──────▼───────┐    │  ThrusterManager (TAM pseudo-inverse)│   │
│  │  cmd_vel     │◄───┤  /bluerov2/cmd_vel                   │   │
│  │  thruster    │    └──────────────────────────────────────┘   │
│  │  commands    │                                               │
│  └──────────────┘    ┌──────────────┐  ┌────────────────────┐  │
│                      │   Teleop     │  │  DatasetRecorder   │  │
│                      │  keyboard /  │  │  DomainRandomizer  │  │
│                      │  joystick    │  │  /camera/image_raw │  │
│                      └──────────────┘  └────────────────────┘  │
└─────────────────────────────────────────────────────────────────┘
```

---

## System Requirements

| Component | Minimum | Recommended |
|-----------|---------|-------------|
| OS | Ubuntu 22.04 | Ubuntu 22.04 |
| CPU | 4 cores @ 2.5GHz | 8+ cores |
| RAM | 8 GB | 16+ GB |
| GPU | OpenGL 3.3 compatible | NVIDIA GTX 1060+ |
| Storage | 10 GB | 50+ GB (for datasets) |

---

## License

MIT License — See [LICENSE](LICENSE)

---

## Contributing

1. Fork the repository
2. Create a feature branch
3. Test with `colcon test`
4. Submit a pull request

Bug reports and feature requests: open a GitHub issue.
