# RoboSub 2026 Simulation Environment

A competition-ready underwater robot simulator built on **ROS 2 Humble** +
**Gazebo Garden**, packaged as a single Docker container with full NVIDIA GPU
support for WSL2 on Windows.

Default vehicle: **BlueROV2** (6-thruster) as a placeholder until your custom
AUV is ready.

---

## Prerequisites

| Requirement | Minimum | Recommended |
|-------------|---------|-------------|
| **OS** | Windows 10 21H2 | Windows 11 |
| **NVIDIA Driver (Windows)** | 530.x | 550.x+ |
| **Docker** | Docker Engine in WSL2 | Docker Engine in WSL2 |
| **NVIDIA Container Toolkit** | 1.14 | latest |
| **WSL2** | Ubuntu 22.04 | Ubuntu 22.04 |
| **RAM** | 16 GB | 32 GB |
| **GPU** | Any NVIDIA (GTX 1060+) | RTX 3060+ |

See [`scripts/wsl2_gpu_setup.md`](scripts/wsl2_gpu_setup.md) for full step-by-step setup instructions.

---

## Quick Start — 3 Commands

```bash
# 1. Clone the repository
git clone https://github.com/your-team/robosub2026_sim.git
cd robosub2026_sim

# 2. Build the Docker image (~20-40 min first time, faster on rebuild)
./scripts/build.sh

# 3. Launch the simulation
./scripts/run.sh
```

Gazebo Garden will open showing the competition pool. The BlueROV2 will spawn
near the start zone.

---

## Available Launch Modes

```bash
# Full simulation (Gazebo + BlueROV2 + MAVROS + ros-gz bridge)
./scripts/run.sh

# No GUI — headless Gazebo (faster, less GPU load)
./scripts/run.sh --headless

# Pool world only — no vehicle spawned
./scripts/run.sh --pool-only

# Interactive shell inside the container (for debugging)
./scripts/run.sh --shell

# Stop all containers
./scripts/run.sh --stop

# Tail container logs
./scripts/run.sh --logs
```

Inside the container, you can also launch directly:
```bash
# Full simulation
ros2 launch robosub_sim sim.launch.py

# Pool world only
ros2 launch robosub_sim pool.launch.py

# Spawn BlueROV2 into running Gazebo
ros2 launch robosub_sim bluerov2.launch.py

# With a specific task active
ros2 launch robosub_sim sim.launch.py task:=gate
```

---

## How to Verify GPU Is Being Used

After `./scripts/run.sh --shell`:

```bash
# Check OpenGL renderer — must show NVIDIA, not llvmpipe
glxinfo | grep "OpenGL renderer"
# Expected: "OpenGL renderer string: NVIDIA GeForce RTX XXXX/PCIe/SSE2"

# Check GPU utilization (should show > 0% once Gazebo renders)
nvidia-smi

# Check Gazebo is producing frames
gz topic -e -t /stats
```

If `glxinfo` shows `llvmpipe`, see [Troubleshooting](#troubleshooting).

---

## Key ROS 2 Topics

All AUV topics are under the `/auv/` namespace to avoid conflicts when running
multiple vehicles.

| Topic | Type | Description |
|-------|------|-------------|
| `/auv/imu` | `sensor_msgs/Imu` | IMU (200 Hz) |
| `/auv/pressure` | `sensor_msgs/FluidPressure` | Depth/pressure |
| `/auv/camera/front/image_raw` | `sensor_msgs/Image` | Front camera 1280×720 |
| `/auv/camera/down/image_raw` | `sensor_msgs/Image` | Downward camera 640×480 |
| `/auv/dvl/velocity` | `geometry_msgs/TwistWithCovarianceStamped` | DVL |
| `/auv/sonar/range` | `sensor_msgs/Range` | Forward sonar |
| `/auv/odom` | `nav_msgs/Odometry` | Ground-truth odometry |
| `/auv/mavros/state` | `mavros_msgs/State` | ArduSub SITL connection status |
| `/auv/mavros/imu/data` | `sensor_msgs/Imu` | MAVROS IMU (fused) |
| `/auv/pinger/range_bearing` | `geometry_msgs/Vector3` | Acoustic pinger |

Inspect all active topics:
```bash
ros2 topic list | grep /auv/
```

---

## How to Swap to Your Custom AUV

1. **Place your URDF/xacro** at `src/robosub_sim/models/custom_auv/auv.urdf.xacro`
2. **Edit** `src/robosub_sim/config/vehicle_config.yaml`:
   ```yaml
   active_vehicle: custom_auv  # was: bluerov2
   ```
3. **Update physical parameters** in the same file:
   ```yaml
   custom_auv:
     physics:
       mass: 15.0       # your vehicle mass in kg
       volume: 0.0155   # your hull volume in m³
   ```
4. **Enable mechanisms** your AUV has:
   ```yaml
     mechanisms:
       torpedo_launcher: true
       robotic_arm: true
       marker_dropper: true
   ```
5. **Rebuild and launch:**
   ```bash
   ./scripts/build.sh
   ./scripts/run.sh
   ```

See [`src/robosub_sim/models/custom_auv/README.md`](src/robosub_sim/models/custom_auv/README.md)
for required joint/link names and mechanism plugin details.

---

## How to Add a Competition Task

Tasks are modular SDF files in `src/robosub_sim/worlds/tasks/`.

**Step 1:** Edit the world file to include the task:
```xml
<!-- In src/robosub_sim/worlds/robosub_pool.world — uncomment this block: -->
<include>
  <uri>model://task1_gate</uri>
  <name>task1_gate</name>
  <pose>-5.0 0 -1.5 0 0 0</pose>
</include>
```

**Step 2:** Or use the launch argument:
```bash
ros2 launch robosub_sim sim.launch.py task:=gate
```

**Step 3:** Add a task SDF at `src/robosub_sim/worlds/tasks/task1_gate.sdf`
(already stubbed — follow the TODO comments inside each file).

Available task stubs:

| File | Task |
|------|------|
| `task1_gate.sdf` | Collect Data — gate with shark/sawfish panels |
| `task2_slalom.sdf` | Navigate the Channel — PVC pipe slalom |
| `task3_bin.sdf` | Drop a BRUVS — bin with drop zones |
| `task4_torpedoes.sdf` | Tagging — torpedo board with openings |
| `task5_octagon.sdf` | Ocean Cleanup — surface octagon + baskets |
| `task6_return_gate.sdf` | Return Home — same gate model reused |
| `path_marker.sdf` | Orange path markers on pool floor |
| `pinger.sdf` | Acoustic pinger |

---

## Project Structure

```
robosub2026_sim/
├── docker/
│   ├── Dockerfile          ← Multi-stage build (CUDA → ROS2 → deps → workspace)
│   └── entrypoint.sh       ← Container startup script
├── docker-compose.yml      ← sim + ardupilot_sitl services
├── src/
│   └── robosub_sim/        ← Main ROS 2 package
│       ├── launch/
│       │   ├── sim.launch.py       ← Master launch (full stack)
│       │   ├── pool.launch.py      ← World only
│       │   └── bluerov2.launch.py  ← Vehicle only
│       ├── worlds/
│       │   ├── robosub_pool.world  ← Competition pool (60ft × 30ft × 16ft)
│       │   └── tasks/              ← Task SDF stubs (uncomment to activate)
│       ├── models/
│       │   ├── bluerov2/           ← BlueROV2 URDF/xacro + sensors
│       │   └── custom_auv/         ← Drop your AUV here
│       ├── config/
│       │   ├── vehicle_config.yaml ← Switch bluerov2 / custom_auv
│       │   └── sim_params.yaml     ← Water, current, sensor parameters
│       └── scripts/
│           └── spawn_vehicle.py    ← ROS 2 node: spawns AUV into Gazebo
├── scripts/
│   ├── build.sh            ← Docker build helper
│   ├── run.sh              ← Launch everything (sets all GPU/display flags)
│   └── wsl2_gpu_setup.md   ← Step-by-step WSL2 + GPU setup guide
└── README.md
```

---

## Configuration Reference

### `config/vehicle_config.yaml`
Controls which AUV is spawned and its physical properties.
```yaml
active_vehicle: bluerov2   # ← change to custom_auv to use your vehicle
```

### `config/sim_params.yaml`
Controls world physics and sensor parameters.
```yaml
water:
  density: 1000.0    # kg/m³ (fresh water)
current:
  mean_velocity:
    x: 0.1           # m/s — set to 0.0 to disable current
    y: 0.0
    z: 0.0
```

---

## Troubleshooting

### "Gazebo shows black screen"
1. Check DISPLAY: `echo $DISPLAY` — should be `:0`
2. Check X server: `xdpyinfo -display :0` — should list display info
3. Try forcing software rendering temporarily: `export LIBGL_ALWAYS_SOFTWARE=1`
4. If WSLg: `wsl --update && wsl --shutdown`
5. If VcXsrv: restart with "Disable access control" checked and `-wgl` flag

### "nvidia-smi not found in container"
```bash
# Check Docker default runtime
docker info | grep -i "default runtime"
# Should show: Default Runtime: nvidia

# Reconfigure if wrong:
sudo nvidia-ctk runtime configure --runtime=docker
sudo service docker restart
```

### "glxinfo shows llvmpipe (software rendering)"
```bash
# Inside container:
export LIBGL_ALWAYS_INDIRECT=0   # must be 0, not 1
ls /dev/dri                       # must show card0 and renderD128
# Restart container with --device /dev/dri flag (see run.sh)
```

### "MAVLink timeout" / MAVROS not connecting
```bash
# Check if SITL container is running
docker-compose ps ardupilot_sitl

# Check SITL logs
docker-compose logs ardupilot_sitl

# Manually test TCP connection from sim container:
docker exec -it robosub_sim nc -zv ardupilot_sitl 5760

# Check MAVROS logs:
docker exec -it robosub_sim bash -c "ros2 topic echo /auv/mavros/state"
```

### Build fails: "apt-get: Unable to fetch packages"
```bash
# Try with fresh package lists:
./scripts/build.sh --no-cache

# Check DNS in WSL2:
cat /etc/resolv.conf  # nameserver should be reachable
```

---

## Links

| Resource | URL |
|----------|-----|
| RoboSub 2026 Handbook | https://robonation.org/programs/robosub/ |
| BlueROV2 Documentation | https://bluerobotics.com/learn/bluerov2-assembly/ |
| ArduSub Documentation | https://www.ardusub.com/ |
| MAVROS Documentation | https://github.com/mavlink/mavros |
| dave (underwater sim) | https://github.com/Field-Robotics-Lab/dave |
| ardupilot_gazebo | https://github.com/ArduPilot/ardupilot_gazebo |
| Gazebo Garden | https://gazebosim.org/docs/garden |
| NVIDIA Container Toolkit | https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/install-guide.html |
| WSL2 CUDA Support | https://docs.nvidia.com/cuda/wsl-user-guide/index.html |

---

## License

Apache 2.0 — see LICENSE file.

## Contributing

Open a pull request.  For major changes, open an issue first to discuss.
