# Custom AUV — How to Drop In Your Vehicle

This directory holds your team's custom competition AUV model.
Once you provide `auv.urdf.xacro`, set `active_vehicle: custom_auv` in
`config/vehicle_config.yaml` and the simulator will spawn your vehicle instead
of the BlueROV2 placeholder.

---

## What to Provide

Place the following file in this directory:

```
models/custom_auv/
├── auv.urdf.xacro          ← REQUIRED — your vehicle description
├── meshes/                  ← optional — .dae / .stl visual meshes
│   ├── body.dae
│   ├── thruster.dae
│   └── ...
└── config/
    └── ros2_control.yaml    ← optional — if using ros2_control
```

---

## Required Link and Joint Names

The simulation plugins look for specific link/joint names.
**You must use these exact names** in your URDF:

| Name | Type | Purpose |
|------|------|---------|
| `base_link` | link | Root link — all TF chains start here |
| `imu_link` | link | IMU sensor frame |
| `camera_front_link` | link | Forward-facing camera |
| `camera_down_link` | link | Downward-facing camera |
| `dvl_link` | link | DVL sensor frame |
| `pressure_link` | link | Depth/pressure sensor |
| `sonar_link` | link (optional) | Forward sonar |
| `thruster_N_joint` | joint | Thruster joints (N = 1, 2, … 8) |

If your thruster joints are named differently, update the ArduPilotPlugin
`<jointName>` entries in your xacro's `<gazebo>` block.

---

## Mechanism Joints (if enabled in vehicle_config.yaml)

### Torpedo Launcher (`mechanisms.torpedo_launcher: true`)
Add links/joints:
```xml
<joint name="torpedo_launcher_joint" type="fixed">
  <parent link="base_link"/>
  <child link="torpedo_launcher_link"/>
  <origin xyz="0.25 0 0" rpy="0 0 0"/>
</joint>
```
The `TorpedoPlugin` fires on a `/auv/torpedo/fire` service call.

### Robotic Arm (`mechanisms.robotic_arm: true`)
Add two revolute joints:
```xml
<joint name="arm_joint_1" type="revolute">
  <parent link="base_link"/>
  <child link="arm_link_1"/>
  <axis xyz="0 1 0"/>
  <limit lower="-1.57" upper="1.57" effort="10" velocity="1.0"/>
</joint>
<joint name="arm_joint_2" type="revolute">
  <parent link="arm_link_1"/>
  <child link="arm_link_2"/>
  <axis xyz="0 1 0"/>
  <limit lower="-1.57" upper="1.57" effort="10" velocity="1.0"/>
</joint>
```
Controlled via `ros2_control` `JointTrajectoryController` on topic
`/auv/arm/joint_trajectory`.

### Marker Dropper (`mechanisms.marker_dropper: true`)
Add a link below the vehicle:
```xml
<joint name="marker_dropper_joint" type="fixed">
  <parent link="base_link"/>
  <child link="marker_dropper_link"/>
  <origin xyz="0 0 -0.15" rpy="0 0 0"/>
</joint>
```
Drop on `/auv/marker/drop` service call.  Maximum 4 markers.

---

## Physics Parameters

Add these `<gazebo>` extensions to your `base_link` for realistic underwater physics:

```xml
<gazebo reference="base_link">
  <buoyancy>
    <!-- Set volume so (volume * 1000 * 9.81) > (mass * 9.81) for positive buoyancy -->
    <volume>0.016</volume>    <!-- m³ — adjust to your hull volume -->
    <fluid_density>1000</fluid_density>
  </buoyancy>
  <hydrodynamics>
    <!-- Added mass terms (negative, kg) -->
    <xDotU>-6.0</xDotU>
    <yDotV>-15.0</yDotV>
    <zDotW>-18.0</zDotW>
    <kDotP>-0.2</kDotP>
    <mDotQ>-0.2</mDotQ>
    <nDotR>-0.8</nDotR>
    <!-- Quadratic drag (negative, N·s²/m²) -->
    <xUabsU>-20.0</xUabsU>
    <yVabsV>-25.0</yVabsV>
    <zWabsW>-40.0</zWabsW>
    <kPabsP>-0.2</kPabsP>
    <mQabsQ>-0.2</mQabsQ>
    <nRabsR>-1.5</nRabsR>
  </hydrodynamics>
</gazebo>
```

Tune these values against your team's actual hydrodynamic test data.

---

## ArduPilot Plugin

Copy the `<plugin filename="libArduPilotPlugin.so" ...>` block from
`models/bluerov2/bluerov2.urdf.xacro` and add channels for each of your
thrusters.  Update `<jointName>` to match your joint names.

---

## Testing Your Model

```bash
# 1. Build the workspace
cd /workspace && colcon build --symlink-install

# 2. Spawn only your AUV in an empty world (no SITL needed)
ros2 launch robosub_sim bluerov2.launch.py \
    vehicle:=custom_auv \
    world:=empty

# 3. Check the TF tree
ros2 run tf2_tools view_frames

# 4. Verify topic names
ros2 topic list | grep /auv/
```
