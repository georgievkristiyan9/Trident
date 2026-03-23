# VehicleState.msg
# Full vehicle state for autonomy and scoring

std_msgs/Header header

geometry_msgs/Pose pose         # Position (NED frame) + orientation (quaternion)
geometry_msgs/Twist velocity    # Linear and angular velocities

# Depth below surface (positive = deeper)
float32 depth_m
float32 altitude_m              # Height above pool floor

# Euler angles (degrees)
float32 roll_deg
float32 pitch_deg
float32 yaw_deg

# Battery / health
float32 battery_percent
bool armed

# Collision
bool in_collision
string collision_object
