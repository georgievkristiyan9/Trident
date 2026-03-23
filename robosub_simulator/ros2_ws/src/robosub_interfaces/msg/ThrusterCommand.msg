# ThrusterCommand.msg
# Direct thruster force commands sent to vehicle

std_msgs/Header header

# Force values in Newtons for each thruster
# Order must match vehicle thrusters.yaml definition
float32[] forces

# Names for validation/debugging
string[] thruster_names

# True = commands are valid and should be applied
bool valid
