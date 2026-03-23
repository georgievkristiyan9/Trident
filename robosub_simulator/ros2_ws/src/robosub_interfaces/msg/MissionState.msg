# MissionState.msg
# Broadcasted by mission manager to describe overall mission

std_msgs/Header header

string mission_name

uint8 MISSION_IDLE      = 0
uint8 MISSION_RUNNING   = 1
uint8 MISSION_PAUSED    = 2
uint8 MISSION_COMPLETE  = 3
uint8 MISSION_FAILED    = 4
uint8 MISSION_ABORTED   = 5

uint8 mission_state

string current_task_name
uint8  current_task_index
uint8  total_tasks

float32 mission_time_sec

# Domain randomization state (for ML training)
bool randomization_enabled
uint32 episode_number
uint32 random_seed
