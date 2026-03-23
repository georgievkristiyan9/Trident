# TaskStatus.msg
# Published by task nodes to report task state

std_msgs/Header header

string task_name          # Name of the task (e.g., "gate", "slalom")
uint8 task_id             # Numeric task ID

uint8 STATE_IDLE        = 0
uint8 STATE_ACTIVE      = 1
uint8 STATE_COMPLETED   = 2
uint8 STATE_FAILED      = 3
uint8 STATE_TIMEOUT     = 4

uint8 state             # Current task state

float64 completion_percent  # 0.0 - 100.0
float32 elapsed_time_sec    # Time since task activated
float32 time_remaining_sec  # If time limit set, time remaining

int32 points_earned         # Points earned so far
int32 points_possible       # Maximum possible points

string[] criteria_met       # List of scoring criteria completed
string status_message       # Human-readable status
