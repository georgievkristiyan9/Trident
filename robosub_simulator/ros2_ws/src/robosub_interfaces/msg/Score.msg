# Score.msg
# Central scoring message for the full mission

std_msgs/Header header

int32 total_score           # Cumulative competition score
int32 max_possible_score    # Maximum achievable score
float32 completion_percent  # Percentage of mission complete

float32 mission_elapsed_time_sec
float32 mission_time_limit_sec

int32 collision_count       # Total collisions detected
int32 collision_penalty     # Points deducted for collisions

# Per-task breakdown
string[] completed_tasks
string[] failed_tasks
string[] pending_tasks

int32[] task_scores
string[] task_names

bool mission_complete
bool mission_failed
string failure_reason
