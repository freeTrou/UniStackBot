# Per-plan reference result and independent observation of real arrival.

# Error codes for plan execution
uint8 NONE=0
uint8 PLANNER_ERROR=1
uint8 CONTROL_ERROR=2
uint8 STOPPED=3
uint8 SUPERSEDED=4
uint8 SHUTDOWN=5

# Reject codes for plan cmd
uint8 REJECT_NONE=0
uint8 REJECT_CARTESIAN_WORKSPACE=1
uint8 REJECT_JOINT_LIMIT=2
uint8 REJECT_SOFT_STOP=3

uint64 sequence
uint8 plan_cmd_reject_code  # 最近一次规划调用的拒绝码（0=无拒绝 1=笛卡尔工作空间超限拒绝 2=关节限制拒绝 3=软急停拒绝）
bool finished
bool reference_finished
uint8 error_code
bool target_reached
bool feedback_valid
float64 feedback_age_s  # -1 when unavailable
float64 joint_error_rad  # maximum over both arms; NaN when unavailable/not applicable
float64 position_error_m
float64 rotation_error_rad
