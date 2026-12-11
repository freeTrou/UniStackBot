uint64 sequence
uint8 error_code              # 原值 0..5 (PlanError)
uint8 plan_cmd_reject_code    # 原值 0..3
bool finished
bool reference_finished
bool target_reached
bool feedback_valid
float64 feedback_age_s
float64 joint_error_rad
float64 position_error_m
float64 rotation_error_rad
