# RobotStatus.msg - 机器人核心状态消息

std_msgs/Header header

bool is_emergency_stopped            # 是否处于急停状态
bool is_planning_completed           # 规划是否完成（规划模式下有效）
PlanStatus plan_status               # 参考结果与真机到位观测分开
CollisionStatus collision_status     # 碰撞保护状态

uint8 soft_stop_state                # 0=inactive 1=stopping 2=stopped 3=fault
bool real_fk_valid                   # 真机 FK 是否有效
uint8 control_mode                   # 当前控制模式（0=Idle 1=JointServo 2=CartesianServo 3=JointPlan 4=CartesianPlan）

# 电机状态
MotorStatus motor_status

# HAL 六维力原始状态
WrenchStatus wrench_status

# 机身高度
float64 body_height                  # 机身高度（单位：米）

# 相机位姿（desired）
geometry_msgs/Pose left_camera_pose
geometry_msgs/Pose right_camera_pose
geometry_msgs/Pose head_camera_pose

# 相机位姿（real，仅在 real_fk_valid=true 时有效）
geometry_msgs/Pose real_left_camera_pose
geometry_msgs/Pose real_right_camera_pose
geometry_msgs/Pose real_head_camera_pose
