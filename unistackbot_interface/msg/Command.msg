# 唯一 identity 在此; SubmitCommand 请求只含本消息+服务自身字段
unistackbot_interface/ControlIdentity identity
uint8 cmd_type                # 0..12 与契约 CommandType 对位 (含 3 计划类 + 11 Cancel)
string[] joint_targets
float64[] values
unistackbot_interface/EndEffectorTarget[] ee_targets
unistackbot_interface/EndEffectorOffset[] ee_offsets
bool tcp_frame
float64[3] linear
float64[6] twist
float64 speed_rate
uint8 mode
float64 plan_duration_s
uint8[16] cancel_target       # cmd_type=11 时被取消计划的 request_id
unistackbot_interface/InterfaceReference[] direct_refs  # cmd_type=12
