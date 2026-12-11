# 每条请求消息内只出现一次 (嵌于 Command); 应答携带同 request_id
# 生成自 docs/architecture/interfaces/robot_control_ros_api_v1.md (D0-2 字段沿用)
uint16 schema_major
uint16 schema_minor
uint8[16] backend_epoch
uint8[16] session_id
uint8[16] request_id
uint64 source_sequence
uint64 mode_epoch
string config_digest            # 64 字符小写 hex; 与 C++ Digest 唯一转换点=宿主
int64 generated_ns
string clock_domain             # 非请求消息留空
uint64 valid_for_ns
