uint16 schema_major
uint16 schema_minor
uint8[16] backend_epoch
uint8 controller_state         # 0 Ready..4 Fault (与 AlgorithmState 对位)
bool configured_ok
bool anchored
uint64 mode_epoch
uint64 policy_revision
string config_digest
uint64 reference_sequence
uint64 observation_snapshot_id
uint8 stop_phase
uint8 stop_phase_state         # 0 NotStarted/1 Active/2 Complete/3 Timeout/4 Failed
string[] observation_names
bool[] observation_valid
uint64[] observation_stamps_ns
float64[] joint_positions      # 观测绑定序; 与 valid 数组对位
float64[] joint_velocities
float64[] joint_efforts
uint8 module_telemetry_mask
bool protection_latched        # 本批宿主位: 内部失效停/保护锁存 (恢复唯一入口=recover)
string protection_reason
float64[] observation_values
