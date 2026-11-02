# MOS2 motor-inhibit LUT schema v1.
uint16 schema_version
uint64 revision
uint32 joint_count
uint32 error_code_count
string[] joint_names

# Flattened action[joint_index * error_code_count + fault_bit].
# Motor error_code is a bit mask. For simultaneous faults, every set bit 0..7
# is evaluated and the matching actions are OR-combined. Low byte 0xff is an
# offline/uninstalled sentinel and does not select any action.
# Each value is a target-joint mask; only bits 0..26 are valid.
uint32[] action
