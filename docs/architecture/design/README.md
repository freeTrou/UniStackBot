# 当前架构

- [总体架构基线](robot_control_architecture_baseline_v1.0.md)：v2：CM/RM唯一管理、原内核单步、薄SDK及硬件职责。
- [多自由度躯干](torso_multidof_design.md)：torso资源、三自由度折叠腰及独立/联合算法。
- [P2-A 通用多形态宿主与 Sim2Real 同构设计](p2a_universal_host_sim2real_design.md)：运行期可配置容量（ABI v3 Arena+Span）、多通道命令、通用传感器观测与 Sim2Real 双后端同构。
- [P4 统一对外入口与内外对等算法接入设计](p4_unified_entrypoint_and_algorithm_access_design.md)：唯一入口 `robot.launch.py`、ABI v4 `kDirectReference`、`external_algorithm_adapter` 与标准 Python 客户端。

字段规范见[interfaces](../interfaces/README.md)，实施安排见[plans](../plans/README.md)。旧架构讨论已移入history，不与本目录并列作为现行方案。
