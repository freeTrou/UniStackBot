# 机台与数据工具

加载工作区后可用 `ros2 run unistackbot_tool` 运行下表前五项。模型分析工具直接从仓库根目录运行。

| 工具及示例参数 | 用途 |
|---|---|
| `rt_machine_check.py --preflight --cpus 0,1,2` | 免 root 检查目标机。用 `--bench` 搭配 `--mcap` 或 `--plugin` 检查耗时与预算 |
| `inspect_flight_mcap.py capture.mcap --assert-monotonic` | 检核 RT 抓窗、触发类型和时序 |
| `record_verify.sh trial --duration 30` | v1.3 按活跃状态和接口类型发现控制器并录制 command/state，可重复指定 `--controller piper_controller`（兼容 `--host`），宿主清单写入 metadata.yaml |
| `check_effort_flips.py verify.mcap` | 根据力矩翻转及速度与位移失配排查仿真振颤 |
| `convert_points_v0_v1.py input.csv output.json` | 将旧点位 JSON 或 CSV 转换为 v1 数据 |
| `python3 unistackbot_tool/scripts/robot_dissect.py robot.urdf` | 分析展开后的 URDF 关节树与链 |

录包开始时读取控制器管理器中的 active 实例，按 UnifiedController 类型或配对的 Command 与 ControlState 话题识别。名称不要求固定后缀。录制途中要热切时请显式列出参与交接的全部控制器，列表保存在外层 metadata.yaml 的 hosts 字段。

```bash
ros2 run unistackbot_tool record_verify.sh handover --duration 30 \
  --controller left_arm_controller --controller right_arm_controller --controller dual_arm_controller
```

ROS bag 记录话题，RT 黑匣子记录宿主周期。两种 MCAP 的内容和检核工具不同。详见[后端指南](../docs/guides/sim2real_backend_guide.md)。
