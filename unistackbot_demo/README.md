# UnifiedController 客户端示例

| 程序 | 输入与用途 |
|---|---|
| demo_host_client.py | 位置参数为控制器名，适合单次发令、查询状态、停止与恢复 |
| demo_joint_stream.py | 从实测位置出发，发送一轮连续弧度参考并验证回位 |
| demo_external_algorithm.py | 根据状态误差闭环更新一个位置参考 |

在已加载工作区的两个终端中分别运行启动和客户端命令。仅在模拟环境试跑，切换模式前先结束上个启动实例。

```bash
ros2 launch unistackbot_bringup robot.launch.py robot:=piper backend:=mock
```
```bash
ros2 run unistackbot_demo demo_host_client.py piper_controller state
ros2 run unistackbot_demo demo_joint_stream.py --controller piper_controller --cmd-type joint_servo --hz 50 --duration 4.0 --amplitude 0.15
```

外部算法示例读取观测，计算参考并发送 direct_refs。保持三个 Python 文件在同一安装目录，外部算法复用 HostClient。

```bash
ros2 launch unistackbot_bringup robot.launch.py robot:=piper backend:=mock algorithm_mode:=external state_publish_rate_hz:=200
```
```bash
ros2 run unistackbot_demo demo_external_algorithm.py --controller piper_external_controller --resource joint1 --target 0.15
```

外部模式也可直接发送位置参考。请先等上一条命令结束，避免同时向同一个控制器发令。

```bash
ros2 run unistackbot_demo demo_joint_stream.py --controller piper_external_controller --cmd-type direct_ref --hz 100 --duration 4.0 --amplitude 0.12
```

## 关节流参数与结果

`--controller`（兼容 `--host`）默认 piper_controller。`--cmd-type joint_servo` 通过 joint_position_adapter 发送类型 0 的完整位置向量，由 Ruckig 平滑。`direct_ref` 通过 external_algorithm_adapter 发送类型 12 的位置参考，仍受限幅、单拍步长和断流保护约束。

默认 `--hz 50 --duration 6 --amplitude 0.15`。可以用 `--hz 200 --joints joint1,joint4` 仅让两轴运动。控制器的参数服务须可访问，客户端需要能读取 private_config_path 对应的本地 YAML。选择具有位置命令与 rad 位置观测的资源，米制夹爪和未选轴保持起始值。每轴优先向正方向往返，正向空间不足则向负方向，两侧均不足会拒绝启动。示例只检查单轴限位，不能判定碰撞。

程序等待 anchored 和有效反馈，从起点按半余弦升降。输出实测发令频率、最大跟踪偏差、最小行程比例和回位误差。跟踪偏差按发令时的最新反馈计算，包含状态采样延迟。每个运动轴实测行程需达到请求幅值的 80%，回位误差连续三帧小于 0.005 rad 才成功。请在静止的 mock 上运行。

详见[接口手册](../docs/architecture/interfaces/external_ros_api.md)和[闭环验收](../test/e2e/verify_unified_access.sh)。
