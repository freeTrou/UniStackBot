# unistackbot_bringup

整机统一从 [robot.launch.py](launch/robot.launch.py) 启动。先构建并加载工作区，参见[环境与快速开始](../README.md)。

## 运行与切换

一次运行一个实例，切换后端前退出上一实例。

```bash
ros2 launch unistackbot_bringup robot.launch.py robot:=piper backend:=mock use_rviz:=false
ros2 launch unistackbot_bringup robot.launch.py robot:=arm7_test backend:=mujoco
ros2 launch unistackbot_bringup robot.launch.py robot:=stationlite mode:=split use_supervisor:=true
ros2 launch unistackbot_bringup robot.launch.py robot:=r1_pro mode:=single algorithm_mode:=external
```

默认不启动 RViz。需要可视化时指定 `use_rviz:=true`。在另一终端用 `ros2 run unistackbot_demo demo_host_client.py piper_controller state` 读取 Piper 内置宿主状态。

## 配置

控制器统一注册为 `unistackbot_controller/UnifiedController`。实例名决定 `/<controller>/command` 与 `/<controller>/state` 前缀。用 `ros2 control list_controllers` 核对实际激活项。

[config/robots](config/robots) 按机型分目录。每个目录由三类文件组成。

| 文件 | 职责 |
|---|---|
| `robot.yaml` | 机型、模型、默认后端、控制频率、活跃和待命宿主 |
| `controllers.yaml` | controller manager 注册、宿主命令与观测绑定 |
| `*_algorithm.yaml` | 算法私有配置，如关节限位与轨迹参数 |

仓外产品可传入 `config:=/path/to/robot.yaml`。启动前由 [robot_config.py](unistackbot_bringup/robot_config.py) 合并并校验配置。命令行优先于清单，清单优先于控制器文件。使用 `backend:=real` 时须提供适配 RobotSystem 的机型描述。详见[接口与配置手册](../docs/architecture/interfaces/external_ros_api.md)和[后端验证指南](../docs/guides/sim2real_backend_guide.md)。

`use_supervisor:=true` 启用整机监控，从 `/supervisor/alerts` 读取结果。产品装配校验仍可使用 `scripts/deploy_assemble.py` 和共享的 `recipe_assembly.py`。

在仓库根目录执行 `bash test/e2e/smoke_sim_control.sh`，检查 mock 控制、暂停与复位、夹爪联动、拒绝非法输入及宿主轨迹跟踪。
