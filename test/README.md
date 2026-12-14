# 验收与性能工具

先按[构建指南](../README.md)安装工作区，加载 install/setup.bash，使用系统 Python 和已安装的 MuJoCo 后端。退出同域控制实例。以下命令从仓库根目录执行，也可从任意目录用脚本绝对路径调用。

```bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=87
bash test/run_all.sh --list
bash test/run_all.sh --only host --skip switch
bash test/e2e/smoke_sim_control.sh
bash test/run_all.sh
```

过滤器匹配文件名子串，也接受带引号的 shell 通配符。无匹配或参数错误返回 2。按下表顺序串行运行，失败后继续，最终有失败返回 1。每次在 `$TMPDIR`（默认 /tmp）创建独立目录，保存 summary 和每项日志。启动进程的独立日志路径见各项输出。测试会发命令、模拟故障并切换控制器，请使用独立 ROS 域，勿连接真实设备。

| [e2e](e2e/) 脚本 | 验证内容 |
|---|---|
| smoke_sim_control.sh | Piper 暂停、注入、夹爪联动、复位及轨迹跟踪 |
| verify_host_sim2real.sh | mock 与 MuJoCo 跟踪，反馈失鲜和恢复 |
| verify_host_morphology_switch.sh | StationLite 双臂分开与合一热切 |
| verify_unified_access.sh | 外部闭环、断流和内外宿主切换 |
| verify_real_estop_loopback.sh | 本机 UDP 帧中的使能位、锁位、拒绝新命令与恢复 |
| verify_flight_recorder.sh | 自动和手动抓窗、MCAP 回读 |
| verify_r1_pro_multimorphology.sh | 24 轴混合通道、热切、MuJoCo 跟踪和 Gazebo 展开 |
| verify_supervisor.sh | HOST、DEVICE、BUS 告警及待命宿主 |
| verify_inline_rt.sh | 同拍步进、超时保护和恢复 |
| verify_arm7_mujoco.sh | 七轴接口归属及实测到位 |

测试使用 UnifiedController 的实例名作为 ROS 前缀。Piper 内部和外部控制器分别为 piper_controller 和 piper_external_controller，环回夹具使用 arm_controller。脚本文件名保持不变。另见[连续弧度流实测方法](../unistackbot_demo/README.md)。

[e2e/lib](e2e/lib/) 提供进程管理与 Python 断言。[UDP 夹具](fixtures/real_udp_loopback/) 使用 g++ 在临时目录编译本机模拟板，供急停与健康测试复用。

[bench](bench/) 下的 cpu_load.py 用于制造负载，rt_tune_boot.sh 会修改主机设置。先阅读 [Linux RT 指南](../docs/guides/linux_rt_guide.md)，对照[历史基准](results/)选择核。全量验收不会自动执行这些调优操作。
