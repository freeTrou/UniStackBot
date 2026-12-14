# UniStackBot 开发文档

第一次接触框架请从[外部开发者上手手册](guides/getting_started.md)开始。通用框架有 20 个包，另有可选产品包 mos_compat。统一启动入口为 robot.launch.py。

| 我要做什么 | 阅读顺序 |
|---|---|
| 发送指令、查询状态 | [对外 ROS API 与配置规范](architecture/interfaces/external_ros_api.md) |
| 接入机型 | [模型导入](guides/robot_import_sop.md) → [UnifiedController 配置](guides/controller_config_guide.md) → [切换后端](guides/sim2real_backend_guide.md) |
| 开发算法 | [ABI v5 插件](guides/writing_control_algorithm_plugin.md) · [IK 验证](guides/ik_validation_playbook.md) · [C++ 规范](guides/cpp_style_guide.md) |
| 部署验证 | [Linux RT](guides/linux_rt_guide.md) · [总线设计](bus/) · [测试索引](../test/README.md) |
| 理解框架 | [架构导航](architecture/README.md) · [任务单索引](architecture/plans/README.md) |
