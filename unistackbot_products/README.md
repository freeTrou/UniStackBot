# 产品域

[mos_compat](mos_compat/README.md) 是本仓唯一产品示范包。MOS 配方和控制配置位于 `config/`，启动与调试入口位于 `launch/` 和 `scripts/`，专属求解器位于 `plugins/`。MOS 模型由外部路径提供。

产品包单向依赖框架。只构建 20 个通用包时使用 `colcon build --packages-skip mos_compat`。
