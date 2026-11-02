# HAL 六维力原始状态
# 每个数组下标与 HAL 协议保持一致：
# [0] bus1：P20/P21 当前配置为左臂总线
# [1] bus2：P20/P21 当前配置为右臂总线
# [2] bus3：P20/P21 当前配置为头部总线
# [3] bus_chassis：底盘/升降总线

float32[] fx
float32[] fy
float32[] fz
float32[] mx
float32[] my
float32[] mz
