# unistackbot_udp_board —— Lumos UDP 电控板接入（mos_hal 融入 bus 第四总线）

## UDP 库存与逻辑映射

`UdpMaster::registerToMasterFactory()` 同时注册 `udp` 主站和 `configureUdpBoard` 装配器。后者使用 yaml-cpp 读取可选的 `board_layout_file`，校验物理槽位，解析 `board_ctrl_words` 与 `board_feedback_timeout_s`。库存的 `joints` 序列按物理顺序声明 `name`、`kind`、`bus`、`motor`，可附带方向、接收符号和 PCL 增益。逻辑关节可以只声明库存子集，显式填写的 `slot_*` 参数必须与库存一致。未指定库存时由关节参数直接装配。隐藏槽仍参与物理帧，按禁动策略处理。

运行 `bash test/run_test_udp_v2.sh` 检查帧契约、换算、主站门控及并发。跨包闭环见[本机 UDP 环回](../../docs/guides/sim2real_backend_guide.md#用本机-udp-环回检查-real-后端)。

## 帧契约（golden 单一事实源）

| 帧 | 方向 | 尺寸 | 布局 |
|---|---|---|---|
| Control | 主机→板 | **278B** | ts(1)+id(1,0x02)+bus[3]×65(臂/头)+bus_chassis(81) |
| Response | 板→主机 | **474B** | ts(1)+id(1,**运行回包=0x02**, capture 实录)+bus[3]×96(臂/头)+bus_chassis(184) |

- **golden = `debug/example_run_frames.md` 字节实录**（mos_hal2.0 @ `origin/feature/single-motor-control`），protocol.h 有漂移在案（ODE 警告），冲突以实录为准；其底盘解码表与同提交源码冲突——**不能直接作公式真值, 成因未确定**（V2 换算以源码 67a0a0c 为准并经独立对拍）；
- `_MotorCmd` 8B 小端位域：enable(1)+kd_ki(10)+kp(11)+tar_tor(12)+tar_vel(15)+tar_pos(15)；
- 位域布局前提：小端 + gcc 位域分配（与板固件/原 HAL 同编译器族），`static_assert` 锁全族尺寸 + 黄金测试双重保险（含 fake_motor.py 的 python 位解释交叉视角对拍）；
- **raw 计数不定标**：tar_vel raw ≈ rad/s×1000（实录），逐关节 direction/增益住 HAL 标定 yaml → 装配层。

## FakeBoard（虚拟电机板，零硬件）

对等移植 `debug/fake_motor.py`，两处增强：① 臂/头电机命令回声（tar→cur，让臂链路端到端可测）；② 纯函数核心（`process`）与 UDP 壳分离。底盘假数据 = 实录 golden 规则（电机 i：vel=1000+i，pos=5000+i×100，tor=i，status=3，error=0）。

## 测试（g++ 直编，零 ROS）

```bash
bash test/run_udp_board_test.sh
# board_protocol: 28 pass, 0 fail   (尺寸族/位域往返/实录锚 540·1122/python 交叉视角/假数据/门禁)
# udp_board RTT: 2000/2000 frames ok, p50=110us p99=126us max=406us  (本机回环; 对照总线 200Hz=5ms 周期)
```

## 后续批次

UdpBoardMaster（MasterBase 第四实现：UDP 总线主站/板状态机 board_safety/RTT 遥测）——挂 Phase 3 前置，真板接入等电控组 UDP_DLY_TIME 回答（ODE 外部依赖三问）。
