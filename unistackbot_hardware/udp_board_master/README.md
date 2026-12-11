# unistackbot_udp_board —— Lumos UDP 电控板接入（mos_hal 融入 bus 第四总线）

**状态（2026-11-04, arm_lift 批收口）**：帧契约 V1（存量 golden）+ **V2 槽位换算族**（protocol 包）+ **UdpMaster V2 已上运行链**（模式握手/最终门控/锁存/新鲜度, 评审 §12 批）+ FakeBoard V2 板行为 + HAL 冻结 SHA 独立对拍，六段测试全绿（`test/run_udp_board_test.sh`）；E2E = `sdk_machine.launch.py robot:=mos_p20 backend:=udp_board fake_board:=true`。bus4 模式字与升降 RX 待现场锚点（word=0x00 → 该总线永不开放运动）。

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
