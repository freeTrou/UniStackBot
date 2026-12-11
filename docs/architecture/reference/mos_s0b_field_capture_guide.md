# MOS 实机四件套 · 现场只读采集说明

日期：2026-11-03。执行环境：**在机器人上执行**（不是开发机）。性质：只读采集——不启动 SDK、不发送版本查询或运动指令、不启停服务、不安装卸载、不切分支。普通权限不足就记录"权限不足"，不提权。
产出：把每步命令的**完整输出**（含报错）存档，回传后在 `mos_s0_probe_report.md` 增补"机器人侧"章节（开发机不代填）。

## 第 0 步 · 环境与定位

```bash
hostname; uname -m; grep PRETTY /etc/os-release; ls /opt/ros 2>/dev/null
echo "MOS_TYPE=$MOS_TYPE"                       # 从服务定义反查更可靠 (见第 2 步)
ls /opt/lumos 2>/dev/null || echo "无 /opt/lumos"
```

## 第 1 步 · 包清单（四件套之一）

```bash
dpkg-query -W -f='${Package}\t${Version}\n' 2>/dev/null | grep -Ei 'mos|lumos|teleop|hal|sdk' 
dpkg -l | grep -Ei 'mos|teleop' | head -40
```

要点：分辨 `mos_sdk` vs `mos_sdk2`、`mos_hal2` vs `mos_hal_2_0`（deb 名漂移冲突点）、`teleop_app2`、`arm_controller`、`chassis_controller`、`remote_hal`、`mos_log`、`gripper_controller`、`teleop_controller2`。每包的版本号=时间戳+git hash（如 `260914-2114-20eba4e`）——**尾段就是源码 SHA，直接回传对账**。

## 第 2 步 · 运行实例与实际加载库（四件套之二）

先看谁在跑（**只读**，不启动任何新进程）：

```bash
ps aux | grep -Ei 'mos|teleop|sdk|ros' | grep -v grep
systemctl list-units --type=service --state=running 2>/dev/null | grep -Ei 'mos|teleop|robot'
ls /etc/systemd/system/ 2>/dev/null | grep -Ei 'mos|teleop|robot'
```

对**已在跑**的控制进程（拿 PID 替换 `<pid>`）：

```bash
tr '\0' ' ' < /proc/<pid>/cmdline; echo                          # 启动命令行(含配置路径/MOS_TYPE)
tr '\0' '\n' < /proc/<pid>/environ | grep -E 'MOS_TYPE|LD_LIBRARY|ROS_DOMAIN|MOSLOG'   # 只取相关键,不导全环境
grep -E 'lumos|mos_|arm_controller|chassis|teleop' /proc/<pid>/maps | awk '{print $6}' | sort -u
```

要点：实际加载的 `.so` 路径（`/opt/lumos/lib/...` vs 别处）+ 进程形态判定**跑的是 SDK 线还是 teleop_app 线**（可执行名 mos_p20_wbc/mos_sdk_ros_interface/…）。若两线都跑，分别记录入口与用途。

## 第 3 步 · 实际加载的配置（四件套之三）

从第 2 步 cmdline/environ 里的配置路径取真源（下为常见位，**以实际路径为准**）：

```bash
ls -la /opt/lumos/config/ 2>/dev/null
for f in /opt/lumos/config/mos_hal/*.yaml /opt/lumos/config/mos_hal*/*.yaml \
         /opt/lumos/config/arm_controller/*.yaml /opt/lumos/config/chassis_controller/*.yaml \
         /opt/lumos/config/teleop_app/*.yaml /opt/lumos/config/mos_sdk/*.yaml \
         /opt/lumos/config/gripper_controller/*.yaml; do
  [ -f "$f" ] && { echo "===== $f"; cat "$f"; }
done
sha256sum /opt/lumos/config/mos_hal*/*.yaml 2>/dev/null
```

要点：**HAL yaml 的四条 bus `joint_name[]`（关节→槽位绑定真源）+ `direction[]` 符号表**优先级最高；其次 SDK/teleop 的 MOS_TYPE 对应 yaml（频率/模式/waypoint）；gripper 的 close_table。

## 第 4 步 · URDF 与版本记录（四件套之四）

```bash
find /opt/lumos -name '*.urdf' -o -name '*calibrated*' 2>/dev/null | head -20
sha256sum $(find /opt/lumos -name '*.urdf' 2>/dev/null) 2>/dev/null
grep -rn 'calibrated' /opt/lumos/config/arm_controller/ 2>/dev/null | head -5
find /opt/lumos -iname '*version*' -o -iname '*firmware*' -o -iname '*.bin' 2>/dev/null | head -10
journalctl -u <上一步找到的服务名> --since '-7 days' --no-pager 2>/dev/null | grep -iE 'version|固件|firmware' | head -20
```

要点：`<ID>_calibrated.urdf` 是否存在（加载通道优先于 `<ID>.urdf`，mos_sdk.cpp:1157-1159）；任何固件/板版本字样的既有记录（**不向板发查询**）。

## 第 5 步 ·（可选，如操作者可判断）客户端与 VR

```bash
ls /opt/lumos/examples/ 2>/dev/null        # mos_sdk 示例(源码形态)装没装 → SDK 线使用痕迹
ss -tlnp 2>/dev/null | grep -E '38765|48889|4430'    # remote_hal VR 三端口监听 = VR 在用痕迹
```

## 回传清单（对照勾选）

- [ ] 第 0 步环境输出（含 MOS_TYPE）
- [ ] 包清单全量（含版本 SHA 尾段）
- [ ] 运行进程清单 + 每控制进程的 cmdline/environ 摘录/加载库列表
- [ ] 实际加载的全部 yaml（全文）+ sha256
- [ ] URDF 清单 + sha256 + calibrated 存在性
- [ ] 固件/版本既有记录（无则记"无记录"）
- [ ] 权限不足项逐一列出

**纪律**：任何一步失败/无输出如实记录；不得用开发机数据补填；不得为采集而启动任何控制程序。
