# D1-A修复批复核与组件补丁准入

> 历史评审记录，不作为当前任务。返回[当前规范](../../interfaces/README.md)或[当前执行](../../plans/README.md)。

日期：2026-11-04。审核对象是新的`/home/work/d1a_verify/d1a_fix/`报告和源码，旧D1-A审阅保留为历史，不重复要求已完成的修订。

结论：独立宿主指纹、B4安装后消费、前置配额及无detach测试有实质改进；**不能将修复批整体记为关闭，也不能把新三缓冲直接作为生产替代**。批准以独立工作树制作组件修复和回归补丁，先关闭本文的确定性反例，再落位正式组件。D0架构不重开，ABI仍为未发布候选。

## 1. 新ABI矩阵仍缺预期结果判定

原版头摘要自比已修正，宿主构建期指纹可以保留。本轮新问题在[abi_host2.cpp](/home/work/d1a_verify/d1a_fix/abi/abi_host2.cpp)：`expect_reject`被定义但未参与任何返回值判定。正例被拒绝仍可返回0；负例错误创建也可因计数正常返回0。

另外library_bytes分支实际追加NUL，但没有还原库。脚本将它放在arch/key_flags之前，导致后两例同时带着library不匹配，不能证明是各自字段正确触发拒绝。

本轮只运行现有correct模式，不修改其目录：

```bash
env AMENT_PREFIX_PATH=/home/work/d1a_verify/d1a_fix/abi/install:/opt/ros/humble \
 LD_LIBRARY_PATH=/home/work/d1a_verify/d1a_fix/abi/install/lib:/opt/ros/humble/lib \
 /home/work/d1a_verify/d1a_fix/abi/build/abi_host2 \
 /home/work/d1a_verify/d1a_fix/abi/install correct
```

实测输出`[correct] ... lib=0`、`rejected ...`、`[OK] 负例`，**exit=0**。这次错误不同于旧版计数-1算术：现在是期望与实际行为没有构成断言。

关闭条件：`expect_reject`必须与实际是否拒绝相符，且正例创建计数正确、负例不创建。每个负例使用独立干净产物副本，只破坏一个维度；明确断言仅对应比较失败，其余比较成功。库字节改动不能污染后续测试；末尾再跑一次干净正例。compiler/stdlib实际不符的矩阵也在容器复验时覆盖。

## 2. 三缓冲：本轮TSan通过，但确定性帧身份反例失败

对现有`/tmp/v4b_tsan`无抑制复跑，观察**exit=0**。该结果予以保留，不能升级为所有调度下槽所有权/身份正确。

原型[read](/home/work/d1a_verify/d1a_fix/tests/spsc_triple_buffer.hpp:92)先读全局seq、再读published_idx，之后才写reader_idx声明持有。读者在声明前可被抢占任意久，写者保留上一发布槽只能覆盖有限轮次，不能保护这一窗口。

本轮在`/tmp/codex_d1a_snapshot_review_joifccmf/`制作原型的临时副本，仅在读者取得seq/pub之后、声明reader_idx之前加调度暂停，未改原型目录或仓库。先发布帧1，暂停读者，写者连续发布2/3/4，再恢复读者。

实际结果：

```text
all_publishes=1 read=1 payload_tag=4 returned_sequence=1 actual_publish_sequence=4
probe_exit: 1
```

这是确定性身份错配，不依赖概率hammer或TSan。槽1在暂停期间重新被使用，说明“排除pub/prev/held即可保护所有读者窗口”的证明不成立。若恢复读者与槽复用写入重叠，还存在需要消除的竞争窗口；本轮没有宣称TSan已在新原型上报出此竞争。

还需修复接口兼容：init将seq置0，而首次真实publish得seq=1，frameKind(1)却返回Init。旧主站可能把首条真实命令当占位帧拒绝，测试目前未断言这条语义。

关闭条件：槽所有权用原子交接协议保证，而非先观察再单方宣布持有；帧序/时间/载荷绑定在同一已取得所有权的帧中。可采用正确的SPSC前/中/后槽原子交换方案，保留单一快照契约。测试覆盖声明前暂停多轮发布、槽复用、ABA/身份一致、失败不修改输出、init/首帧Live、重新init边界及无抑制TSan。

如果publish可以失败，必须清点全部发布方：最后一条目标、一次性的失鲜/故障快照不能因无后续发布而永久丢失；明确保留/重试和原时间戳语义。“合帧跳过允许”本身不能证明现有void发布API兼容。

## 3. Finalizer：前置配额改进成立，最后引用与实际卸载仍未验证

[v5b_registry.cpp](/home/work/d1a_verify/d1a_fix/tests/v5b_registry.cpp)已在对象/线程创建前CAS预留，无detach方案成立，保留这些改动。

剩余问题：

- reaper只join模块线程便调用releaseContext，Registry条目删除、active配额归还时，reaper/watchdog仍可能在运行。配额不能声称限制了全部未收尾资源。
- 当前测试的外部ctx/raw强引用一直保留，且由测试main手动join reaper/watchdog；没有证明Registry独立持最后引用并自动完成收尾。若移除这些外部引用，Registry提前erase后，最后引用可能在reaper/watchdog自身释放，带joinable std::thread成员的上下文析构风险仍未排除。
- 库测试使用dlopen(nullptr)，live_count是自增的RAII包装对象计数；它证明包装句柄析构时点，不能证明一个可卸载算法DSO在运行期被正确保留/卸载。这里不应称为动态装载器真实引用计数。
- child-stuck分支执行check后无条件_Exit(0)，子断言失败也不能令父进程失败；改为退出码携带实际断言结果。

关闭条件：测试端只持weak_ptr/观察ID，提交停用后不代替Registry持强引用或手动join；由独立Finalizer完成模块、watchdog及相关收尾线程的join，再归还配额和释放最后引用。使用真正可卸载的测试DSO及其构造/析构/仍载入证据；超时保留、解除阻塞后释放均可观察，最终无自join或joinable线程析构。测试真正永久挂起可保留子进程边界，失败断言须有非零退出。

## 4. 两项请求的裁决

### 4.1 Docker权限与容器复验

已核对启动器：镜像名`dockerhub.lumosbot/lumos-dev:22.0.5-x86_64`，默认容器名`lumos_dev`，但当前无法读取daemon来确认该容器实际状态。

本轮普通及临时放宽沙箱的只读`docker ps`均收到socket permission denied。工具审批没有改变主机账户对daemon的权限，助手不能据此自行授予账户组权限。

**选择执行人方案，不执行永久usermod。** GLM准备容器复验脚本和所需挂载清单，由用户本人或本机已有sudo权限的操作者进入既有lumos-dev环境执行。若尚无容器，按原启动器流程由操作者准备，不由本轮自动创建、重启或停止现有容器。镜像标签之外还记录实际镜像ID/摘要和容器内库指纹。

容器权限不是当前唯一剩余门槛；容器复跑必须使用修正后的测试判据，不能只把宿主同一套错误断言再跑一次。

GLM先准备可在工作区挂载内运行的复验包，保留contract/与d1a_fix/相对依赖并参数化宿主绝对路径。不能假设/home/work/d1a_verify已挂入容器；临时验证目录避免被colcon当成重复生产包发现。挂载/镜像/入口路径一并记录后再由操作者运行。

### 4.2 组件补丁：批准独立批次，限定范围

批准制作独立补丁/隔离回归，不批准当前原型原样合入。按三个可审查提交组织：

1. **原型和验证修正**：关闭本报告第1～3节，保留已有有价值测试，补确定性身份/卸载/断言反例。ABI=1仍候选。
2. **common组件正式落位**：在原型通过后导出组件与契约，明确SPSC、容量、所有权、重复读取/初始化/发布失败语义；保留旧实现历史但新生产链不再使用已知竞争实现。
3. **调用方迁移与回归**：UDP/serial/CANFD的cmd/state两方向、实际JS快照及所有read/readLastFrame/publish调用逐项登记。检查返回值并在成功后提交命令/状态及其身份；失败不污染持久缓存。读取修复之外，也处理发布失败、一拍事件和重新配置。

回归至少覆盖：首个真实目标、无新发布重复读取、最后目标/失鲜状态送达、非零锚定、旧代次参考不恢复、收发源失效、各主站现有FakeBoard/离线替身。只跑隔离本地链，不做真实HAL握手、产品部署或运动；A批dirty修改按文件拆分保留，不整体重置或混合提交。

## 5. 当前验收状态

| 项 | 状态 |
|---|---|
| 旧ABI自比/计数-1错误 | 已修，不再重复立项 |
| 独立安装消费B4 | 原型证据可接收，容器复验待做 |
| 新ABI正反例判据/污染隔离 | 本轮新反例未通过 |
| 新快照随机TSan | 本轮实测通过；身份确定性反例未通过，生产不可落位 |
| Finalizer启动前预留/无detach | 修订可保留；无外部强引用的自动收尾与真实DSO验证待补 |
| Docker权限 | 已实际尝试，daemon仍拒绝；由本机有权限操作者执行 |
| 独立组件修复批 | 可进入制作与隔离验证，最终合入/ABI冻结待证据 |

本轮未修改d1a_fix、仓库控制代码或账户组；仅写审核文档和/tmp测试副本，未提交Git改动，未访问机器人。
