// D3-B 腰插件离线五方法测试: 直连 JointPositionAdapter (无宿主/无 ROS/无总线)。
// 链路: 非零实测锚定 → 命名关节目标 (限位/越权拒) → OTG 参考收敛 → 停止回执
// (echo 绑定发起事务号, 已停换号不再 echo) → Resume 清闩不重放 → 观测失效受控停
// → deactivate 预算 (超时保留所有权)。MOS setBody 兼容: 绝对高度 + rate 语义
// (rate=0 = 零速保持, 不除零不误拒)。首用腰 1 轴 (metre); 资源/单位不写死。
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <deque>
#include <array>
#include <string>
#include <vector>

#include "../joint_position_adapter.hpp"

// Linker wrappers observe allocations originating in the adapter and bundled OTG.
static std::size_t heap_calls = 0;
extern "C" void * __real__Znwm(std::size_t);
extern "C" void * __real__Znam(std::size_t);
extern "C" void * __real_malloc(std::size_t);
extern "C" void * __wrap__Znwm(std::size_t n) { ++heap_calls; return __real__Znwm(n); }
extern "C" void * __wrap__Znam(std::size_t n) { ++heap_calls; return __real__Znam(n); }
extern "C" void * __wrap_malloc(std::size_t n) { ++heap_calls; return __real_malloc(n); }

namespace
{
int g_fail = 0;

#define CHECK(cond)                                                          \
	do {                                                                     \
		if (!(cond))                                                         \
		{                                                                    \
			++g_fail;                                                        \
			std::fprintf(stderr, "[FAIL] L%d: %s\n", __LINE__, #cond);       \
		}                                                                    \
	} while (false)

#define CHECK_EQ_MSG(a, b, msg)                                              \
	do {                                                                     \
		if (!((a) == (b)))                                                   \
		{                                                                    \
			++g_fail;                                                        \
			std::fprintf(stderr, "[FAIL] L%d: %s (%g vs %g)\n",              \
				__LINE__, (msg), static_cast<double>(a), static_cast<double>(b)); \
		}                                                                    \
	} while (false)

using namespace unistackbot_algorithm;

constexpr const char * kJoint = "body_joint";   // MOS 升降内部名; 适配器按配置资源表消费
constexpr double kMin = -0.3;
constexpr double kMax = 0.5;
constexpr double kVMax = 0.1;          // m/s (URDF max_velocity)
constexpr double kAnchor = 0.35;       // 非零实测锚定
constexpr double kDt = 0.002;          // 500Hz

// 私有配置 (机型资产; 由装配器派生, 测试内联写出同 schema)
std::string writeConfigYaml(const std::string & path)
{
	std::ofstream f(path);
	f << "schema: joint_position_algorithm/1\n";
	f << "joints:\n";
	f << "  " << kJoint << ": {unit: metre, min: " << kMin << ", max: " << kMax
		<< ", max_velocity: " << kVMax << "}\n";
	f << "otg:\n  max_acceleration: 0.3\n  max_jerk: 1.0\n  max_target_jump: 0.02\n";
	f.close();
	return path;
}

// Test views remain valid across helper returns and subsequent calls.
template<class T, std::size_t N>
T * fixture()
{
	static std::deque<std::array<T, N>> storage;
	return storage.emplace_back().data();
}

CycleOutput outputBuffer()
{
	CycleOutput out{};
	out.refs = {fixture<InterfaceReference, 2>(), 0, 2};
	out.events = {fixture<EventOut, 8>(), 0, 8};
	return out;
}

// 资源序 = 配置序 (单轴); 观测绑定 = position + velocity (metre/metre_per_s)
constexpr std::size_t kNBindings = 2;

void makeBindings(ObservationBinding * bindings)
{
	std::snprintf(bindings[0].resource, kMaxResourceName, "%s", kJoint);
	bindings[0].kind = FieldKind::kPosition;
	bindings[0].unit = Unit::kMetre;
	bindings[0].required_for_anchor = true;
	bindings[0].optional = false;
	bindings[0].source_id = 1;
	std::snprintf(bindings[1].resource, kMaxResourceName, "%s", kJoint);
	bindings[1].kind = FieldKind::kVelocity;
	bindings[1].unit = Unit::kMetrePerS;
	bindings[1].required_for_anchor = false;
	bindings[1].optional = true;
	bindings[1].source_id = 1;
}

AlgorithmConfig makeConfig(const char * yaml_path)
{
	AlgorithmConfig c{};
	c.abi_version = kAlgorithmAbiVersion;
	auto * command_resources = fixture<ResourceName, 2>();
	c.command_resources = {command_resources, 1};
	static const std::vector<std::uint8_t> masks(1, 1);
	c.command_channel_masks = {masks.data(), masks.size()};
	std::snprintf(command_resources[0], kMaxResourceName, "%s", kJoint);
	auto * observation_bindings = fixture<ObservationBinding, 4>();
	c.observation_bindings = {observation_bindings, kNBindings};
	makeBindings(observation_bindings);
	c.dt_s = kDt;
	std::snprintf(c.private_config_path, kMaxNameLen, "%s", yaml_path);
	std::snprintf(c.model_path, kMaxNameLen, "%s", "");
	return c;
}

// 观测: fields 与 bindings 并行; valid 门控可控
ObservationView makeObservation(double pos, double vel, bool valid)
{
	ObservationView v{};
	auto * fields = fixture<ObservationField, 2>();
	v.fields = {fields, kNBindings};
	v.snapshot_id = 100;
	v.freshest_sample_id = 7;
	v.anchor_valid = valid;
	fields[0] = {pos, valid, true, 1, 7};
	fields[1] = {vel, valid, true, 1, 7};
	return v;
}

// 命名关节目标命令 (kJointServo; 全资源逐名; 非零 request_id = 契约硬条件)
AlgorithmCommand makeServoCmd(double target, double rate)
{
	AlgorithmCommand c{};
	c.type = CommandType::kJointServo;
	c.request_id.bytes[0] = 0x2B;   // 非零身份 (uuidZero 拒)
	auto * joint_targets = fixture<ResourceName, 1>();
	c.joint_targets = {joint_targets, 1};
	std::snprintf(joint_targets[0], kMaxResourceName, "%s", kJoint);
	auto * values = fixture<double, 1>();
	c.values = {values, 1};
	values[0] = target;
	c.speed_rate = rate;
	c.valid_for_ns = 1000000000ULL;
	return c;
}

AlgorithmCommand makeLinearCmd(double height, double rate)
{
	AlgorithmCommand c{};
	c.type = CommandType::kLinearServo;
	c.request_id.bytes[0] = 0x2C;
	auto * values = fixture<double, 1>();
	c.values = {values, 1};
	values[0] = height;
	c.speed_rate = rate;
	c.valid_for_ns = 1000000000ULL;
	return c;
}

AlgorithmCommand makeSimpleCmd(CommandType t)
{
	AlgorithmCommand c{};
	c.type = t;
	c.request_id.bytes[0] = static_cast<std::uint8_t>(t);
	c.valid_for_ns = 1000000000ULL;
	return c;
}

CycleInput makeCycleInput(const ObservationView & obs, std::uint64_t stop_tx = 0)
{
	CycleInput in{};
	in.observation = obs;
	in.actual_dt_s = kDt;
	in.stop_transaction_id = stop_tx;
	return in;
}

// 推进 n 拍; 返回末拍; 取样最大参考偏差与状态变化
CycleOutput stepN(ControlAlgorithm & alg, const ObservationView & obs, int n,
	std::uint64_t stop_tx = 0)
{
	CycleOutput last{};
	const auto buffer = outputBuffer();
	for (int i = 0; i < n; ++i)
	{
		CycleOutput out = buffer;
		CycleInput in = makeCycleInput(obs, stop_tx);
		(void)alg.step(in, out);
		last = out;
	}
	return last;
}

double refOf(const CycleOutput & out)
{
	return out.refs.count > 0 ? out.refs[0].value : 0.0;
}

// 写事件码集合 (观测失效受控停断言用)
bool hasEvent(const CycleOutput & out, std::uint8_t code)
{
	for (std::size_t i = 0; i < out.events.count; ++i)
	{
		if (out.events[i].code == code)
		{
			return true;
		}
	}
	return false;
}

void testSixtyAxes()
{
	constexpr std::size_t axes = 60;
	ResourceName names[axes]{};
	ObservationBinding bindings[axes * 2]{};
	ObservationField fields[axes * 2]{};
	double targets[axes]{};
	InterfaceReference refs[axes]{};
	const char * path = "/tmp/p2a1_sixty_axis.yaml";
	std::ofstream yaml(path);
	yaml << "schema: joint_position_algorithm/1\njoints:\n";
	for (std::size_t i = 0; i < axes; ++i) {
		std::snprintf(names[i], sizeof(ResourceName), "joint%zu", i);
		yaml << "  " << names[i] << ": {unit: rad, min: -1, max: 1, max_velocity: 1}\n";
		makeBindings(bindings + 2*i);
		for (auto j : {2*i, 2*i+1}) {
			std::strcpy(bindings[j].resource, names[i]);
			fields[j] = {0., true, true, 1, 1};
		}
		bindings[2*i].unit = Unit::kRad;
		bindings[2*i+1].unit = Unit::kRadPerS;
		targets[i] = .01;
	}
	yaml << "otg: {max_acceleration: 1, max_jerk: 2, max_target_jump: 0.02}\n";
	yaml.close();
	auto cfg = makeConfig(path);
	cfg.command_resources = {names, axes};
	std::vector<std::uint8_t> masks(axes, 1);
	cfg.command_channel_masks = {masks.data(), masks.size()};
	cfg.observation_bindings = {bindings, axes*2};
	JointPositionAdapter alg;
	masks.back() = kChannelMaskVelocity;
	CHECK(alg.configure(cfg).code == Status::kInvalid);
	masks.back() = kChannelMaskPosition;
	CHECK(alg.configure(cfg).capabilities.rt_safe);
	auto obs = makeObservation(0, 0, true);
	obs.fields = {fields, axes*2};
	CHECK(alg.activate(obs).code == Status::kOk);
	auto cmd = makeServoCmd(.01, .8);
	cmd.joint_targets = {names, axes};
	cmd.values = {targets, axes};
	const auto before = heap_calls;
	CHECK(alg.submit(cmd, obs).kind == AdmissionKind::kAccepted);
	CycleOutput out{};
	out.refs = {refs, 0, axes};
	for (int n = 0; n < 500; ++n) {
		out.refs.count = 0;
		CHECK(alg.step(makeCycleInput(obs), out) != StepResult::kFault);
	}
	CHECK(heap_calls == before);
	CHECK(out.refs.count == axes);
	for (std::size_t i = 0; i < axes; ++i)
		CHECK(refs[i].resource_index == i && std::abs(refs[i].value - targets[i]) < 1e-6);
	std::printf("60-axis adapter, submit + 500 steps, heap calls = %zu\n", heap_calls - before);
}

void testConfigureAndCapabilities()
{
	std::fprintf(stdout, "== configure / 能力申报 ==\n");
	const std::string yaml = writeConfigYaml("/tmp/d3b_joint_position_cfg.yaml");
	JointPositionAdapter alg;
	const AlgorithmConfig cfg = makeConfig(yaml.c_str());
	const ConfigureResult r = alg.configure(cfg);
	CHECK_EQ_MSG(r.code, Status::kOk, "configure 正例 kOk");
	CHECK(r.capabilities.supports[static_cast<std::size_t>(CommandType::kJointServo)]);
	CHECK(r.capabilities.supports[static_cast<std::size_t>(CommandType::kStop)]);
	CHECK(r.capabilities.supports[static_cast<std::size_t>(CommandType::kResume)]);
	CHECK(r.capabilities.supports[static_cast<std::size_t>(CommandType::kLinearServo)]);  // 单轴+metre
	CHECK(!r.capabilities.supports[static_cast<std::size_t>(CommandType::kCartesianServo)]);
	CHECK(!r.capabilities.supports[static_cast<std::size_t>(CommandType::kJointPlan)]);
	CHECK(!r.capabilities.frozen_non_commanded_joints);   // 冻结能力诚实 false
	CHECK_EQ_MSG(r.capabilities.atomic_groups.count, 1u, "单原子组");
	CHECK_EQ_MSG(r.capabilities.atomic_groups[0].resources.count, 1u, "原子组 = 全资源");
	CHECK(!r.capabilities.atomic_groups[0].splittable);
	CHECK(r.capabilities.produces_reference_sequence);

	// 未接能力显式拒绝 (不留空成功)
	const ActivateResult ar = alg.activate(makeObservation(kAnchor, 0.0, true));
	CHECK_EQ_MSG(ar.code, Status::kOk, "activate 非零锚定");
	auto direct = alg.submit(makeSimpleCmd(CommandType::kDirectReference), makeObservation(kAnchor, 0.0, true));
	CHECK(direct.kind == AdmissionKind::kRejected && direct.reason == AdmissionReason::kUnsupportedCmd);
	AlgorithmCommand plan = makeSimpleCmd(CommandType::kJointPlan);
	const Admission pa = alg.submit(plan, makeObservation(kAnchor, 0.0, true));
	CHECK_EQ_MSG(pa.kind, AdmissionKind::kRejected, "kJointPlan 未接 = 拒");
	CHECK_EQ_MSG(pa.reason, AdmissionReason::kUnsupportedCmd, "kJointPlan 拒因");

	// 负例: abi 不符
	{
		JointPositionAdapter a2;
		AlgorithmConfig bad = makeConfig(yaml.c_str());
		bad.abi_version = kAlgorithmAbiVersion + 1;
		CHECK_EQ_MSG(a2.configure(bad).code, Status::kInvalid, "abi 不符 = kInvalid");
	}
	// 负例: 缺 otg (机型资产必填, 无默认)
	{
		std::ofstream f("/tmp/d3b_cfg_no_otg.yaml");
		f << "schema: joint_position_algorithm/1\njoints:\n  " << kJoint
			<< ": {unit: metre, min: -0.3, max: 0.5, max_velocity: 0.1}\n";
		f.close();
		JointPositionAdapter a3;
		CHECK_EQ_MSG(a3.configure(makeConfig("/tmp/d3b_cfg_no_otg.yaml")).code, Status::kInvalid,
			"缺 otg = kInvalid");
	}
	// 负例: unit 词表外
	{
		std::ofstream f("/tmp/d3b_cfg_bad_unit.yaml");
		f << "schema: joint_position_algorithm/1\njoints:\n  " << kJoint
			<< ": {unit: height, min: -0.3, max: 0.5, max_velocity: 0.1}\n"
			<< "otg:\n  max_acceleration: 0.3\n  max_jerk: 1.0\n";
		f.close();
		JointPositionAdapter a4;
		CHECK_EQ_MSG(a4.configure(makeConfig("/tmp/d3b_cfg_bad_unit.yaml")).code, Status::kInvalid,
			"unit 词表外 = kInvalid");
	}
	// 负例: 绑定缺 position (锚定必需)
	{
		JointPositionAdapter a5;
		AlgorithmConfig c = makeConfig(yaml.c_str());
		auto * observation_bindings = fixture<ObservationBinding, 4>();
		c.observation_bindings = {observation_bindings, 1};
		makeBindings(observation_bindings);
		observation_bindings[0].kind = FieldKind::kVelocity;
		CHECK_EQ_MSG(a5.configure(c).code, Status::kInvalid, "缺 position 绑定 = kInvalid");
	}
}

void testAnchorAndHold()
{
	std::fprintf(stdout, "== 非零锚定 / 无目标不跳零 ==\n");
	const std::string yaml = writeConfigYaml("/tmp/d3b_joint_position_cfg.yaml");
	JointPositionAdapter alg;
	CHECK_EQ_MSG(alg.configure(makeConfig(yaml.c_str())).code, Status::kOk, "configure");
	// 无锚拒激活
	CHECK_EQ_MSG(alg.activate(makeObservation(kAnchor, 0.0, false)).code, Status::kNotReady,
		"anchor_valid=false = kNotReady");
	CHECK_EQ_MSG(alg.activate(makeObservation(kAnchor, 0.0, true)).code, Status::kOk,
		"非零锚定激活");
	// 无目标不跳零: 保持实测位
	const CycleOutput out = stepN(alg, makeObservation(kAnchor, 0.0, true), 50);
	CHECK_EQ_MSG(out.refs.count, 1u, "参考输出");
	CHECK(std::fabs(refOf(out) - kAnchor) < 1e-12);
	CHECK_EQ_MSG(out.state, AlgorithmState::kReady, "保持态 = kReady");
	CHECK_EQ_MSG(out.output_class, OutputClass::kNormal, "Normal 输出类");
	CHECK_EQ_MSG(out.output_epoch, 0u, "未受理命令 epoch=0");
	CHECK_EQ_MSG(out.reference_sequence, 0u, "保持态无新输出, 参考序不变");
}

void testServoTargetAndLimits()
{
	std::fprintf(stdout, "== 命名关节目标 / 限位与越权拒 ==\n");
	const std::string yaml = writeConfigYaml("/tmp/d3b_joint_position_cfg.yaml");
	JointPositionAdapter alg;
	alg.configure(makeConfig(yaml.c_str()));
	alg.activate(makeObservation(kAnchor, 0.0, true));
	// 限位越界拒
	{
		const Admission a = alg.submit(makeServoCmd(0.6, 0.5), makeObservation(kAnchor, 0.0, true));
		CHECK_EQ_MSG(a.kind, AdmissionKind::kRejected, "越上界拒");
		CHECK_EQ_MSG(a.reason, AdmissionReason::kJointLimit, "拒因 kJointLimit");
		const Admission a2 = alg.submit(makeServoCmd(-0.4, 0.5), makeObservation(kAnchor, 0.0, true));
		CHECK_EQ_MSG(a2.reason, AdmissionReason::kJointLimit, "越下界拒");
	}
	// rate 语义 (原 setPlanningJoint: <=0 拒)
	{
		const Admission a = alg.submit(makeServoCmd(0.15, 0.0), makeObservation(kAnchor, 0.0, true));
		CHECK_EQ_MSG(a.reason, AdmissionReason::kInputInvalid, "rate=0 伺服 = kInputInvalid (原语义)");
	}
	// 正常伺服: 0.35 → 0.15 (rate 0.5 = 半速)
	{
		const Admission a = alg.submit(makeServoCmd(0.15, 0.5), makeObservation(kAnchor, 0.0, true));
		CHECK_EQ_MSG(a.kind, AdmissionKind::kAccepted, "伺服受理");
		const std::uint64_t epoch = 1;
		CycleOutput mid = stepN(alg, makeObservation(0.25, 0.0, true), 100);
		CHECK_EQ_MSG(mid.state, AlgorithmState::kRunning, "运动态 kRunning");
		CHECK_EQ_MSG(mid.output_epoch, epoch, "epoch = 受理命令代次");
		const double mid_ref = refOf(mid);
		CHECK(mid_ref < kAnchor && mid_ref > 0.15);   // 朝目标推进, 未到未越
		CycleOutput settled = stepN(alg, makeObservation(0.15, 0.0, true), 4000);
		CHECK(std::fabs(refOf(settled) - 0.15) < 1e-6);
		CHECK_EQ_MSG(settled.state, AlgorithmState::kReady, "到达后 kReady");
		// 静止后保持: 无新输出 (参考序不变), 反馈继续也不因轮询续期
		CycleOutput fin = stepN(alg, makeObservation(0.15, 0.0, true), 100);
		CHECK_EQ_MSG(fin.reference_sequence, settled.reference_sequence,
			"静止后无新输出, 参考序不变");
	}
	// 限位钳兜底: OTG 输出永不出 [min, max]
	{
		Admission a = alg.submit(makeServoCmd(kMax, 1.0), makeObservation(kMax, 0.0, true));
		CHECK_EQ_MSG(a.kind, AdmissionKind::kAccepted, "边界内目标受理");
		CycleOutput out = stepN(alg, makeObservation(kMax, 0.0, true), 200);
		CHECK(refOf(out) <= kMax + 1e-12);
	}
}

void testLinearServoCompat()
{
	std::fprintf(stdout, "== MOS setBody 兼容: 绝对高度 + rate 语义 ==\n");
	const std::string yaml = writeConfigYaml("/tmp/d3b_joint_position_cfg.yaml");
	JointPositionAdapter alg;
	alg.configure(makeConfig(yaml.c_str()));
	alg.activate(makeObservation(kAnchor, 0.0, true));
	// rate=0 = 零速保持 (原调用语义: 不除零不统一误拒)
	{
		const Admission a = alg.submit(makeLinearCmd(0.1, 0.0), makeObservation(kAnchor, 0.0, true));
		CHECK_EQ_MSG(a.kind, AdmissionKind::kAccepted, "rate=0 线性受理");
		const CycleOutput out = stepN(alg, makeObservation(kAnchor, 0.0, true), 100);
		CHECK(std::fabs(refOf(out) - kAnchor) < 1e-12);   // 不动
		CHECK_EQ_MSG(out.state, AlgorithmState::kReady, "保持态");
	}
	// 正常: 绝对高度 0.2 @ rate 0.4
	{
		const Admission a = alg.submit(makeLinearCmd(0.2, 0.4), makeObservation(kAnchor, 0.0, true));
		CHECK_EQ_MSG(a.kind, AdmissionKind::kAccepted, "线性受理");
		CycleOutput fin = stepN(alg, makeObservation(0.2, 0.0, true), 4000);
		CHECK(std::fabs(refOf(fin) - 0.2) < 1e-6);
	}
	// 越界钳位不拒 (原 setBody [-0.3, 0.5) 钳位语义)
	{
		const Admission a = alg.submit(makeLinearCmd(0.8, 0.5), makeObservation(0.2, 0.0, true));
		CHECK_EQ_MSG(a.kind, AdmissionKind::kAccepted, "越界线性 = 钳位受理 (不拒)");
		CycleOutput fin = stepN(alg, makeObservation(0.5, 0.0, true), 5000);
		CHECK(refOf(fin) < kMax);   // 半开上界 0.49999
		CHECK(refOf(fin) > kMax - 1e-4);
	}
}

void testStopTransactionAndResume()
{
	std::fprintf(stdout, "== 停止事务 / Resume 清闩不重放 ==\n");
	const std::string yaml = writeConfigYaml("/tmp/d3b_joint_position_cfg.yaml");
	JointPositionAdapter alg;
	alg.configure(makeConfig(yaml.c_str()));
	alg.activate(makeObservation(kAnchor, 0.0, true));
	(void)alg.submit(makeServoCmd(0.0, 0.5), makeObservation(kAnchor, 0.0, true));
	CycleOutput moving = stepN(alg, makeObservation(0.3, 0.0, true), 200);
	CHECK_EQ_MSG(moving.state, AlgorithmState::kRunning, "运动中");
	// 停止闸内拒运动
	{
		(void)alg.submit(makeSimpleCmd(CommandType::kStop),
			makeObservation(0.3, 0.0, true));
		CycleOutput braking = stepN(alg, makeObservation(0.3, 0.0, true), 5, 777);
		CHECK_EQ_MSG(braking.state, AlgorithmState::kStopping, "制动态");
		CHECK_EQ_MSG(braking.output_class, OutputClass::kBraking, "Braking 输出类");
		const Admission a = alg.submit(makeServoCmd(0.2, 0.5), makeObservation(0.3, 0.0, true));
		CHECK_EQ_MSG(a.reason, AdmissionReason::kSoftStop, "停止中拒新运动");
		// 制动完成: echo == 发起事务号 777 (回执仅在到达拍出现一次)
		CycleOutput held{};
		bool brake_seen = false;
		std::uint64_t echo_seen = 0;
		unsigned brake_events = 0;
		for (int i = 0; i < 2000; ++i)
		{
			CycleOutput o = outputBuffer();
			(void)alg.step(makeCycleInput(makeObservation(0.3, 0.0, true), 777), o);
			if (o.brake_complete)
			{
				++brake_events;
				brake_seen = true;
				echo_seen = o.stop_transaction_id_echo;
			}
			held = o;
		}
		CHECK_EQ_MSG(held.state, AlgorithmState::kHolding, "停止完成 kHolding");
		CHECK_EQ_MSG(held.output_class, OutputClass::kHolding, "Holding 输出类");
		CHECK_EQ_MSG(brake_events, 1u, "brake_complete 恰一次");
		CHECK(brake_seen);
		CHECK_EQ_MSG(echo_seen, 777u, "echo 绑定发起事务号");
		const double hold_ref = refOf(held);
		// 已停换号不再 echo (888 不触发)
		CycleOutput held2 = stepN(alg, makeObservation(0.3, 0.0, true), 10, 888);
		CHECK(!held2.brake_complete);
		CHECK_EQ_MSG(held2.stop_transaction_id_echo, 0u, "已停换号不 echo");
		CHECK(std::fabs(refOf(held2) - hold_ref) < 1e-12);
		// Resume 清闩: 不重放旧目标 (0.0), 保持当前位; 新目标才动
		const Admission r = alg.submit(makeSimpleCmd(CommandType::kResume),
			makeObservation(0.3, 0.0, true));
		CHECK_EQ_MSG(r.kind, AdmissionKind::kAccepted, "Resume 受理");
		CycleOutput resumed = stepN(alg, makeObservation(0.3, 0.0, true), 50);
		CHECK_EQ_MSG(resumed.state, AlgorithmState::kReady, "恢复后 Ready");
		CHECK(std::fabs(refOf(resumed) - hold_ref) < 1e-12);   // 旧目标 0.0 未重放
		// 新目标恢复运动
		(void)alg.submit(makeServoCmd(hold_ref, 0.5), makeObservation(0.3, 0.0, true));
		(void)stepN(alg, makeObservation(hold_ref, 0.0, true), 2000);
	}
}

void testObsLossControlledStop()
{
	std::fprintf(stdout, "== 观测失效受控停 / 恢复不重放 ==\n");
	const std::string yaml = writeConfigYaml("/tmp/d3b_joint_position_cfg.yaml");
	JointPositionAdapter alg;
	alg.configure(makeConfig(yaml.c_str()));
	alg.activate(makeObservation(kAnchor, 0.0, true));
	(void)alg.submit(makeServoCmd(0.0, 0.5), makeObservation(kAnchor, 0.0, true));
	(void)stepN(alg, makeObservation(0.3, 0.0, true), 100);
	// 观测失效: 受控停 + 旧目标作废 (事件 code=5)
	CycleOutput gap = stepN(alg, makeObservation(0.3, 0.0, false), 1);
	CHECK(gap.state == AlgorithmState::kStopping || gap.state == AlgorithmState::kHolding);
	CHECK(hasEvent(gap, 5));   // 内部失效停事件
	CHECK_EQ_MSG(gap.output_epoch, 2u, "内部失效停推进代次");
	// 失效期间输出停到静止
	CycleOutput held = stepN(alg, makeObservation(0.3, 0.0, false), 3000);
	CHECK_EQ_MSG(held.state, AlgorithmState::kHolding, "受控停完成");
	const double hold_ref = refOf(held);
	// 恢复后不重放旧运动 (旧目标 0.0 已作废)
	CycleOutput back = stepN(alg, makeObservation(0.3, 0.0, true), 100);
	CHECK_EQ_MSG(back.state, AlgorithmState::kHolding, "恢复不自动续跑");
	CHECK(std::fabs(refOf(back) - hold_ref) < 1e-12);
	// 恢复后新运动仍被停止闩锁拦 (须 Resume + 新目标)
	const Admission a = alg.submit(makeServoCmd(0.2, 0.5), makeObservation(0.3, 0.0, true));
	CHECK_EQ_MSG(a.reason, AdmissionReason::kSoftStop, "停止闩锁保持");
}

void testDeactivateBudget()
{
	std::fprintf(stdout, "== deactivate 预算 / 超时保留所有权 ==\n");
	const std::string yaml = writeConfigYaml("/tmp/d3b_joint_position_cfg.yaml");
	{
		// 静止 → allow_brake 立即完成
		JointPositionAdapter alg;
		alg.configure(makeConfig(yaml.c_str()));
		alg.activate(makeObservation(kAnchor, 0.0, true));
		DeactivateRequest req{};
		req.allow_brake = true;
		req.phase_deadline_ns = 2000000000ULL;
		const DeactivateResult r = alg.deactivate(req);
		CHECK_EQ_MSG(r.code, Status::kOk, "静止停用 kOk");
		CHECK(r.brake_state_reported);
		CHECK(r.threads_stopped);
		CycleOutput out = outputBuffer();
		CycleInput in = makeCycleInput(makeObservation(kAnchor, 0.0, true), 0);
		CHECK_EQ_MSG(alg.step(in, out), StepResult::kFault, "释放后 step kFault");
	}
	{
		// 运动中 + 1ns 预算 → kTimeout 保留所有权 (step 仍服务), 二次停用完成
		JointPositionAdapter alg;
		alg.configure(makeConfig(yaml.c_str()));
		alg.activate(makeObservation(kAnchor, 0.0, true));
		(void)alg.submit(makeServoCmd(0.0, 1.0), makeObservation(kAnchor, 0.0, true));
		(void)stepN(alg, makeObservation(0.35, 0.0, true), 5);
		DeactivateRequest req{};
		req.allow_brake = true;
		req.phase_deadline_ns = 1ULL;
		const DeactivateResult r1 = alg.deactivate(req);
		CHECK_EQ_MSG(r1.code, Status::kTimeout, "预算耗尽 kTimeout");
		CHECK(!r1.threads_stopped);
		CHECK(!r1.brake_state_reported);
		CycleOutput out = outputBuffer();
		CycleInput in = makeCycleInput(makeObservation(0.3, 0.0, true), 0);
		CHECK(alg.step(in, out) != StepResult::kFault);   // 所有权保留, 对象仍服务
		DeactivateRequest req2{};
		req2.allow_brake = true;
		req2.phase_deadline_ns = 5000000000ULL;
		const DeactivateResult r2 = alg.deactivate(req2);
		CHECK_EQ_MSG(r2.code, Status::kOk, "二次停用预算内完成");
		CHECK(r2.brake_state_reported);
	}
}

void testMultiAxisRejectLinear()
{
	std::fprintf(stdout, "== 多轴装配: kLinearServo 能力关闭 ==\n");
	const std::string yaml2 = "/tmp/d3b_joint_position_cfg_2axis.yaml";
	{
		std::ofstream f(yaml2);
		f << "schema: joint_position_algorithm/1\n";
		f << "joints:\n";
		f << "  torso_j1: {unit: rad, min: -1.0, max: 1.0, max_velocity: 0.5}\n";
		f << "  torso_j2: {unit: metre, min: -0.3, max: 0.5, max_velocity: 0.1}\n";
		f << "otg:\n  max_acceleration: 0.3\n  max_jerk: 1.0\n";
		f.close();
	}
	JointPositionAdapter alg;
	AlgorithmConfig c{};
	c.abi_version = kAlgorithmAbiVersion;
	auto * command_resources = fixture<ResourceName, 2>();
	c.command_resources = {command_resources, 2};
	static const std::vector<std::uint8_t> masks(2, 1);
	c.command_channel_masks = {masks.data(), masks.size()};
	std::snprintf(command_resources[0], kMaxResourceName, "%s", "torso_j1");
	std::snprintf(command_resources[1], kMaxResourceName, "%s", "torso_j2");
	auto * observation_bindings = fixture<ObservationBinding, 4>();
	c.observation_bindings = {observation_bindings, 4};
	ObservationBinding * b = observation_bindings;
	std::snprintf(b[0].resource, kMaxResourceName, "%s", "torso_j1");
	b[0].kind = FieldKind::kPosition;
	b[0].unit = Unit::kRad;
	std::snprintf(b[1].resource, kMaxResourceName, "%s", "torso_j1");
	b[1].kind = FieldKind::kVelocity;
	b[1].unit = Unit::kRadPerS;
	std::snprintf(b[2].resource, kMaxResourceName, "%s", "torso_j2");
	b[2].kind = FieldKind::kPosition;
	b[2].unit = Unit::kMetre;
	std::snprintf(b[3].resource, kMaxResourceName, "%s", "torso_j2");
	b[3].kind = FieldKind::kVelocity;
	b[3].unit = Unit::kMetrePerS;
	c.dt_s = kDt;
	std::snprintf(c.private_config_path, kMaxNameLen, "%s", yaml2.c_str());
	const ConfigureResult r = alg.configure(c);
	CHECK_EQ_MSG(r.code, Status::kOk, "两轴装配 configure");
	CHECK(!r.capabilities.supports[static_cast<std::size_t>(CommandType::kLinearServo)]);  // 非单轴
	CHECK_EQ_MSG(r.capabilities.atomic_groups[0].resources.count, 2u, "原子组含两轴");
	// 混合单位锚定 (rad + metre) + 命名目标 (逐名映射, 不按位置猜)
	ObservationView obs = makeObservation(0.0, 0.0, true);
	auto * fields = fixture<ObservationField, 4>();
	obs.fields = {fields, 4};
	fields[0] = {0.1, true, true, 1, 7};    // torso_j1 pos (rad)
	fields[1] = {0.0, true, true, 1, 7};
	fields[2] = {kAnchor, true, true, 1, 7};
	fields[3] = {0.0, true, true, 1, 7};
	CHECK_EQ_MSG(alg.activate(obs).code, Status::kOk, "混合单位锚定激活");
	AlgorithmCommand cmd{};
	cmd.type = CommandType::kJointServo;
	cmd.request_id.bytes[0] = 0x2D;
	auto * joint_targets = fixture<ResourceName, 2>();
	cmd.joint_targets = {joint_targets, 2};
	std::snprintf(joint_targets[0], kMaxResourceName, "%s", "torso_j2");
	std::snprintf(joint_targets[1], kMaxResourceName, "%s", "torso_j1");   // 故意逆序
	auto * values = fixture<double, 2>();
	cmd.values = {values, 2};
	values[0] = 0.2;   // torso_j2 (metre)
	values[1] = -0.1;  // torso_j1 (rad)
	cmd.speed_rate = 1.0;
	cmd.valid_for_ns = 1000000000ULL;
	CHECK_EQ_MSG(alg.submit(cmd, obs).kind, AdmissionKind::kAccepted, "逆序命名目标受理");
	// 收敛后: j1 → -0.1 (rad), j2 → 0.2 (m) —— 名字对位而非位置对位
	CycleOutput fin{};
	const auto buffer = outputBuffer();
	for (int i = 0; i < 6000; ++i)
	{
		CycleOutput o = buffer;
		(void)alg.step(makeCycleInput(obs, 0), o);
		fin = o;
	}
	CHECK(std::fabs(fin.refs[0].value - (-0.1)) < 1e-6);   // refs 按资源表序 (j1 在前)
	CHECK(std::fabs(fin.refs[1].value - 0.2) < 1e-6);
	// 缺名拒
	{
		AlgorithmCommand partial = cmd;
		partial.joint_targets.count = 1;
		partial.values.count = 1;
		CHECK_EQ_MSG(alg.submit(partial, obs).reason, AdmissionReason::kInputInvalid,
			"缺资源名 = kInputInvalid");
	}
}

}  // namespace

int main()
{
	testSixtyAxes();
	testConfigureAndCapabilities();
	testAnchorAndHold();
	testServoTargetAndLimits();
	testLinearServoCompat();
	testStopTransactionAndResume();
	testObsLossControlledStop();
	testDeactivateBudget();
	testMultiAxisRejectLinear();
	if (g_fail == 0)
	{
		std::fprintf(stdout, "\nALL PASS (joint_position_adapter offline)\n");
		return 0;
	}
	std::fprintf(stdout, "\nFAILED: %d assertion(s)\n", g_fail);
	return 1;
}
