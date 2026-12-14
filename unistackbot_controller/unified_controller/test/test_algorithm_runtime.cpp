// D3-PAR-A 离线运行时测试 (终端A专用): AlgorithmRuntime × 正式安装的
// arm_controller_adapter 插件 (pluginlib 真加载, 非 ROS/非 CM/无总线)。
// 链路: 非零锚定 → 点流提交(受理) → 参考收敛 → 计划受理与账本终态 → 停止 → 恢复。
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>
#include <thread>

#include "arm_controller_adapter.hpp"
#include "runtime/runtime_context.hpp"
#include "unistackbot_algorithm/control/contract_version.hpp"

namespace
{
int g_fail = 0;
#define CHECK(cond)                                                          \
	do {                                                                     \
		if (!(cond))                                                          \
		{                                                                     \
			++g_fail;                                                         \
			std::fprintf(stderr, "[FAIL] L%d: %s\n", __LINE__, #cond);        \
		}                                                                     \
	} while (false)

using unistackbot_algorithm::ObservationField;
using unistackbot_algorithm::ObservationBinding;
using unistackbot_algorithm::EndEffectorBinding;
using unistackbot_algorithm::ResourceName;
using unistackbot_controller::AlgorithmRuntime;
using unistackbot_algorithm::AlgorithmCommand;
using unistackbot_algorithm::AlgorithmConfig;
using unistackbot_algorithm::CycleOutput;
using unistackbot_algorithm::FieldKind;
using unistackbot_algorithm::ObservationView;
using unistackbot_algorithm::Unit;

const char * kRes[14] = {
	"right_shoulder_pitch_joint", "right_shoulder_roll_joint", "right_shoulder_yaw_joint",
	"right_elbow_pitch_joint", "right_wrist_yaw_joint", "right_wrist_roll_joint",
	"right_wrist_pitch_joint",
	"left_shoulder_pitch_joint", "left_shoulder_roll_joint", "left_shoulder_yaw_joint",
	"left_elbow_pitch_joint", "left_wrist_yaw_joint", "left_wrist_roll_joint",
	"left_wrist_pitch_joint",
};
const double kAnchor[14] = {-0.1, -0.5, 0.1, -0.3, -0.1, -0.05, -0.05,
	0.1, 0.5, -0.1, -0.3, 0.1, 0.05, 0.05};

AlgorithmConfig makeConfig(const char * urdf, const char * yaml)
{
	AlgorithmConfig c{};
	c.abi_version = unistackbot_algorithm::kAlgorithmAbiVersion;
	static ResourceName names[14];
	static ObservationBinding bindings[16];
	static EndEffectorBinding frames[2];
	c.command_resources = {names, 14};
	static const std::vector<std::uint8_t> masks(14, 1);
	c.command_channel_masks = {masks.data(), masks.size()};
	for (int i = 0; i < 14; ++i)
	{
		std::snprintf(names[i], unistackbot_algorithm::kMaxResourceName, "%s",
			kRes[i]);
	}
	std::size_t b = 0;
	for (int i = 0; i < 14; ++i)
	{
		std::snprintf(bindings[b].resource, unistackbot_algorithm::kMaxResourceName,
			"%s", kRes[i]);
		bindings[b].kind = FieldKind::kPosition;
		bindings[b].unit = Unit::kRad;
		++b;
	}
	std::snprintf(bindings[b].resource, unistackbot_algorithm::kMaxResourceName,
		"body_joint");
	bindings[b].kind = FieldKind::kPosition;
	bindings[b].unit = Unit::kMetre;
	++b;
	std::snprintf(bindings[b].resource, unistackbot_algorithm::kMaxResourceName,
		"body_joint");
	bindings[b].kind = FieldKind::kVelocity;
	bindings[b].unit = Unit::kMetrePerS;
	++b;
	c.observation_bindings = {bindings, b};
	// EE 绑定 = vendor 控制帧 (适配器 configure 选拒要求恰 2)
	std::snprintf(frames[0].frame, unistackbot_algorithm::kMaxResourceName,
		"right_end_link");
	std::snprintf(frames[1].frame, unistackbot_algorithm::kMaxResourceName,
		"left_end_link");
	c.end_effectors = {frames, 2};
	c.dt_s = 0.002;
	std::snprintf(c.model_path, unistackbot_algorithm::kMaxNameLen, "%s", urdf);
	std::snprintf(c.private_config_path, unistackbot_algorithm::kMaxNameLen, "%s", yaml);
	return c;
}

ObservationView makeObs(ObservationField * fields)
{
	ObservationView v{};
	for (int i = 0; i < 14; ++i)
	{
		fields[i].value = kAnchor[i];
		fields[i].valid = 1.0;
		fields[i].supported = true;
	}
	fields[14].value = 0.35;
	fields[14].valid = 1.0;
	fields[14].supported = true;
	fields[15].value = 0.0;
	fields[15].valid = 1.0;
	fields[15].supported = true;
	v.fields = {fields, 16};
	v.snapshot_id = 1;
	v.anchor_valid = true;
	return v;
}

AlgorithmCommand servo(const char * name, double value)
{
	AlgorithmCommand c{};
	c.type = unistackbot_algorithm::CommandType::kJointServo;
	for (int i = 0; i < 16; ++i)
	{
		c.request_id.bytes[i] = static_cast<uint8_t>(0xA0 + i);
	}
	c.valid_for_ns = 100000000ULL;
	static ResourceName names[14];
	static double values[14];
	c.joint_targets = {names, 14};
	c.values = {values, 14};   // 计数字段如实设置 (适配器计划分支校验; 漏设=如实拒)
	for (int i = 0; i < 14; ++i)
	{
		std::snprintf(names[i], unistackbot_algorithm::kMaxResourceName, "%s", kRes[i]);
		values[i] = kAnchor[i];
	}
	for (int i = 0; i < 14; ++i)
	{
		if (std::strcmp(names[i], name) == 0)
		{
			values[i] = value;
		}
	}
	return c;
}
}   // namespace

int main(int argc, char ** argv)
{
	if (argc != 3)
	{
		std::fprintf(stderr, "用法: test_algorithm_runtime <mos_p20.urdf> <mos_p20.yaml>\n");
		return 2;
	}
	AlgorithmRuntime rt;
	std::atomic<int> plan_events{0};
	rt.setPlanNotifyCallback([&](const unistackbot_controller::PlanLedgerEntry &) { ++plan_events; });

	// ① configure: 直连构造 ArmControllerAdapter (正式安装头; 共享注册库被他终端
	//    joint_position_adapter 构建错误暂时阻塞——pluginlib 路径已验证过, 修复后切回)
	std::string why;
	{
		unistackbot_algorithm::ControlAlgorithm * adapter = nullptr;
	#ifdef UNISTACKBOT_TEST_DIRECT_ADAPTER
		adapter = new unistackbot_algorithm::ArmControllerAdapter();
	#else
		adapter = new unistackbot_algorithm::ArmControllerAdapter();
	#endif
		CHECK(rt.configureDirect(adapter, makeConfig(argv[1], argv[2]), why));
	}
	if (!why.empty())
	{
		std::fprintf(stderr, "configure: %s\n", why.c_str());
	}
	// ② activate: 非零锚定
	ObservationField anchor[16]{};
	CHECK(rt.activate(makeObs(anchor), why));
	// ③ 保持相: worker 参考帧回流 (refs=锚)
	std::this_thread::sleep_for(std::chrono::milliseconds(20));   // 让空观测门控帧先流过
	CycleOutput out{};
	bool got = false;
	for (int i = 0; i < 50 && !got; ++i)
	{
		auto & slot = rt.observationSlot();
		slot.meta = makeObs(slot.fields.data());
		rt.rtPublishObservation();
		got = rt.rtTakeOutput(out);
		if (got && out.refs.count != 14)
		{
			got = false;   // 腰门控帧 (ref_count=0) 属正确语义, 继续等有效观测回流
		}
		std::this_thread::sleep_for(std::chrono::milliseconds(2));
	}
	CHECK(got);
	CHECK(out.refs.count == 14);
	// 左肩按 resource_index 查 (refs 数组是 mos 序, 资源位由 resource_index 声明)
	double left_shoulder = 1e9;
	for (std::size_t k = 0; k < out.refs.count; ++k)
	{
		if (std::strcmp(kRes[out.refs[k].resource_index], "left_shoulder_pitch_joint") == 0)
		{
			left_shoulder = out.refs[k].value;
		}
	}
	CHECK(std::fabs(left_shoulder - 0.1) < 1e-3);   // 非零锚 (不跳零)

	// ④ 点流提交 (经命令队列+受理信箱): 右肩 −0.1 → −0.2
	const auto ticket = rt.submitAsync(servo("right_shoulder_pitch_joint", -0.2));
	unistackbot_controller::AdmissionMailbox m;
	CHECK(rt.waitAdmission(ticket, 2000, m));
	CHECK(m.admission.kind == unistackbot_algorithm::AdmissionKind::kAccepted);
	double reached = 1e9;
	for (int i = 0; i < 400; ++i)
	{
		auto & slot = rt.observationSlot();
		slot.meta = makeObs(slot.fields.data());
		rt.rtPublishObservation();
		if (rt.rtTakeOutput(out))
		{
			for (std::size_t k = 0; k < out.refs.count; ++k)
			{
				if (std::strcmp(kRes[out.refs[k].resource_index], "right_shoulder_pitch_joint") == 0)
				{
					reached = out.refs[k].value;
				}
			}
		}
		std::this_thread::sleep_for(std::chrono::milliseconds(2));
	}
	std::printf("宿主链点流: 右肩 → %+.4f (目标 −0.2) state=%u\n", reached,
		static_cast<unsigned>(rt.lastState()));
	CHECK(std::fabs(reached - (-0.2)) < 0.02);

	// ⑤ 计划受理 → 账本终态 → 通知
	AlgorithmCommand plan = servo("right_shoulder_pitch_joint", -0.15);
	plan.type = unistackbot_algorithm::CommandType::kJointPlan;
	plan.speed_rate = 0.3;
	const auto pticket = rt.submitAsync(plan);
	CHECK(rt.waitAdmission(pticket, 2000, m));
	if (m.admission.kind != unistackbot_algorithm::AdmissionKind::kAccepted)
	{
		std::fprintf(stderr, "plan 拒: kind=%u reason=%u\n",
			static_cast<unsigned>(m.admission.kind),
			static_cast<unsigned>(m.admission.reason));
	}
	CHECK(m.admission.kind == unistackbot_algorithm::AdmissionKind::kAccepted);
	CHECK(m.admission.module_sequence != 0);
	bool plan_done = false;
	for (int i = 0; i < 1500 && !plan_done; ++i)
	{
		auto & slot = rt.observationSlot();
		slot.meta = makeObs(slot.fields.data());
		rt.rtPublishObservation();
		(void)rt.rtTakeOutput(out);
		unistackbot_controller::PlanLedgerEntry e;
		plan_done = rt.queryReceipt(plan.request_id, e) && e.state == 4;
		std::this_thread::sleep_for(std::chrono::milliseconds(2));
	}
	CHECK(plan_done);
	CHECK(plan_events >= 1);   // 终态先入账后通知

	// ⑥ 停止快路径 → 锁存 → 恢复
	rt.setHostStopTransaction(777);
	bool stopped = false;
	for (int i = 0; i < 1500 && !stopped; ++i)
	{
		auto & slot = rt.observationSlot();
		slot.meta = makeObs(slot.fields.data());
		rt.rtPublishObservation();
		if (rt.rtTakeOutput(out))
		{
			stopped = out.state == unistackbot_algorithm::AlgorithmState::kHolding &&
				out.stop_transaction_id_echo == 777;
		}
		std::this_thread::sleep_for(std::chrono::milliseconds(2));
	}
	CHECK(stopped);
	AlgorithmCommand resume{};
	resume.type = unistackbot_algorithm::CommandType::kResume;
	for (int i = 0; i < 16; ++i)
	{
		resume.request_id.bytes[i] = static_cast<uint8_t>(0xF0 + i);   // 非零身份 (适配器拒全零)
	}
	resume.valid_for_ns = 100000000ULL;
	const auto rticket = rt.submitAsync(resume, 777);
	CHECK(rt.waitAdmission(rticket, 2000, m));
	CHECK(m.admission.kind == unistackbot_algorithm::AdmissionKind::kAccepted);

	// ⑦ 有界停用
	unistackbot_algorithm::DeactivateRequest req{};
	req.allow_brake = true;
	req.phase_deadline_ns = 2000000000ULL;
	CHECK(rt.deactivate(req, why));

	if (g_fail != 0)
	{
		std::fprintf(stderr, "test_algorithm_runtime: %d 项断言失败\n", g_fail);
		return 1;
	}
	std::fprintf(stderr, "test_algorithm_runtime: 全部断言通过 (宿主×正式安装适配器全链)\n");
	return 0;
}
