// D2-P1 write() 边界离线测试: stub master 捕获 publish_cmd, 双配方 (arms/arm_lift)
// 逐条断言 "有效 URDF command 声明 ⊇ 实际导出" 与 "write() 门控逐类决策"。
// bus4 不打开 (stub 无总线语义)——profile 轴与 bus 轴分层: 本测试只证 profile 轴
// (导出/转发), bus 轴 (模式确认门控) 已由 udp_board 主站门控套件覆盖。
#include <cstdio>
#include <fstream>
#include <map>
#include <sstream>
#include <string>
#include <vector>

#include <hardware_interface/component_parser.hpp>

#include "rclcpp/duration.hpp"
#include "rclcpp/time.hpp"
#include "rclcpp_lifecycle/state.hpp"
#include "unistackbot_bus/master_factory.hpp"
#include "unistackbot_robot_system/robot_system.hpp"
#include "unistackbot_statemachine/neutral_state.hpp"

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

using unistackbot_bus::MasterConfig;
using unistackbot_bus::NodeSnapshot;
using unistackbot_protocol::NodeCommand;
using NM = unistackbot_protocol::NodeMode;

// ── 捕获桩主站: publish_cmd 留底, take_state 恰喂一次合格反馈 (26 节点) ──
class CaptureMaster final : public unistackbot_bus::MasterBase
{
public:
	[[nodiscard]] bool start(const MasterConfig & cfg) override
	{
		node_count_ = cfg.nodes.size();
		return true;
	}
	void stop() override {}
	void publish_cmd(const NodeCommand * cmds, std::size_t n) override
	{
		last_cmd_.assign(cmds, cmds + n);
		++publish_count_;
	}
	[[nodiscard]] bool take_state(std::vector<NodeSnapshot> & out) override
	{
		if (!feed_once_ || out.size() != node_count_)
		{
			return false;
		}
		for (std::size_t i = 0; i < out.size(); ++i)
		{
			out[i].fb.position = 0.40 + 0.01 * static_cast<double>(i);   // 逐节点可分辨实测位
			out[i].fb.speed = 0.0;
			out[i].fb.tau = 0.0;
			out[i].state = unistackbot_statemachine::NeutralState::kEnabled;
			out[i].valid = true;
			out[i].stamp_ns = 12345ULL;
		}
		feed_once_ = false;
		return true;
	}
	void quick_stop() override {}
	void enable(std::uint8_t) override {}
	void disable(std::uint8_t) override {}
	void fault_clear() override {}
	[[nodiscard]] unistackbot_statemachine::NeutralState state() const override
	{
		return unistackbot_statemachine::NeutralState::kEnabled;
	}
	[[nodiscard]] unistackbot_bus::ParamStatus read_param(std::uint8_t, std::uint32_t,
		std::uint64_t &, int) override
	{
		return unistackbot_bus::ParamStatus::kUnsupported;
	}
	[[nodiscard]] unistackbot_bus::ParamStatus write_param(std::uint8_t, std::uint32_t,
		std::uint64_t, int) override
	{
		return unistackbot_bus::ParamStatus::kUnsupported;
	}

	std::size_t node_count_ = 0;
	std::size_t publish_count_ = 0;
	std::vector<NodeCommand> last_cmd_;

private:
	bool feed_once_ = true;
};

CaptureMaster * g_cap = nullptr;
std::unique_ptr<unistackbot_bus::MasterBase> makeCapture()
{
	auto p = std::make_unique<CaptureMaster>();
	g_cap = p.get();
	return p;
}

std::string readFile(const std::string & path)
{
	std::ifstream f(path);
	std::stringstream ss;
	ss << f.rdbuf();
	return ss.str();
}

double stateValue(const std::vector<hardware_interface::StateInterface> & states,
	const std::map<std::string, std::size_t> & idx, const std::string & joint,
	const std::string & iface)
{
	const auto it = idx.find(joint + "/" + iface);
	return it == idx.end() ? 1e9 : states[it->second].get_value();
}

void runRecipe(const std::string & urdf_path, const std::string & label, bool lift_motion)
{
	std::printf("== 配方 %s (期望腰 %s) ==\n", label.c_str(), lift_motion ? "导出+透传" : "不导出+kStop");
	const std::string urdf = readFile(urdf_path);
	CHECK(!urdf.empty());
	const auto infos = hardware_interface::parse_control_resources_from_urdf(urdf);
	CHECK(infos.size() == 1);
	hardware_interface::HardwareInfo info = infos[0];
	CHECK(info.joints.size() == 26);
	// URDF 有效 command 声明 = 配方导出面 (RM 契约: 导出 ⊇ 声明; udp_board 配方链 14/15)
	std::size_t urdf_cmd_declared = 0;
	std::map<std::string, std::size_t> urdf_joint_idx;
	for (std::size_t i = 0; i < info.joints.size(); ++i)
	{
		urdf_joint_idx[info.joints[i].name] = i;
		if (!info.joints[i].command_interfaces.empty())
		{
			++urdf_cmd_declared;
		}
	}
	CHECK(urdf_cmd_declared == (lift_motion ? 15u : 14u));
	// 总线替换为捕获桩 (write 边界 = publish_cmd 留底; 端点/网络不参与)
	info.hardware_parameters["bus"] = "p1_stub";

	unistackbot_robot_system::RobotSystem rs;
	CHECK(rs.on_init(info) == hardware_interface::CallbackReturn::SUCCESS);
	CHECK(g_cap != nullptr && g_cap->node_count_ == 26);
	const rclcpp_lifecycle::State st;
	CHECK(rs.on_configure(st) == hardware_interface::CallbackReturn::SUCCESS);
	CHECK(rs.on_activate(st) == hardware_interface::CallbackReturn::SUCCESS);

	const auto states = rs.export_state_interfaces();
	auto cmds = rs.export_command_interfaces();
	CHECK(states.size() == 26 * 5);   // pos/vel/eff + feedback_valid/feedback_stamp 全 26 关节
	std::map<std::string, std::size_t> sidx;
	std::map<std::string, std::size_t> urdf_ci;   // URDF 声明 command 的关节
	for (std::size_t i = 0; i < states.size(); ++i)
	{
		sidx[states[i].get_prefix_name() + "/" + states[i].get_interface_name()] = i;
	}
	for (const auto & j : info.joints)
	{
		if (!j.command_interfaces.empty())
		{
			urdf_ci[j.name] = 0;
		}
	}
	// 导出集: arms = 14 双臂; arm_lift = 15 (+body_joint); 头/夹爪/轮恒不导出
	std::map<std::string, std::size_t> cidx;
	for (std::size_t i = 0; i < cmds.size(); ++i)
	{
		cidx[cmds[i].get_prefix_name()] = i;
	}
	CHECK(cmds.size() == (lift_motion ? 15u : 14u));
	CHECK(cidx.count("left_shoulder_pitch_joint") == 1);
	CHECK(cidx.count("right_wrist_pitch_joint") == 1);
	CHECK(cidx.count("head_yaw_joint") == 0);
	CHECK(cidx.count("left_gripper_joint") == 0);
	CHECK(cidx.count("right_front_wheel_joint") == 0);
	CHECK(cidx.count("body_joint") == (lift_motion ? 1u : 0u));
	// 同步约束 (RM 契约): 导出 = URDF 有效 command 声明 (子集不满足, 超集拒启)
	for (const auto & entry : cidx)
	{
		CHECK(urdf_ci.count(entry.first) == 1);
	}

	const rclcpp::Time t0(0, 0, RCL_ROS_TIME);
	const rclcpp::Duration dt = rclcpp::Duration::from_seconds(0.002);
	auto writeOnce = [&rs, &t0, &dt]() {
		return rs.write(t0, dt) == hardware_interface::return_type::OK;
	};
	auto cmdAt = [&g_cap](const std::map<std::string, std::size_t> & uidx,
				  const std::string & joint) -> const NodeCommand & {
		return g_cap->last_cmd_[uidx.at(joint)];
	};
	auto bodyMeasured = [&urdf_joint_idx](const std::string & joint) {
		return 0.40 + 0.01 * static_cast<double>(urdf_joint_idx.at(joint));
	};

	// ── write #1 (无反馈): 权限轴转发, 无锚禁用轴 kStop 防"未知零值当目标" ──
	cmds[cidx["left_shoulder_pitch_joint"]].set_value(0.3);
	CHECK(writeOnce() && g_cap->last_cmd_.size() == 26);
	CHECK(cmdAt(urdf_joint_idx, "left_shoulder_pitch_joint").mode == NM::kRun);
	CHECK(cmdAt(urdf_joint_idx, "left_shoulder_pitch_joint").position == 0.3);
	CHECK(cmdAt(urdf_joint_idx, "left_shoulder_pitch_joint").speed == 3.0);   // cruise = URDF max_velocity
	CHECK(cmdAt(urdf_joint_idx, "body_joint").mode == (lift_motion ? NM::kRun : NM::kStop));
	CHECK(cmdAt(urdf_joint_idx, "body_joint").position == 0.0);
	CHECK(cmdAt(urdf_joint_idx, "head_yaw_joint").mode == NM::kStop);
	CHECK(cmdAt(urdf_joint_idx, "right_front_wheel_joint").mode == NM::kStop);

	// ── 喂一次合格反馈 → read: 反馈伴生量 + 命令锚点播种 ──
	CHECK(rs.read(t0, dt) == hardware_interface::return_type::OK);
	CHECK(stateValue(states, sidx, "body_joint", "feedback_valid") == 1.0);
	CHECK(stateValue(states, sidx, "body_joint", "feedback_stamp") == 12345 * 1e-9);
	CHECK(stateValue(states, sidx, "body_joint", "position") == bodyMeasured("body_joint"));

	// ── write #2 (有锚): arm 类禁用轴 = 实测位锚定保持; 腰按配方分策; 轮恒 kStop ──
	CHECK(writeOnce());
	CHECK(cmdAt(urdf_joint_idx, "head_yaw_joint").mode == NM::kRun);
	CHECK(cmdAt(urdf_joint_idx, "head_yaw_joint").position == bodyMeasured("head_yaw_joint"));
	CHECK(cmdAt(urdf_joint_idx, "left_gripper_joint").position == bodyMeasured("left_gripper_joint"));
	CHECK(cmdAt(urdf_joint_idx, "right_front_wheel_joint").mode == NM::kStop);
	if (lift_motion)
	{
		// arm_lift: 腰 = 权限轴 (锚点播种后持实测位; 下条命令经 write 透传)
		CHECK(cmdAt(urdf_joint_idx, "body_joint").mode == NM::kRun);
		CHECK(cmdAt(urdf_joint_idx, "body_joint").position == bodyMeasured("body_joint"));
		cmds[cidx["body_joint"]].set_value(0.3);
		CHECK(writeOnce());
		CHECK(cmdAt(urdf_joint_idx, "body_joint").mode == NM::kRun);
		CHECK(cmdAt(urdf_joint_idx, "body_joint").position == 0.3);   // write() 边界透传证据
		CHECK(cmdAt(urdf_joint_idx, "body_joint").speed == 0.1);     // cruise (米制升降)
	}
	else
	{
		// arms: 腰无命令面 (接口不存在), 锚定存在也不改变 kStop——profile 轴关闭
		CHECK(cmdAt(urdf_joint_idx, "body_joint").mode == NM::kStop);
		CHECK(cmdAt(urdf_joint_idx, "body_joint").position == 0.0);
	}
}
}   // namespace

int main(int argc, char ** argv)
{
	if (argc != 3)
	{
		std::fprintf(stderr, "用法: write_gate_test <arms.urdf> <arm_lift.urdf>\n");
		return 2;
	}
	if (!unistackbot_bus::registerMaster("p1_stub", &makeCapture))
	{
		std::fprintf(stderr, "[FAIL] stub 总线注册失败\n");
		return 2;
	}
	runRecipe(argv[1], "arms", false);
	runRecipe(argv[2], "arm_lift", true);
	if (g_fail != 0)
	{
		std::fprintf(stderr, "write_gate_test: %d 项断言失败\n", g_fail);
		return 1;
	}
	std::printf("write_gate_test: 全部断言通过 (双配方导出集 + write() 逐类门控 + 反馈伴生量)\n");
	return 0;
}
