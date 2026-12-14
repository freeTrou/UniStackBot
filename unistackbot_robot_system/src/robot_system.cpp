#include "unistackbot_robot_system/robot_system.hpp"

#include <algorithm>
#include <chrono>
#include <charconv>
#include <cmath>
#include <thread>
#include <map>
#include <unordered_set>

#include <yaml-cpp/yaml.h>

#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/logging.hpp"
#include "unistackbot_bus/master_factory.hpp"
#include "unistackbot_statemachine/neutral_state.hpp"
#include "unistackbot_udp_board/udp_master.hpp"
#include "unistackbot_serial/serial_master.hpp"
#include "unistackbot_canfd/canfd_master.hpp"

namespace unistackbot_robot_system
{

static auto & logger() { static auto lg = rclcpp::get_logger("robot_system"); return lg; }

void RobotSystem::registerKnownBuses()
{
	// 组合根注册表 (加总线 = 加一行; 各包自注册幂等)
	static const bool done = []() {
		(void)unistackbot_udp_board::UdpMaster::registerToMasterFactory();
		(void)unistackbot_serial::registerToMasterFactory();
		(void)unistackbot_canfd::registerToMasterFactory();
		return true;
	}();
	(void)done;
}

namespace
{
bool readNumber(const std::unordered_map<std::string, std::string> & params,
	const char * key, double & value)
{
	const auto it = params.find(key);
	if (it == params.end()) return true;
	const auto & text = it->second;
	const auto end = text.data() + text.size();
	const auto result = std::from_chars(text.data(), end, value);
	if (result.ec == std::errc{} && result.ptr == end && std::isfinite(value)) return true;
	RCLCPP_ERROR(logger(), "invalid %s=%s", key, text.c_str());
	return false;
}
}  // namespace

hardware_interface::CallbackReturn RobotSystem::on_init(const hardware_interface::HardwareInfo & info)
{
	if (hardware_interface::SystemInterface::on_init(info) != hardware_interface::CallbackReturn::SUCCESS)
	{
		return hardware_interface::CallbackReturn::ERROR;
	}
	const auto & params = info_.hardware_parameters;
	auto it = params.find("bus");
	if (it == params.end() || it->second.empty())
	{
		RCLCPP_ERROR(logger(), "robot_system: 缺 <param name=\"bus\"> (总线名 = createMaster 工厂 key)");
		return hardware_interface::CallbackReturn::ERROR;
	}
	bus_name_ = it->second;
	const auto & bus = bus_name_;
	const auto flag = params.find("export_bus_state");
	if (flag != params.end() && flag->second != "true" && flag->second != "false") {
		RCLCPP_ERROR(logger(), "export_bus_state must be true or false");
		return hardware_interface::CallbackReturn::ERROR;
	}
	export_bus_state_ = flag != params.end() && flag->second == "true";
	it = params.find("endpoint");
	if (it == params.end() || it->second.empty())
	{
		RCLCPP_ERROR(logger(), "robot_system: 缺 <param name=\"endpoint\"> (格式由总线解释)");
		return hardware_interface::CallbackReturn::ERROR;
	}
	using namespace unistackbot_bus;
	using hardware_interface::CallbackReturn;
	RawBusSpec raw;
	raw.bus = bus;
	raw.endpoint = params.at("endpoint");
	raw.bus_params = params;
	wait_ready_s_ = 0;
	if (!readNumber(params, "rate_hz", raw.rate_hz) || raw.rate_hz <= 0 ||
		!readNumber(params, "wait_ready_s", wait_ready_s_) || wait_ready_s_ < 0)
		return CallbackReturn::ERROR;
	if (params.count("protocol")) raw.protocol = params.at("protocol");
	if (params.count("statemachine")) raw.statemachine = params.at("statemachine");
	for (const auto & joint : info_.joints) raw.joints.push_back({joint.name, joint.parameters});

	std::unordered_set<std::string> names;
	for (const auto & joint : raw.joints) names.insert(joint.name);
	for (const auto & sensor : info_.sensors) {
		if (sensor.name.empty() || !names.insert(sensor.name).second) {
			RCLCPP_ERROR(logger(), "robot_system: empty or duplicate sensor name '%s'", sensor.name.c_str());
			return CallbackReturn::ERROR;
		}
		RawSensorSpec spec{sensor.name, {}, sensor.parameters};
		for (const auto & iface : sensor.state_interfaces) {
			const auto & name = iface.name;
			if (name == "feedback_valid" || name == "feedback_stamp") continue;
			auto & channels = spec.state_interfaces;
			if (name.empty() || std::find(channels.begin(), channels.end(), name) != channels.end() ||
				(export_bus_state_ && sensor.name == bus && name == "bus_state")) {
				RCLCPP_ERROR(logger(), "robot_system: invalid sensor interface %s/%s", sensor.name.c_str(), name.c_str());
				return CallbackReturn::ERROR;
			}
			channels.push_back(name);
		}
		if (spec.state_interfaces.empty()) {
			RCLCPP_ERROR(logger(), "robot_system: sensor '%s' has no data interfaces", sensor.name.c_str());
			return CallbackReturn::ERROR;
		}
		raw.sensors.push_back(std::move(spec));
	}

	registerKnownBuses();
	auto configure = findBusConfigurator(bus);
	if (!configure) configure = defaultConfigureBus;
	ResolvedBusTopology topology;
	std::string error;
	if (!configure(raw, topology, error)) {
		RCLCPP_ERROR(logger(), "robot_system: %s configuration failed: %s", bus.c_str(), error.c_str());
		return CallbackReturn::ERROR;
	}
	const auto & cfg = topology.config;
	const auto n = cfg.nodes.size();
	if (!n || topology.physical_names.size() != n || topology.disabled_policy.size() != n ||
		topology.logical_to_physical.size() != raw.joints.size()) {
		RCLCPP_ERROR(logger(), "robot_system: invalid topology dimensions");
		return CallbackReturn::ERROR;
	}
	joint_names_ = std::move(topology.physical_names);
	logical_phys_ = std::move(topology.logical_to_physical);
	disabled_policy_ = std::move(topology.disabled_policy);
	node_ids_.clear();
	for (const auto & node : cfg.nodes) node_ids_.push_back(node.id);

	// 权限仅授予逻辑关节，物理库存不能扩大允许集。
	std::vector<std::string> profile_allow;
	std::string profile_name;
	bool profile_authoritative = false;
	const std::string topology_path =
		(it = params.find("topology_file")) != params.end() ? it->second : "";
	if ((it = params.find("motion_profile_file")) != params.end() && !it->second.empty())
	{
		const std::string pf = it->second;
		try
		{
			const YAML::Node prof = YAML::LoadFile(pf);
			profile_name = prof["profile"] ? prof["profile"].as<std::string>() : "";
			// D2-R2: profile 以**组名**引用 topology 定义的组 (schema profile/1)
			if (!prof["motion_allow"] || !prof["motion_allow"]["groups"])
			{
				RCLCPP_ERROR(logger(), "robot_system: profile '%s' 缺 motion_allow.groups——拒启", pf.c_str());
				return hardware_interface::CallbackReturn::ERROR;
			}
			// topology_file 必填 (组定义权威): 缺文件/缺组 = 拒启 (反向校验, 总线启动前)
			if (topology_path.empty())
			{
				RCLCPP_ERROR(logger(), "robot_system: 缺 topology_file (profile 组名引用的组定义权威)——拒启");
				return hardware_interface::CallbackReturn::ERROR;
			}
			const YAML::Node topo = YAML::LoadFile(topology_path);
			if (!topo["groups"])
			{
				RCLCPP_ERROR(logger(), "robot_system: topology '%s' 缺 groups——拒启", topology_path.c_str());
				return hardware_interface::CallbackReturn::ERROR;
			}
			std::map<std::string, std::vector<std::string>> groups;
			for (const auto & g : topo["groups"])
			{
				std::vector<std::string> js;
				for (const auto & jn : g.second["joints"])
				{
					js.push_back(jn.as<std::string>());
				}
				groups[g.first.as<std::string>()] = js;
			}
			// 展开 profile 引用的组 → 允许集; 未知组名 = 拒启 (反向校验 ①)
			for (const auto & gn : prof["motion_allow"]["groups"])
			{
				const std::string name = gn.as<std::string>();
				const auto itg = groups.find(name);
				if (itg == groups.end())
				{
					RCLCPP_ERROR(logger(), "robot_system: profile 引用未知组 '%s' (topology 未定义)——拒启", name.c_str());
					return hardware_interface::CallbackReturn::ERROR;
				}
				for (const auto & jn : itg->second)
				{
					profile_allow.push_back(jn);
				}
			}
			if (profile_allow.empty())
			{
				RCLCPP_ERROR(logger(), "robot_system: profile '%s' 允许集为空——拒启", pf.c_str());
				return hardware_interface::CallbackReturn::ERROR;
			}
			profile_authoritative = true;
		}
		catch (const YAML::Exception & e)
		{
			RCLCPP_ERROR(logger(), "robot_system: profile/topology '%s' 解析失败 (%s)——拒启", pf.c_str(), e.what());
			return hardware_interface::CallbackReturn::ERROR;
		}
	}

	if (!profile_authoritative) {
		if (!params.count("allow_legacy_motion_params") || params.at("allow_legacy_motion_params") != "true") {
			RCLCPP_ERROR(logger(), "robot_system: 缺 motion_profile_file 且未显式启用 allow_legacy_motion_params");
			return CallbackReturn::ERROR;
		}
		RCLCPP_WARN(logger(), "robot_system: 旧 URDF 权限源 (allow_legacy_motion_params=true)");
	}

	logical_names_.clear();
	std::vector<bool> mapped(n, false);
	motion_.assign(n, false);
	anchor_ok_.assign(n, false);
	seeded_.assign(n, false);
	has_cmd_pos_.assign(n, false);
	has_cmd_vel_.assign(n, false);
	has_cmd_eff_.assign(n, false);
	cruise_.assign(n, 0.0);
	default_kp_.assign(n, 0.0);
	default_kd_.assign(n, 0.0);
	std::size_t motion_count = 0;
	for (std::size_t i = 0; i < raw.joints.size(); ++i) {
		const auto & joint = raw.joints[i];
		const auto p = logical_phys_[i];
		if (p >= n || mapped[p] ||
			std::find(logical_names_.begin(), logical_names_.end(), joint.name) != logical_names_.end()) {
			RCLCPP_ERROR(logger(), "robot_system: invalid mapping for %s", joint.name.c_str());
			return CallbackReturn::ERROR;
		}
		mapped[p] = true;
		logical_names_.push_back(joint.name);
		for (const auto & channel : info_.joints[i].command_interfaces) {
			const auto & name = channel.name;
			if (name == "position" && !has_cmd_pos_[p]) has_cmd_pos_[p] = true;
			else if (name == "velocity" && !has_cmd_vel_[p]) has_cmd_vel_[p] = true;
			else if (name == "effort" && !has_cmd_eff_[p]) has_cmd_eff_[p] = true;
			else {
				RCLCPP_ERROR(logger(), "robot_system: unknown or duplicate command %s/%s",
					joint.name.c_str(), name.c_str());
				return CallbackReturn::ERROR;
			}
		}
		if (!readNumber(joint.params, "max_velocity", cruise_[p]) ||
			!readNumber(joint.params, "kp", default_kp_[p]) ||
			!readNumber(joint.params, "kd", default_kd_[p])) return CallbackReturn::ERROR;
		if (!parseDisabledPolicy(joint, disabled_policy_[p], error)) {
			RCLCPP_ERROR(logger(), "%s", error.c_str());
			return CallbackReturn::ERROR;
		}
		const bool allowed = profile_authoritative ?
			std::find(profile_allow.begin(), profile_allow.end(), joint.name) != profile_allow.end() :
			joint.params.count("motion") && joint.params.at("motion") == "true";
		motion_[p] = allowed && !info_.joints[i].command_interfaces.empty();
		if (motion_[p]) ++motion_count;
	}
	for (const auto & name : profile_allow) {
		if (std::find(logical_names_.begin(), logical_names_.end(), name) == logical_names_.end()) {
			RCLCPP_ERROR(logger(), "robot_system: 允许集关节 '%s' 不在 URDF ros2_control 声明中", name.c_str());
			return CallbackReturn::ERROR;
		}
	}
	cmd_pos_.assign(n, 0.0);
	cmd_vel_.assign(n, 0.0);
	cmd_eff_.assign(n, 0.0);
	state_pos_.assign(n, 0.0);
	state_vel_.assign(n, 0.0);
	state_eff_.assign(n, 0.0);
	cmd_tx_.assign(n, unistackbot_protocol::NodeCommand{});
	snap_.assign(n, NodeSnapshot{});
	sensors_ = std::move(raw.sensors);
	sensor_snap_.assign(sensors_.size(), SensorSnapshot{});
	sensor_values_.resize(sensors_.size());
	sensor_valid_.assign(sensors_.size(), 0.0);
	sensor_stamp_.assign(sensors_.size(), 0.0);
	for (std::size_t k = 0; k < sensors_.size(); ++k) {
		const auto width = sensors_[k].state_interfaces.size();
		sensor_snap_[k].values.assign(width, 0.0);
		sensor_values_[k].assign(width, 0.0);
	}
	valid_.assign(n, 0.0);
	stamp_.assign(n, 0.0);
	master_ = unistackbot_bus::createMaster(bus);
	if (!master_)
	{
		RCLCPP_ERROR(logger(), "robot_system: createMaster('%s') 失败 (未注册的总线名)", bus.c_str());
		return hardware_interface::CallbackReturn::ERROR;
	}
	if (!master_->start(cfg))
	{
		RCLCPP_ERROR(logger(), "robot_system: 总线 '%s' start 拒绝 (endpoint=%s, %zu 节点)",
			bus.c_str(), cfg.endpoint.c_str(), n);
		master_.reset();
		return hardware_interface::CallbackReturn::ERROR;
	}
	if (profile_authoritative)
	{
		// D2 装配证据行: 允许集逐名 (可追溯; 数量≠覆盖证明)
		std::string allow_list;
		for (std::size_t i = 0; i < joint_names_.size(); ++i)
		{
			if (motion_[i])
			{
				allow_list += (allow_list.empty() ? "" : ",") + joint_names_[i];
			}
		}
		RCLCPP_INFO(logger(), "robot_system: profile '%s' 权威, 允许集 (%zu 轴): [%s]",
			profile_name.c_str(), motion_count, allow_list.c_str());
	}
	RCLCPP_INFO(logger(), "robot_system: 总线 '%s' 启动 (%zu 节点, 运动权限 %zu 轴, %s @%.0fHz)",
		bus.c_str(), n, motion_count, cfg.endpoint.c_str(), cfg.rate_hz);
	return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn RobotSystem::on_configure(const rclcpp_lifecycle::State &)
{
	bus_state_value_ = 0.0;
	for (auto & row : sensor_values_) std::fill(row.begin(), row.end(), 0.0);
	std::fill(sensor_valid_.begin(), sensor_valid_.end(), 0.0);
	std::fill(sensor_stamp_.begin(), sensor_stamp_.end(), 0.0);
	// A批 R1: 重新 configure 清旧锚点/播种授权——首份有效快照重新播种前不发任何目标
	for (auto * values : {&cmd_pos_, &cmd_vel_, &cmd_eff_, &state_pos_, &state_vel_, &state_eff_, &valid_, &stamp_})
		std::fill(values->begin(), values->end(), 0.0);
	std::fill(anchor_ok_.begin(), anchor_ok_.end(), false);
	std::fill(seeded_.begin(), seeded_.end(), false);
	return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn RobotSystem::on_activate(const rclcpp_lifecycle::State &)
{
	// 激活 = 走总线接口 (2026-11-02 用户纠偏): 等就绪用 state() (总线状态机持有 kNeverSeen
	// → 首帧语义, 不自写探测循环), 使能走 enable() 意图 (协议语义住安全机)。
	// wait_ready_s > 0 时: 等 state() 离开 kUnknown (首帧已喂状态机) → 逐节点发使能意图。
	// 超时 = 板未上电/endpoint 不通, 拒激活 (诚实失败, 重试即活)。0 = 不等 (kinematic)。
	if (wait_ready_s_ > 0.0 && master_)
	{
		RCLCPP_INFO(logger(), "robot_system: 等总线就绪 (上限 %.1fs)...", wait_ready_s_);
		const auto deadline = std::chrono::steady_clock::now() +
			std::chrono::duration<double>(wait_ready_s_);
		while (std::chrono::steady_clock::now() < deadline)
		{
			if (master_->state() != unistackbot_statemachine::NeutralState::kUnknown)
			{
				break;
			}
			std::this_thread::sleep_for(std::chrono::milliseconds(5));
		}
		if (master_->state() == unistackbot_statemachine::NeutralState::kUnknown)
		{
			RCLCPP_ERROR(logger(),
				"robot_system: %.1fs 内总线未就绪 (板未上电/endpoint 不通), 拒激活", wait_ready_s_);
			return hardware_interface::CallbackReturn::ERROR;
		}
		for (const auto id : node_ids_)
		{
			master_->enable(id);   // 意图请求: 安全机守卫 (READY 才受), 泵下一拍发协议使能帧
		}
		RCLCPP_INFO(logger(), "robot_system: 总线就绪, %zu 节点使能意图已发, 激活",
			joint_names_.size());
		return hardware_interface::CallbackReturn::SUCCESS;
	}
	RCLCPP_INFO(logger(), "robot_system: 激活");
	return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn RobotSystem::on_deactivate(const rclcpp_lifecycle::State &)
{
	// 断使能意图 (与 on_activate 的 enable 对称; MasterBase 契约: 泵经安全机守卫下一拍发协议
	// 断能帧)。语义警示: 断能 = 无保持力, 无刹车关节会掉——
	// ros2_control deactivate 本义即"停止控制", 这是正确的安全默认。
	if (master_)
	{
		for (const auto id : node_ids_)
		{
			master_->disable(id);
		}
	}
	RCLCPP_INFO(logger(), "robot_system: 去激活 (%zu 节点断使能意图已发)", joint_names_.size());
	return hardware_interface::CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> RobotSystem::export_state_interfaces()
{
	// D3-B: 导出面 = 逻辑关节 (URDF 声明序); 缺省模式 logical_phys_ = 恒等, 与旧版一致。
	// 指针定址到物理槽位存储 (反馈随物理帧走, 逻辑装配只决定公开面)。
	std::vector<hardware_interface::StateInterface> interfaces;
	for (std::size_t i = 0; i < logical_names_.size(); ++i)
	{
		const std::size_t p = logical_phys_[i];
		interfaces.emplace_back(logical_names_[i], "position", &state_pos_[p]);
		interfaces.emplace_back(logical_names_[i], "velocity", &state_vel_[p]);
		interfaces.emplace_back(logical_names_[i], "effort", &state_eff_[p]);
		// D2 反馈健康接缝: valid 伴生状态接口 (1=最新合格反馈, 0=失鲜/未发布;
		// 数值旧值保留不冒充; JSB/EEB 消费为后续批)
		interfaces.emplace_back(logical_names_[i], "feedback_valid", &valid_[p]);
		interfaces.emplace_back(logical_names_[i], "feedback_stamp", &stamp_[p]);
	}
	if (export_bus_state_) interfaces.emplace_back(bus_name_, "bus_state", &bus_state_value_);
	for (std::size_t k = 0; k < sensors_.size(); ++k) {
		const auto & sensor = sensors_[k];
		for (std::size_t m = 0; m < sensor.state_interfaces.size(); ++m)
			interfaces.emplace_back(sensor.name, sensor.state_interfaces[m], &sensor_values_[k][m]);
		interfaces.emplace_back(sensor.name, "feedback_valid", &sensor_valid_[k]);
		interfaces.emplace_back(sensor.name, "feedback_stamp", &sensor_stamp_[k]);
	}
	return interfaces;
}

std::vector<hardware_interface::CommandInterface> RobotSystem::export_command_interfaces()
{
	// 命令面 = 逻辑关节声明了 command_interface 且有运动权限 (state-only 轮系不导出;
	// motion 裁剪在 write() 门控——接口存在 ≠ 可运动)。
	// D3-B: 逻辑序遍历, 指针定址物理槽位; 缺省模式与旧版逐位一致。
	std::vector<hardware_interface::CommandInterface> interfaces;
	for (std::size_t i = 0; i < logical_names_.size() && i < info_.joints.size(); ++i)
	{
		const std::size_t p = logical_phys_[i];
		if (!motion_[p]) continue;
		for (const auto & channel : info_.joints[i].command_interfaces) {
			auto * value = channel.name == "position" ? &cmd_pos_[p] :
				channel.name == "velocity" ? &cmd_vel_[p] : &cmd_eff_[p];
			interfaces.emplace_back(logical_names_[i], channel.name, value);
		}
	}
	return interfaces;
}

hardware_interface::return_type RobotSystem::read(const rclcpp::Time &, const rclcpp::Duration &)
{
	// The master may change state even when no new joint snapshot arrives.
	if (export_bus_state_ && master_) bus_state_value_ = static_cast<double>(master_->state());
	// Sensor updates can arrive between joint snapshots.
	if (master_ && !sensors_.empty() && master_->take_sensors(sensor_snap_)) {
		for (std::size_t k = 0; k < sensors_.size(); ++k) {
			if (k >= sensor_snap_.size() || !sensor_snap_[k].valid ||
				sensor_snap_[k].values.size() != sensor_values_[k].size()) {
				sensor_valid_[k] = 0.0;
				continue;
			}
			const auto & sample = sensor_snap_[k];
			std::copy(sample.values.begin(), sample.values.end(), sensor_values_[k].begin());
			sensor_stamp_[k] = static_cast<double>(sample.stamp_ns) * 1e-9;
			sensor_valid_[k] = 1.0;
		}
	}
	if (!master_ || !master_->take_state(snap_))
	{
		return hardware_interface::return_type::OK;   // 无新快照, 状态保持
	}
	for (std::size_t i = 0; i < joint_names_.size() && i < snap_.size(); ++i)
	{
		// 反馈新鲜度 (A批 R2): valid=false (从未见过合格反馈/失鲜撤销) 时不采——
		// 历史数值保留供诊断, 不冒充当前观测
		if (!snap_[i].valid)
		{
			valid_[i] = 0.0;   // D2 反馈健康接缝: 失鲜/未发布 → 伴生接口显式 0 (旧值不冒充)
			continue;
		}
		valid_[i] = 1.0;
		stamp_[i] = static_cast<double>(snap_[i].stamp_ns) * 1e-9;   // 源时间 (单调秒; D2 主任务)
		state_pos_[i] = snap_[i].fb.position;
		state_vel_[i] = snap_[i].fb.speed;
		state_eff_[i] = snap_[i].fb.tau;
		anchor_ok_[i] = true;
		// A批 R1: 首份有效快照播种命令锚点 = 实测位——控制器接管前, write() 发的
		// 是"保持当前位"而非默认零目标 (非零初始姿态/腰高不回零; 重 configure 后重播)
		if (!seeded_[i])
		{
			if (has_cmd_pos_[i]) cmd_pos_[i] = state_pos_[i];
			cmd_vel_[i] = 0.0;
			cmd_eff_[i] = 0.0;
			seeded_[i] = true;
		}
	}
	return hardware_interface::return_type::OK;
}

hardware_interface::return_type RobotSystem::write(const rclcpp::Time &, const rclcpp::Duration &)
{
	if (!master_)
	{
		return hardware_interface::return_type::ERROR;
	}
	for (std::size_t i = 0; i < cmd_tx_.size(); ++i)
	{
		auto & cmd = cmd_tx_[i];
		cmd = {};  // 默认 kStop，清除全部载荷。
		if (motion_[i]) {
			cmd.mode = unistackbot_protocol::NodeMode::kRun;
			cmd.position = has_cmd_pos_[i] ? cmd_pos_[i] : (anchor_ok_[i] ? state_pos_[i] : 0.0);
			cmd.speed = has_cmd_vel_[i] ? cmd_vel_[i] : cruise_[i];
			cmd.tau = has_cmd_eff_[i] ? cmd_eff_[i] : 0.0;
			cmd.kp = default_kp_[i];
			cmd.kd = default_kd_[i];
		} else if (disabled_policy_[i] == unistackbot_bus::DisabledHoldPolicy::kHoldPosition && anchor_ok_[i]) {
			cmd.mode = unistackbot_protocol::NodeMode::kRun;
			cmd.position = state_pos_[i];
		}
	}
	master_->publish_cmd(cmd_tx_);
	return hardware_interface::return_type::OK;
}

}  // namespace unistackbot_robot_system

PLUGINLIB_EXPORT_CLASS(unistackbot_robot_system::RobotSystem, hardware_interface::SystemInterface)
