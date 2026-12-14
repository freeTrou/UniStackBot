#ifndef UNISTACKBOT_ALGORITHM__CONTROL__TYPES_HPP_
#define UNISTACKBOT_ALGORITHM__CONTROL__TYPES_HPP_
/*
 * 契约载荷类型 (D1-A 候选; D0-R2 收口勘误版语义)
 * RT 载荷 (ObservationView/AlgorithmCommand/CycleInput/CycleOutput) 固定布局平凡可复制;
 * 非 RT 配置对象允许指针/定容数组, 不引入 std 容器 (保持头零依赖+平凡布局可审计)。
 */
#include <type_traits>

#include "unistackbot_algorithm/control/contract_version.hpp"

namespace unistackbot_algorithm
{

// Views borrow storage. Input views are valid only during the call. Capability
// views returned by configure remain valid until the plugin is deactivated.
template<class T>
struct Span
{
	const T * data = nullptr;
	std::size_t count = 0;
	const T & operator[](std::size_t i) const noexcept { return data[i]; }
};

template<class T>
struct MutableSpan
{
	T * data = nullptr;
	std::size_t count = 0;
	std::size_t capacity = 0;
	T & operator[](std::size_t i) const noexcept { return data[i]; }
};

using ResourceName = char[kMaxResourceName];

// ── 绑定终表 (配置期定序; optional/必需分层——d0_r2 勘误: optional+unsupported 合法) ──
struct ObservationBinding
{
	ResourceName interface_name;
	ResourceName resource;
	FieldKind    kind;
	Unit         unit;
	std::uint16_t source_id;
	bool         required_for_anchor;
	bool         optional;
};

struct EndEffectorBinding
{
	ResourceName frame;
	ResourceName reference_frame;
	std::uint16_t discrete_element_count;   // 离散组维度 (六通道手=6; 连续末端=0)
};

// ── 观测 (RT) ──
struct ObservationField
{
	double       value;
	bool         valid;
	bool         supported;     // d0_r2 勘误: 硬件能力位——optional 不支持 ≠ 暂时失效
	std::uint64_t stamp_ns;
	std::uint64_t sample_id;    // 来源侧全宽计数 (不回绕)
};

struct ObservationView
{
	std::uint16_t schema_minor;
	Span<ObservationField> fields;
	std::uint64_t snapshot_id;
	std::uint16_t freshest_source_id;
	std::uint64_t freshest_sample_id;
	std::int64_t  max_source_skew_ns;
	std::uint8_t  clock_domain_id;
	Digest       config_digest;
	bool         anchor_valid;
};

// ── 输出 ──
struct InterfaceReference
{
	std::size_t resource_index;
	std::uint8_t  channel;      // 0 pos/1 vel/2 eff/3 discrete_group
	std::uint16_t element;      // channel=3 组内序
	double       value;
	bool         feedforward;
};

// ── 命令 (RT) ──
struct EndEffectorTarget
{
	std::size_t end_effector_index;
	double       position[3];
	double       quaternion[4];
};

struct EndEffectorOffset
{
	std::size_t end_effector_index;
	double       xyz[3];
	double       rpy[3];
};

struct AlgorithmCommand
{
	CommandType  type;
	Uuid         request_id;
	Uuid         session_id;
	std::uint64_t source_sequence;
	std::uint64_t mode_epoch;
	std::int64_t  generated_ns;
	std::uint8_t  clock_domain_id;
	std::uint64_t valid_for_ns;    // 0 = 拒绝 (kInputInvalid); TTL 显式
	Span<ResourceName> joint_targets;
	Span<double> values;
	Span<InterfaceReference> direct_refs;
	Span<EndEffectorTarget> ee_targets;
	Span<EndEffectorOffset> ee_offsets;
	bool         tcp_frame;        // 偏移参考系语义; 转换唯一时点=适配器
	double       linear[3];        // LinearServo: values[0]=绝对高度承接 setBody
	double       twist[6];
	double       speed_rate;
	std::uint8_t mode;
	double       plan_duration_s;
	Uuid         cancel_target;    // kCancelPlan
};

// ── 受理 ──
enum class AdmissionKind : std::uint8_t { kQueued = 0, kAccepted, kRejected };

struct Admission
{
	AdmissionKind kind;
	AdmissionReason reason;
	std::uint64_t module_sequence;   // 仅计划类 Accepted 非 0
	bool         clears_receipt;
};

// ── 周期 ──
struct CycleInput
{
	ObservationView observation;
	double       actual_dt_s;
	std::uint64_t mode_epoch;
	Digest       config_digest;
	std::uint64_t step_deadline_ns;
	std::uint64_t stop_transaction_id;   // 非 0 = 停止事务进行中
};

// ── 计划终态端口 (d0_r2 勘误 2.2: 同步入账——同一执行线程 step 返回后先全部入账,
//    再进下一次插件调用; 不经可覆盖的最新值通道; 受理计划前预留终态容量) ──
struct PlanResultDelivery
{
	bool         valid;
	Uuid         request_id;
	std::uint64_t module_sequence;
	PlanError    error_code;          // ROS 侧映射 core 实名字段 error
	std::uint8_t reject_code;         // 原 0..3
	bool         finished;
	bool         reference_finished;
	bool         target_reached;
};

struct CycleOutput
{
	MutableSpan<InterfaceReference> refs;
	std::uint64_t reference_sequence;
	std::uint64_t used_snapshot_id;
	std::uint64_t used_freshest_sample_id;
	std::int64_t  generated_ns;
	std::uint64_t valid_for_ns;
	AlgorithmState state;
	// 输出信封 (S2): 主站按字段门控; 迟到旧事务 brake_complete 不采纳
	std::uint64_t stop_transaction_id_echo;
	std::uint64_t output_epoch;
	OutputClass  output_class;
	bool         brake_complete;
	MutableSpan<PlanResultDelivery> plan_results;
	MutableSpan<EventOut> events;
};

enum class StepResult : std::uint8_t
{ kNewReference = 0, kNoNewReference, kInputInvalid, kFault };

// ── 生命周期 ──
struct DeactivateRequest { char reason[64]; std::uint64_t phase_deadline_ns; bool allow_brake; };
struct DeactivateResult
{ Status code; char detail[128]; bool threads_stopped; bool brake_state_reported; };
struct ActivateResult { Status code; char reason[128]; bool module_initialized; };

// ── 配置与能力 (非 RT) ──
struct AlgorithmConfig
{
	std::uint32_t abi_version;      // 宿主写入, 插件校验相等
	Span<ResourceName> command_resources;
	Span<std::uint8_t> command_channel_masks;  // one per unique resource
	Span<EndEffectorBinding> end_effectors;
	Span<ObservationBinding> observation_bindings;
	double       dt_s;
	char         model_path[kMaxNameLen];
	char         private_config_path[kMaxNameLen];
	Digest       config_digest;
};

struct AtomicGroup { Span<ResourceName> resources; bool splittable; };

struct AlgorithmCapabilities
{
	std::uint16_t semantic_version;
	bool         supports[kCommandTypeCount];
	Span<AtomicGroup> atomic_groups;
	bool         frozen_non_commanded_joints;
	Span<ResourceName> observation_dependencies;
	double       min_dt_s;
	double       max_dt_s;
	bool         produces_reference_sequence;
	std::uint32_t max_plan_horizon_steps;
	bool rt_safe = false;
};

struct ConfigureResult { Status code; char reason[128]; AlgorithmCapabilities capabilities; };

static_assert(std::is_standard_layout_v<ObservationBinding> && std::is_trivially_copyable_v<ObservationBinding>);
static_assert(std::is_standard_layout_v<AlgorithmCapabilities> && std::is_trivially_copyable_v<AlgorithmCapabilities>);
static_assert(std::is_standard_layout_v<CycleInput> && std::is_trivially_copyable_v<CycleInput>);
static_assert(std::is_standard_layout_v<InterfaceReference> && std::is_trivially_copyable_v<InterfaceReference>);
static_assert(std::is_standard_layout_v<Span<double>> && std::is_trivially_copyable_v<Span<double>>);
static_assert(std::is_standard_layout_v<MutableSpan<double>> && std::is_trivially_copyable_v<MutableSpan<double>>);
static_assert(std::is_standard_layout_v<ObservationView> && std::is_trivially_copyable_v<ObservationView>);
static_assert(std::is_standard_layout_v<CycleOutput> && std::is_trivially_copyable_v<CycleOutput>);
static_assert(std::is_standard_layout_v<AlgorithmCommand> && std::is_trivially_copyable_v<AlgorithmCommand>);
static_assert(std::is_standard_layout_v<AlgorithmConfig> && std::is_trivially_copyable_v<AlgorithmConfig>);
static_assert(std::is_standard_layout_v<ConfigureResult> && std::is_trivially_copyable_v<ConfigureResult>);

}  // namespace unistackbot_algorithm
#endif  // UNISTACKBOT_ALGORITHM__CONTROL__TYPES_HPP_
