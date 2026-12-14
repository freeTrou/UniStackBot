#ifndef UNISTACKBOT_ALGORITHM__CONTROL__CONTRACT_VERSION_HPP_
#define UNISTACKBOT_ALGORITHM__CONTROL__CONTRACT_VERSION_HPP_
// ABI v5. Rebuild all binary adapters whenever the contract layout changes.
#include <cstddef>
#include <cstdint>

namespace unistackbot_algorithm
{

inline constexpr std::uint32_t kAlgorithmAbiVersion = 5;
inline constexpr std::uint8_t kChannelMaskPosition = 1u << 0;
inline constexpr std::uint8_t kChannelMaskVelocity = 1u << 1;
inline constexpr std::uint8_t kChannelMaskEffort = 1u << 2;

inline constexpr std::size_t kMaxResourceName  = 48;
inline constexpr std::size_t kMaxNameLen       = 256;

inline constexpr std::size_t kDefaultCommandQueueDepth = 16;
inline constexpr std::size_t kDefaultSafetyResourceGuard = 256;

// ── 域A 调用状态 ──
enum class Status : std::uint8_t
{ kOk = 0, kRejected, kNotReady, kInvalid, kUnsupported, kTimeout, kFault };

// ── 域B 受理拒绝 (ROS API §6 逐值对齐; 21=capacity, d0_r2 勘误 2.3) ──
enum class AdmissionReason : std::uint8_t
{ kNone = 0, kWorkspace = 11, kJointLimit = 12, kSoftStop = 13, kNotAuthorized = 14,
  kIdConflict = 15, kStaleEpoch = 16, kUnsupportedCmd = 17, kInputInvalid = 18,
  kNotReady = 19, kExpired = 20, kCapacity = 21 };

// ── 域C 算法运行态 ──
enum class AlgorithmState : std::uint8_t
{ kReady = 0, kRunning = 1, kStopping = 2, kHolding = 3, kFault = 4 };

// ── 域D 模块计划错误 (原 PlanError 0..5 原值冻结; kController=原枚举实名, 内部 kControl 为别名) ──
enum class PlanError : std::uint8_t
{ kNone = 0, kPlanner = 1, kController = 2, kStopped = 3, kSuperseded = 4, kShutdown = 5 };

// ── 身份/摘要 (全文档唯一表示: C++=字节, ROS=64hex; 转换唯一点=宿主序列化层) ──
struct Uuid   { std::uint8_t bytes[16]; };
struct Digest { std::uint8_t bytes[32]; };

struct EventOut
{
	std::uint8_t  code;
	std::uint8_t  severity;      // 0 info/1 warn/2 error/3 safety (固定枚举)
	std::uint64_t subject_seq;
	char          detail[64];
};

enum class CommandType : std::uint8_t
{ kJointServo = 0, kCartesianServo, kLinearServo, kBodyTwist, kEndEffector, kSetMode,
  kStop, kResume, kJointPlan, kCartesianPlan, kCartesianPlanOffset, kCancelPlan, kDirectReference = 12 };
inline constexpr std::size_t kCommandTypeCount = 13;

enum class FieldKind : std::uint8_t { kPosition = 0, kVelocity, kEffort, kDiscrete, kRaw };

enum class Unit : std::uint8_t
{ kRad = 0, kRadPerS, kNm, kMetre, kMetrePerS, kNewton, kCount, kRawUnit };

enum class OutputClass : std::uint8_t { kNormal = 0, kBraking = 1, kHolding = 2 };

}  // namespace unistackbot_algorithm
#endif  // UNISTACKBOT_ALGORITHM__CONTROL__CONTRACT_VERSION_HPP_
