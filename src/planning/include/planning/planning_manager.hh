#pragma once

#include "planning/joint_state.hh"

#include <functional>
#include <cstdint>
#include <optional>
#include <string>
#include <string_view>

namespace planning {

bool motionRequiresStop(bool motion_active, std::string_view pending_action,
                        std::string_view motion_status);

struct SearchMotionContext {
    std::string status;
    bool active;
    bool command_pending;
    bool owns_stop;
};

std::optional<std::string_view> graphSearchContextIssue(
    bool recovery_or_fault, bool target_matches, const std::optional<JointState>& measured,
    const JointState& start, const SearchMotionContext& motion,
    const std::function<bool()>& feedback_ready, const std::function<bool()>& obstacles_ready,
    const std::function<bool()>& human_ready);

std::optional<std::string_view> rrtAdmissionIssue(
    std::string_view planner_mode, bool fallback_enabled, bool execute_path, bool has_attempt,
    bool fault, bool recovery_active, const SearchMotionContext& motion,
    const std::function<bool()>& human_ready, const std::function<bool()>& feedback_ready,
    const std::function<bool()>& obstacles_ready);

enum class MotionResponse {
    Ignore, AwaitFailureReason, Error, StopAcknowledged, ExternalStop,
    Released, ExecutionStarted, ExecutionCompleted,
};

MotionResponse classifyMotionResponse(std::string_view status, std::string_view pending_action,
                                      std::string_view failure_reason, bool motion_active);

// Track the Motion handshake independently of ROS transport and route selection.
class MotionExecutionState {
public:
    void recordCommand(const std::string& action, double now_s);
    MotionResponse receiveStatus(const std::optional<std::string>& status,
                                 std::string_view failure_reason);
    bool stopRequired() const;

    std::optional<std::string> motion_status;
    std::optional<std::string> pending_action;
    std::optional<double> pending_since;
    bool motion_active = false;
    bool stop_owned = false;
    bool path_sent = false;

private:
    void clearCommand();
};

enum class TargetChange { Unchanged, Changed, ResumeAfterFault };

class PlanningRuntimeState : public MotionExecutionState {
public:
    using Target = std::array<double, 3>;

    TargetChange setTarget(const Target& base, const Target& world,
                           std::string_view failure_reason,
                           const std::function<void(const Target&)>& update_obstacle);

    std::optional<Target> target_base;
    std::int64_t target_generation = 0;
    bool fault = false;
    bool recovery_pending = false;
    bool recovery_attempted = false;
    bool resume_after_fault = false;
    std::optional<double> awaiting_failure_reason_since;

    // Runtime configuration, separate from any ROS parameter representation.
    double command_timeout = 2.;
    double feedback_timeout = 1.;
    double obstacle_timeout = 1.;
    double recovery_settle_time = .5;
    double recovery_stability_tolerance = .01;
    bool execute_path = false;
    bool simulation_only_ignore_unknown = false;

    // Human guards remain active independently of the selected search method.
    std::string human_status = "UNKNOWN";
    std::string human_reason = "NO_DATA";
    std::optional<double> human_empty_until;
    bool human_avoidance_enabled = false;
    bool human_observed_since_empty = false;
    bool human_validation_pending = false;
    bool obstacle_validation_pending = false;
    bool human_paused_execution = false;
    bool human_replan_blocked = false;
    bool human_margin_recovery_enabled = false;
    bool human_margin_recovery_active = false;
    bool human_margin_waiting_for_data = false;
    std::string human_path_validation_reason = "NONE";

    // Recovery and fallback ownership are part of the same Motion lifecycle.
    bool safe_recovery_active = false;
    bool safe_recovery_attempted = false;
    bool safe_position_active = false;
    bool recovery_blocked = false;
    bool planning_required = true;
    bool rrt_fallback_enabled = false;
    bool rrt_fallback_pending = false;
    bool rrt_session_repair_enabled = false;
    bool rrt_path_rejected = false;
    std::optional<std::int64_t> safe_recovery_revision;
    std::optional<std::string> path_source;
    std::optional<std::string> rrt_block_reason;
    std::string rrt_last_reason = "NOT_TRIED";
    double rrt_retry_not_before = 0.;

    // Receipt times use a monotonic clock; ROS stamps are handled by input adapters.
    std::optional<double> feedback_time;
    std::optional<double> obstacle_time;
    bool obstacles_ready = false;
    std::string status = "WAITING_FOR_FEEDBACK";
    std::string failure_reason = "NONE";

    bool feedbackReady(bool has_joints, double now_s) const;
    bool obstaclesReady(double now_s) const;
    bool simulationCameraOptional() const;
    bool freshEmptyHumanScene(double now_s) const;
    bool rrtHumanReady(double now_s, bool checks_enabled,
                       const std::function<bool()>& observed_ready) const;
};

bool canRecoverMotionError(std::string_view status, std::string_view failure_reason,
                           bool recovery_attempted, bool execute_path);

enum class CommandAck { None, WaitingForStop, StopTimeout, MotionTimeout };
CommandAck commandAcknowledgement(std::string_view pending_action, std::optional<double> sent_at_s,
                                 double now_s, double timeout_s);

// A status means the manager must wait or report progress before preparing a route.
std::optional<std::string_view> readyPathStatus(
    bool execute_path, bool path_sent, std::string_view pending_action,
    std::string_view motion_status, bool motion_active, bool owns_stop, bool resume_after_fault);

enum class DispatchAction { WaitForFeedback, WaitForObstacles, WaitForRrtVision, Release, Execute };

DispatchAction chooseDispatchAction(
    const std::function<bool()>& feedback_ready, const std::function<bool()>& obstacles_ready,
    bool rrt_path, const std::function<bool()>& rrt_human_ready,
    std::string_view motion_status, bool resume_after_fault);

}  // namespace planning
