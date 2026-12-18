#include "planning/planning_manager.hh"
#include "planning/rrt/rrt_fallback.hh"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace planning {
namespace {

bool releaseRequired(std::string_view motion_status, bool resume_after_fault) {
    return motion_status == "STOPPED" || (resume_after_fault && motion_status == "CONTROL_ERROR");
}

bool recoverableMotionReason(std::string_view reason) {
    return reason == "GOAL_TIMEOUT" || reason == "TRACKING_ERROR" || reason == "STALLED";
}

bool searchMotionBlocked(const SearchMotionContext& motion) {
    // Check STOP ownership separately because it has its own diagnostic reason.
    return motion.command_pending || motion.active || !rrtMotionIdle(motion.status, true);
}

} // namespace

bool motionRequiresStop(bool motion_active, std::string_view pending_action,
                        std::string_view motion_status) {
    return motion_active || pending_action == "EXECUTE" || motion_status == "EXECUTING";
}

std::optional<std::string_view> graphSearchContextIssue(
    bool recovery_or_fault, bool target_matches, const std::optional<JointState>& measured,
    const JointState& start, const SearchMotionContext& motion,
    const std::function<bool()>& feedback_ready, const std::function<bool()>& obstacles_ready,
    const std::function<bool()>& human_ready) {
    if (recovery_or_fault)
        return "RECOVERY_OR_FAULT";
    if (!target_matches)
        return "TARGET_CHANGED";
    if (!measured || rrtStartMoved(*measured, start))
        return "START_MOVED";
    if (searchMotionBlocked(motion))
        return "MOTION_CONTEXT_CHANGED";
    if (motion.status == "STOPPED" && !motion.owns_stop)
        return "EXTERNAL_STOP";
    if (!feedback_ready())
        return "FEEDBACK_STALE";
    if (!obstacles_ready())
        return "OBSTACLES_STALE";
    if (!human_ready())
        return "HUMAN_VISION_UNKNOWN";
    return std::nullopt;
}

std::optional<std::string_view>
rrtAdmissionIssue(std::string_view planner_mode, bool fallback_enabled, bool execute_path,
                  bool has_attempt, bool fault, bool recovery_active,
                  const SearchMotionContext& motion, const std::function<bool()>& human_ready,
                  const std::function<bool()>& feedback_ready,
                  const std::function<bool()>& obstacles_ready) {
    if (planner_mode == "gng")
        return "PLANNER_MODE_GNG";
    if (!fallback_enabled)
        return "DISABLED";
    if (!execute_path)
        return "EXECUTION_DISABLED";
    if (!has_attempt)
        return planner_mode == "rrt" ? "NO_PRIMARY_RRT_GOAL" : "NO_GRAPH_FAILURE";
    if (fault)
        return "MOTION_FAULT";
    if (recovery_active)
        return "RECOVERY_ACTIVE";
    if (motion.status == "STOPPED" && !motion.owns_stop)
        return "EXTERNAL_STOP";
    if (searchMotionBlocked(motion))
        return "MOTION_CONTEXT_CHANGED";
    if (!human_ready())
        return "HUMAN_VISION_UNKNOWN";
    if (!feedback_ready())
        return "FEEDBACK_STALE";
    if (!obstacles_ready())
        return "OBSTACLES_STALE";
    return std::nullopt;
}

MotionResponse classifyMotionResponse(std::string_view status, std::string_view pending_action,
                                      std::string_view failure_reason, bool motion_active) {
    if (status == "CONTROL_ERROR") {
        return failure_reason == "NONE" ? MotionResponse::AwaitFailureReason
                                        : MotionResponse::Error;
    }
    if (status == "INVALID_FEEDBACK" || status == "FEEDBACK_TIMEOUT") {
        return MotionResponse::Error;
    }
    if (status == "STOPPED") {
        return pending_action == "STOP" ? MotionResponse::StopAcknowledged
                                        : MotionResponse::ExternalStop;
    }
    if (status == "IDLE" && pending_action == "RELEASE") {
        return MotionResponse::Released;
    }
    if (status == "EXECUTING" && pending_action == "EXECUTE") {
        return MotionResponse::ExecutionStarted;
    }
    if (status == "COMPLETED" && (pending_action == "EXECUTE" || motion_active)) {
        return MotionResponse::ExecutionCompleted;
    }
    return MotionResponse::Ignore;
}

void MotionExecutionState::recordCommand(const std::string& action, double now_s) {
    pending_action = action;
    pending_since = now_s;
    if (action == "STOP")
        stop_owned = true;
    if (action == "EXECUTE")
        path_sent = true;
}

void MotionExecutionState::clearCommand() {
    pending_action.reset();
    pending_since.reset();
}

MotionResponse MotionExecutionState::receiveStatus(const std::optional<std::string>& status,
                                                   std::string_view failure_reason) {
    motion_status = status;
    const auto response = classifyMotionResponse(status.value_or(""), pending_action.value_or(""),
                                                 failure_reason, motion_active);
    switch (response) {
    case MotionResponse::Ignore:
        break;
    case MotionResponse::AwaitFailureReason:
    case MotionResponse::Error:
        motion_active = false;
        clearCommand();
        break;
    case MotionResponse::StopAcknowledged:
    case MotionResponse::ExternalStop:
        motion_active = false;
        path_sent = false;
        clearCommand();
        break;
    case MotionResponse::Released:
        stop_owned = false;
        clearCommand();
        break;
    case MotionResponse::ExecutionStarted:
        motion_active = true;
        clearCommand();
        break;
    case MotionResponse::ExecutionCompleted:
        motion_active = false;
        path_sent = true;
        clearCommand();
        break;
    }
    return response;
}

bool MotionExecutionState::stopRequired() const {
    return motionRequiresStop(motion_active, pending_action.value_or(""),
                              motion_status.value_or(""));
}

TargetChange
PlanningRuntimeState::setTarget(const Target& base, const Target& world,
                                std::string_view failure_reason,
                                const std::function<void(const Target&)>& update_obstacle) {
    const auto finite = [](const Target& target) {
        return std::all_of(target.begin(), target.end(),
                           [](double component) { return std::isfinite(component); });
    };
    if (!finite(base) || !finite(world))
        throw std::invalid_argument("Invalid target position");

    constexpr double kTargetChangeToleranceM = 1e-6;
    if (target_base) {
        bool unchanged = true;
        for (std::size_t axis = 0; axis < base.size(); ++axis) {
            unchanged =
                unchanged && std::abs(base[axis] - (*target_base)[axis]) <= kTargetChangeToleranceM;
        }
        if (unchanged)
            return TargetChange::Unchanged;
    }

    // Commit the generation only if the target pose was applied to the scene.
    update_obstacle(world);
    target_base = base;
    ++target_generation;

    if (fault && motion_status == "CONTROL_ERROR" && recoverableMotionReason(failure_reason)) {
        fault = false;
        resume_after_fault = true;
        stop_owned = true;
        recovery_pending = false;
        awaiting_failure_reason_since.reset();
        recovery_attempted = false;
        return TargetChange::ResumeAfterFault;
    }
    if (!fault && !recovery_pending)
        recovery_attempted = false;
    return TargetChange::Changed;
}

bool PlanningRuntimeState::feedbackReady(bool has_joints, double now_s) const {
    return has_joints && feedback_time && now_s - *feedback_time <= feedback_timeout;
}

bool PlanningRuntimeState::obstaclesReady(double now_s) const {
    return obstacles_ready && obstacle_time && now_s - *obstacle_time <= obstacle_timeout;
}

bool PlanningRuntimeState::simulationCameraOptional() const {
    return simulation_only_ignore_unknown && human_status != "OBSERVED" &&
           !human_observed_since_empty && !human_margin_waiting_for_data &&
           !human_margin_recovery_active;
}

bool PlanningRuntimeState::freshEmptyHumanScene(double now_s) const {
    return human_status == "EMPTY" && human_empty_until && now_s <= *human_empty_until;
}

bool PlanningRuntimeState::rrtHumanReady(double now_s, bool checks_enabled,
                                         const std::function<bool()>& observed_ready) const {
    return human_avoidance_enabled &&
           ((human_status == "OBSERVED" && checks_enabled && observed_ready()) ||
            (human_status == "EMPTY" && human_empty_until && now_s < *human_empty_until) ||
            (simulationCameraOptional() && !checks_enabled));
}

bool canRecoverMotionError(std::string_view status, std::string_view failure_reason,
                           bool recovery_attempted, bool execute_path) {
    return status == "CONTROL_ERROR" && !recovery_attempted && execute_path &&
           recoverableMotionReason(failure_reason);
}

CommandAck commandAcknowledgement(std::string_view pending_action, std::optional<double> sent_at_s,
                                  double now_s, double timeout_s) {
    // Without a timestamp there is no deadline against which a pending command can be tracked.
    const bool expired = !sent_at_s || now_s - *sent_at_s > timeout_s;
    if (pending_action == "STOP") {
        return expired ? CommandAck::StopTimeout : CommandAck::WaitingForStop;
    }
    if (expired && (pending_action == "EXECUTE" || pending_action == "RELEASE")) {
        return CommandAck::MotionTimeout;
    }
    return CommandAck::None;
}

std::optional<std::string_view> readyPathStatus(bool execute_path, bool path_sent,
                                                std::string_view pending_action,
                                                std::string_view motion_status, bool motion_active,
                                                bool owns_stop, bool resume_after_fault) {
    if (!execute_path) {
        return "PATH_READY";
    }
    if (path_sent) {
        if (pending_action == "EXECUTE") {
            return "TRAJECTORY_SENT";
        }
        if (motion_active) {
            return "EXECUTING";
        }
        if (motion_status == "COMPLETED") {
            return "COMPLETED";
        }
        return "WAITING_FOR_MOTION";
    }

    if (pending_action == "RELEASE") {
        return "WAITING_FOR_RELEASE";
    }
    if (motion_status == "STOPPED" && !owns_stop) {
        return "STOPPED";
    }
    if (motion_status != "IDLE" && motion_status != "COMPLETED" &&
        !releaseRequired(motion_status, resume_after_fault)) {
        return "WAITING_FOR_MOTION";
    }
    return std::nullopt;
}

DispatchAction chooseDispatchAction(const std::function<bool()>& feedback_ready,
                                    const std::function<bool()>& obstacles_ready, bool rrt_path,
                                    const std::function<bool()>& rrt_human_ready,
                                    std::string_view motion_status, bool resume_after_fault) {
    // Input can expire during collision validation. Check it again before releasing STOP.
    if (!feedback_ready()) {
        return DispatchAction::WaitForFeedback;
    }
    if (!obstacles_ready()) {
        return DispatchAction::WaitForObstacles;
    }
    if (rrt_path && !rrt_human_ready()) {
        return DispatchAction::WaitForRrtVision;
    }
    return releaseRequired(motion_status, resume_after_fault) ? DispatchAction::Release
                                                              : DispatchAction::Execute;
}

} // namespace planning
