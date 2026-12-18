#include "planning/planning_cycle.hh"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace planning {
namespace {

bool stopRequired(const PlanningCycleState& state) {
    return motionRequiresStop(state.motion_active, state.pending_action, state.motion_status);
}

double maxJointError(const JointState& a, const JointState& b) {
    double error = 0.;
    for (std::size_t joint = 0; joint < a.size(); ++joint) {
        if (!std::isfinite(a[joint]) || !std::isfinite(b[joint]))
            return std::numeric_limits<double>::infinity();
        error = std::max(error, std::abs(a[joint] - b[joint]));
    }
    return error;
}

bool contactRecoverySafe(const RecoveryCertificate& certificate) {
    if (!certificate.current || !certificate.baseline || !certificate.expected_revision ||
        certificate.revision != *certificate.expected_revision)
        return false;
    const auto& baseline = certificate.baseline->pairs;
    for (const auto& [pair, distance_m] : certificate.current->pairs) {
        const auto previous = std::find_if(baseline.begin(), baseline.end(),
                                           [&](const auto& entry) { return entry.first == pair; });
        if (previous == baseline.end() || distance_m < previous->second - .002)
            return false;
    }
    return true;
}

PlanningDecision waitForInput(PlanningCyclePort& runtime, const std::string& status) {
    const auto state = runtime.state();
    if (state.rrt_refresh_pending)
        return runtime.waitForRefresh();
    return stopRequired(state) ? runtime.send("STOP", status) : runtime.decision(status);
}

} // namespace

PlanningDecision runPlanningCycle(PlanningCyclePort& runtime) {
    const double now_s = runtime.now();
    runtime.beginCycle();
    if (const auto problem = runtime.graphContextIssue())
        runtime.cancelGraph(*problem);
    const auto refresh_cancelled = runtime.refreshContextIssue(now_s);
    if (refresh_cancelled)
        runtime.cancelRefresh(*refresh_cancelled);

    auto state = runtime.state();
    if (state.pending_action == "STOP") {
        if (commandAcknowledgement(state.pending_action, state.pending_since, now_s,
                                   state.command_timeout_s) == CommandAck::StopTimeout) {
            runtime.setFault();
            return runtime.decision("STOP_TIMEOUT");
        }
        return runtime.decision("WAITING_FOR_STOP");
    }
    if (state.path_source == "RRT_CONNECT" && state.has_path &&
        (!state.path_sent || stopRequired(state) || state.pending_action == "RELEASE") &&
        !runtime.rrtHumanReady()) {
        const auto reason = state.human_status == "OBSERVED" ? "DATA_EXPIRED" : state.human_reason;
        const auto status = runtime.waitForHuman(reason, "RRT_HUMAN_VISION_UNKNOWN");
        state = runtime.state();
        return stopRequired(state) || state.pending_action == "RELEASE"
                   ? runtime.send("STOP", status)
                   : runtime.decision(status);
    }
    if (state.human_avoidance_enabled || state.obstacle_validation_pending) {
        const auto problem = runtime.humanGuard(state.human_avoidance_enabled);
        if (problem) {
            runtime.cancelGraph(*problem);
            state = runtime.state();
            if (state.rrt_fallback_enabled)
                runtime.setRrtBlock(*problem);
            if (state.rrt_refresh_pending) {
                if (*problem == "WAITING_FOR_FEEDBACK" || *problem == "WAITING_FOR_OBSTACLES") {
                    return runtime.waitForRefresh();
                }
                runtime.cancelRefresh(*problem);
            }
            state = runtime.state();
            if (*problem == "HUMAN_TOO_CLOSE" && state.human_margin_recovery_enabled &&
                state.execute_path && !state.fault) {
                runtime.waitForMarginData();
                if ((state.motion_status == "IDLE" || state.motion_status == "COMPLETED") &&
                    state.pending_action.empty())
                    return runtime.send("STOP", "HUMAN_TOO_CLOSE");
                if (state.motion_status == "STOPPED" && state.stop_owned) {
                    return runtime.decision(runtime.prepareMarginRetreat(now_s)
                                                ? "HUMAN_RETREAT_READY"
                                                : "HUMAN_RETREAT_BLOCKED");
                }
            }
            state = runtime.state();
            return stopRequired(state) || state.pending_action == "RELEASE"
                       ? runtime.send("STOP", *problem)
                       : runtime.decision(*problem);
        }
    }
    state = runtime.state();
    if (state.awaiting_failure_reason_since) {
        if (now_s - *state.awaiting_failure_reason_since < .5) {
            return runtime.decision("WAITING_FOR_FAILURE_REASON");
        }
        runtime.classifyMotionError();
        state = runtime.state();
    }
    if (state.fault)
        return runtime.decision("MOTION_ERROR");
    if (state.recovery_pending && state.pending_action.empty())
        return runtime.recover(now_s);
    if (commandAcknowledgement(state.pending_action, state.pending_since, now_s,
                               state.command_timeout_s) == CommandAck::MotionTimeout) {
        runtime.setFault();
        return runtime.send("STOP", "MOTION_RESPONSE_TIMEOUT");
    }
    if (!runtime.feedbackReady())
        return waitForInput(runtime, "WAITING_FOR_FEEDBACK");
    if (!runtime.obstaclesReady())
        return waitForInput(runtime, "WAITING_FOR_OBSTACLES");
    state = runtime.state();
    if (state.safe_recovery_active && stopRequired(state) &&
        !contactRecoverySafe(runtime.recoveryCertificate())) {
        runtime.disableContactRecovery();
        runtime.setFault();
        return runtime.send("STOP", "RECOVERY_UNSAFE");
    }
    if (!state.has_target) {
        return stopRequired(state) ? runtime.send("STOP", "WAITING_FOR_TARGET")
                                   : runtime.decision("WAITING_FOR_TARGET");
    }
    if (state.resume_after_fault) {
        const bool release_before_search = state.rrt_fallback_enabled && state.execute_path;
        if (release_before_search && state.pending_action.empty()) {
            auto anchor = runtime.recoveryAnchor();
            const auto measured = runtime.measuredJoints();
            if (!anchor.joints ||
                maxJointError(measured, *anchor.joints) > anchor.stability_tolerance_rad) {
                runtime.setRecoveryAnchor(measured, now_s);
                anchor = runtime.recoveryAnchor();
            }
            if (anchor.began_s && now_s - *anchor.began_s < anchor.settle_time_s) {
                return runtime.decision("RECOVERY_SETTLING");
            }
        }
        if (!runtime.recoveryStateSafe()) {
            runtime.setFault();
            return state.pending_action == "RELEASE" ? runtime.send("STOP", "RECOVERY_UNSAFE")
                                                     : runtime.decision("RECOVERY_UNSAFE");
        }
        if (release_before_search) {
            state = runtime.state();
            if (!state.pending_action.empty())
                return runtime.decision("WAITING_FOR_RELEASE");
            if (!runtime.feedbackReady() || !runtime.obstaclesReady() || !runtime.rrtHumanReady()) {
                return runtime.decision("RECOVERY_WAITING_FOR_FEEDBACK");
            }
            runtime.requirePlanning();
            return runtime.send("RELEASE", "WAITING_FOR_RELEASE");
        }
    }
    if (refresh_cancelled)
        return runtime.decision("RRT_REPLANNING");
    state = runtime.state();
    if (state.rrt_refresh_pending)
        return runtime.pollRefresh();
    if (state.rrt_fallback_pending)
        return runtime.pollFallback();
    if (state.planning_required)
        return runtime.planRequestedRoute();
    return dispatchReadyPath(runtime);
}

PlanningDecision dispatchReadyPath(PlanningCyclePort& runtime) {
    auto state = runtime.state();
    if (!state.has_path)
        return state.recovery_blocked ? runtime.decision("RECOVERY_BLOCKED") : runtime.decision();
    if (const auto status = readyPathStatus(
            state.execute_path, state.path_sent, state.pending_action, state.motion_status,
            state.motion_active, state.stop_owned, state.resume_after_fault)) {
        return runtime.decision(std::string(*status));
    }
    if (runtime.playbackHoldActive())
        return runtime.decision("RRT_PLAYBACK_WAITING");
    const auto measured = runtime.measuredJoints();
    auto path = runtime.currentPath();
    if (path.empty())
        throw std::invalid_argument("Ready execution path is empty");
    const double start_error_rad = maxJointError(measured, path.front());
    if (start_error_rad > .05) {
        runtime.invalidatePath();
        return runtime.decision("REPLANNING");
    }
    const bool stationary = std::all_of(path.begin(), path.end(), [&](const auto& q) {
        return maxJointError(q, measured) <= 1e-9;
    });
    if (stationary)
        return runtime.decision("GOAL_REACHED");

    runtime.clearPathFailure();
    JointPath execution_path;
    try {
        path.front() = measured;
        if (state.human_margin_recovery_active) {
            if (path.size() != 2 || !runtime.marginEndpointValid(path.back()) ||
                !runtime.marginTransitionValid(path.front(), path.back(), false)) {
                throw std::invalid_argument(
                    "Human margin retreat has no current safety certificate");
            }
            execution_path = path;
        } else if (state.safe_recovery_active) {
            if (start_error_rad > .01 || !runtime.contactRevisionCurrent() ||
                !runtime.contactStartValid() || path.size() < 2 ||
                !runtime.contactTransitionValid(measured, path[1])) {
                throw std::invalid_argument("Recovery path is no longer safe");
            }
            execution_path = path;
        } else {
            execution_path = runtime.preparePath(path);
        }
    } catch (const std::exception& error) {
        runtime.recordError("execution path preparation", error);
        if (runtime.humanChecksEnabled() && !runtime.humanDataReady()) {
            return runtime.decision(runtime.waitForHuman("DATA_EXPIRED", "HUMAN_VISION_UNKNOWN"));
        }
        if (runtime.hasPathFailure())
            runtime.capturePathFailure("execution_preparation", path);
        runtime.setHumanPathReason("PREPARATION_ERROR");
        if (state.human_margin_recovery_active) {
            runtime.waitForMarginData();
            runtime.disableMarginRecovery();
        }
        runtime.discardPreparedPath();
        runtime.rememberHumanBlock();
        return runtime.decision("TRAJECTORY_ERROR");
    }
    if (state.human_avoidance_enabled) {
        runtime.clearPathFailure();
        bool safe = false;
        try {
            if (state.human_margin_recovery_active) {
                safe = runtime.humanDataReady() &&
                       runtime.marginEndpointValid(execution_path.back()) &&
                       runtime.marginTransitionValid(execution_path.front(), execution_path.back(),
                                                     true);
            } else {
                safe = (runtime.humanDataReady() || state.simulation_only_ignore_unknown) &&
                       runtime.finalPathValid(execution_path);
            }
        } catch (const std::exception& error) {
            runtime.recordError("execution path validation", error);
            if (!state.human_margin_recovery_active) {
                return runtime.decision(
                    runtime.waitForHuman("COLLISION_CHECK_ERROR", "HUMAN_VALIDATION_ERROR"));
            }
        }
        if (!safe) {
            if (runtime.humanChecksEnabled() && !runtime.humanDataReady()) {
                return runtime.decision(
                    runtime.waitForHuman("DATA_EXPIRED", "HUMAN_VISION_UNKNOWN"));
            }
            if (!state.human_margin_recovery_active) {
                runtime.capturePathFailure("execution_final_validation", execution_path);
            } else {
                runtime.waitForMarginData();
            }
            runtime.setHumanPathReason("PATH_COLLISION");
            runtime.invalidatePath();
            runtime.rememberHumanBlock();
            return runtime.decision("HUMAN_PATH_BLOCKED");
        }
    }
    state = runtime.state();
    const auto action = chooseDispatchAction(
        [&] { return runtime.feedbackReady(); }, [&] { return runtime.obstaclesReady(); },
        state.path_source == "RRT_CONNECT", [&] { return runtime.rrtHumanReady(); },
        state.motion_status, state.resume_after_fault);
    switch (action) {
    case DispatchAction::WaitForFeedback:
        return runtime.decision("WAITING_FOR_FEEDBACK");
    case DispatchAction::WaitForObstacles:
        return runtime.decision("WAITING_FOR_OBSTACLES");
    case DispatchAction::WaitForRrtVision:
        return runtime.decision(runtime.waitForHuman("DATA_EXPIRED", "RRT_HUMAN_VISION_UNKNOWN"));
    case DispatchAction::Release:
        return runtime.send("RELEASE", "WAITING_FOR_RELEASE");
    case DispatchAction::Execute:
        break;
    }
    runtime.rememberExecutionPath(execution_path);
    return runtime.send("EXECUTE",
                        state.human_margin_recovery_active ? "HUMAN_RETREAT_SENT"
                        : state.safe_recovery_active       ? "SAFE_RECOVERY_SENT"
                                                           : "TRAJECTORY_SENT",
                        execution_path);
}

} // namespace planning
