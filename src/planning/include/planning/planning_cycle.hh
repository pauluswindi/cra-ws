#pragma once

#include "planning/planning_manager.hh"
#include "planning/collision/collision_filter.hh"

#include <exception>

namespace planning {

struct PlanningDecision {
    std::string action = "NONE";
    std::string status = "IDLE";
    std::optional<JointPath> path;
};

// A value snapshot of runtime flags. Geometry and path arrays are fetched only
// when needed, instead of copying a full trajectory at every decision gate.
struct PlanningCycleState {
    std::string pending_action;
    std::string motion_status;
    std::string path_source;
    std::string human_status;
    std::string human_reason;
    std::optional<double> pending_since;
    std::optional<double> awaiting_failure_reason_since;
    double command_timeout_s = 2.;
    bool has_path = false;
    bool has_target = false;
    bool path_sent = false;
    bool motion_active = false;
    bool stop_owned = false;
    bool execute_path = false;
    bool fault = false;
    bool human_avoidance_enabled = false;
    bool obstacle_validation_pending = false;
    bool human_margin_recovery_enabled = false;
    bool human_margin_recovery_active = false;
    bool safe_recovery_active = false;
    bool recovery_pending = false;
    bool recovery_blocked = false;
    bool resume_after_fault = false;
    bool rrt_fallback_enabled = false;
    bool rrt_fallback_pending = false;
    bool rrt_refresh_pending = false;
    bool planning_required = false;
    bool simulation_only_ignore_unknown = false;
};

struct RecoveryCertificate {
    std::optional<ContactState> current;
    std::optional<ContactState> baseline;
    std::int64_t revision;
    std::optional<std::int64_t> expected_revision;
};

struct RecoveryAnchor {
    std::optional<JointState> joints;
    std::optional<double> began_s;
    double stability_tolerance_rad;
    double settle_time_s;
};

// Transport adapters implement these operations. The cycle itself has no ROS
// or Python dependency, so a native node can use exactly the same ordering.
class PlanningCyclePort {
public:
    virtual ~PlanningCyclePort() = default;
    virtual double now() const = 0;
    virtual PlanningCycleState state() const = 0;
    virtual JointState measuredJoints() const = 0;
    virtual JointPath currentPath() const = 0;
    virtual void beginCycle() = 0;
    virtual std::optional<std::string> graphContextIssue() = 0;
    virtual std::optional<std::string> refreshContextIssue(double now_s) = 0;
    virtual void cancelGraph(const std::string& reason) = 0;
    virtual void cancelRefresh(const std::string& reason) = 0;
    virtual void setRrtBlock(const std::string& reason) = 0;
    virtual bool rrtHumanReady() = 0;
    virtual bool feedbackReady() = 0;
    virtual bool obstaclesReady() = 0;
    virtual std::string waitForHuman(const std::string& reason, const std::string& status) = 0;
    virtual std::optional<std::string> humanGuard(bool check_human) = 0;
    virtual void waitForMarginData() = 0;
    virtual bool prepareMarginRetreat(double now_s) = 0;
    virtual void classifyMotionError() = 0;
    virtual void setFault() = 0;
    virtual RecoveryCertificate recoveryCertificate() = 0;
    virtual void disableContactRecovery() = 0;
    virtual RecoveryAnchor recoveryAnchor() const = 0;
    virtual void setRecoveryAnchor(const JointState& joints, double now_s) = 0;
    virtual bool recoveryStateSafe() = 0;
    virtual void requirePlanning() = 0;
    virtual void invalidatePath() = 0;
    virtual void clearPathFailure() = 0;
    virtual bool humanChecksEnabled() const = 0;
    virtual bool humanDataReady() = 0;
    virtual bool marginEndpointValid(const JointState& goal) = 0;
    virtual bool marginTransitionValid(const JointState& start, const JointState& goal,
                                       bool final_check) = 0;
    virtual bool contactStartValid() = 0;
    virtual bool contactRevisionCurrent() const = 0;
    virtual bool contactTransitionValid(const JointState& start, const JointState& goal) = 0;
    virtual JointPath preparePath(const JointPath& path) = 0;
    virtual bool finalPathValid(const JointPath& path) = 0;
    virtual void recordError(const std::string& context, const std::exception& error) = 0;
    virtual bool hasPathFailure() const = 0;
    virtual void capturePathFailure(const std::string& stage, const JointPath& path) = 0;
    virtual void setHumanPathReason(const std::string& reason) = 0;
    virtual void disableMarginRecovery() = 0;
    virtual void discardPreparedPath() = 0;
    virtual void rememberHumanBlock() = 0;
    virtual void rememberExecutionPath(const JointPath& path) = 0;
    virtual PlanningDecision decision(const std::optional<std::string>& status = std::nullopt) = 0;
    virtual PlanningDecision send(const std::string& action, const std::string& status,
                                  const std::optional<JointPath>& path = std::nullopt) = 0;
    virtual PlanningDecision recover(double now_s) = 0;
    virtual PlanningDecision waitForRefresh() = 0;
    virtual PlanningDecision pollRefresh() = 0;
    virtual PlanningDecision pollFallback() = 0;
    virtual PlanningDecision planRequestedRoute() = 0;
    virtual bool playbackHoldActive() const { return false; }
};

PlanningDecision runPlanningCycle(PlanningCyclePort& runtime);
PlanningDecision dispatchReadyPath(PlanningCyclePort& runtime);

}  // namespace planning
