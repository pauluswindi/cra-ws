#include "planning/runtime.hh"
#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>
#include <stdexcept>

namespace planning {

PlanningRuntime::PlanningRuntime(const std::string& model, const std::string& graph,
                                 std::vector<std::string> joints, RuntimeOptions options)
    : options_(std::move(options)), roadmap_(loadRoadmap(graph)),
      graph_(std::make_shared<JointGraph>(roadmap_.joints, roadmap_.edges, roadmap_.costs_rad)),
      goal_dataset_(std::make_shared<GoalDataset>()),
      scene_(std::make_unique<CollisionContext>(
          model, joints, options_.collision,
          Rotation3{{{1., 0., 0.}, {0., 0., -1.}, {0., 1., 0.}}})) {
    visualization_configured_ = options_.visualize_rrt;
    options_.visualize_rrt = false;
    for (double value :
         {options_.feedback_timeout_s, options_.obstacle_timeout_s, options_.goal_tolerance_m})
        if (!std::isfinite(value) || value <= 0.)
            throw std::invalid_argument("Invalid runtime timeout or goal tolerance");
    if (!std::isfinite(options_.target_clearance_m) || options_.target_clearance_m < 0. ||
        options_.target_clearance_m >= options_.goal_tolerance_m)
        throw std::invalid_argument("Invalid target clearance");
    goal_dataset_->joints.resize(roadmap_.joints.size(), 5);
    goal_dataset_->tool_positions_m.resize(roadmap_.tool_positions_m.size(), 3);
    for (std::size_t i = 0; i < roadmap_.joints.size(); ++i) {
        for (int j = 0; j < 5; ++j)
            goal_dataset_->joints(i, j) = roadmap_.joints[i][j];
        for (int j = 0; j < 3; ++j)
            goal_dataset_->tool_positions_m(i, j) = roadmap_.tool_positions_m[i][j];
    }
    runtime_.feedback_timeout = options_.feedback_timeout_s;
    runtime_.obstacle_timeout = options_.obstacle_timeout_s;
    runtime_.execute_path = options_.execute;
    runtime_.human_avoidance_enabled = options_.human_enabled;
    runtime_.simulation_only_ignore_unknown = options_.simulation && options_.camera_optional;
    runtime_.human_margin_recovery_enabled = runtime_.simulation_only_ignore_unknown;
    runtime_.rrt_fallback_enabled = options_.simulation && options_.rrt_mode == "fallback";
    runtime_.rrt_session_repair_enabled = true;
    using_dijkstra_ = options_.graph_algorithm == "dijkstra";
    synchronizeHuman();
}

PlanningRuntime::~PlanningRuntime() { worker_.cancel(); }
double PlanningRuntime::now() const { return monotonicSeconds(); }
double PlanningRuntime::maxError(const JointState& a, const JointState& b) {
    double error = 0.;
    for (std::size_t i = 0; i < a.size(); ++i) {
        if (!std::isfinite(a[i]) || !std::isfinite(b[i]))
            return std::numeric_limits<double>::infinity();
        error = std::max(error, std::abs(a[i] - b[i]));
    }
    return error;
}
PlanningDecision PlanningRuntime::step() {
    try {
        return runPlanningCycle(*this);
    } catch (const std::exception& error) {
        recordError("planning cycle", error);
        return runtime_.stopRequired() ? send("STOP", "PLANNING_ERROR")
                                       : decision("PLANNING_ERROR");
    }
}
PlanningCycleState PlanningRuntime::state() const {
    PlanningCycleState state;
    state.pending_action = runtime_.pending_action.value_or("");
    state.motion_status = runtime_.motion_status.value_or("");
    state.path_source = runtime_.path_source.value_or("");
    state.human_status = runtime_.human_status;
    state.human_reason = runtime_.human_reason;
    state.pending_since = runtime_.pending_since;
    state.awaiting_failure_reason_since = runtime_.awaiting_failure_reason_since;
    state.command_timeout_s = runtime_.command_timeout;
    state.has_path = current_path_.has_value();
    state.has_target = runtime_.target_base.has_value();
    state.path_sent = runtime_.path_sent;
    state.motion_active = runtime_.motion_active;
    state.stop_owned = runtime_.stop_owned;
    state.execute_path = runtime_.execute_path;
    state.fault = runtime_.fault;
    state.human_avoidance_enabled = runtime_.human_avoidance_enabled;
    state.obstacle_validation_pending = runtime_.obstacle_validation_pending;
    state.human_margin_recovery_enabled = runtime_.human_margin_recovery_enabled;
    state.human_margin_recovery_active = runtime_.human_margin_recovery_active;
    state.safe_recovery_active = runtime_.safe_recovery_active;
    state.recovery_pending = runtime_.recovery_pending;
    state.recovery_blocked = runtime_.recovery_blocked;
    state.resume_after_fault = runtime_.resume_after_fault;
    state.rrt_fallback_enabled = runtime_.rrt_fallback_enabled;
    state.rrt_fallback_pending = runtime_.rrt_fallback_pending;
    state.rrt_refresh_pending = refresh_pending_;
    state.planning_required = runtime_.planning_required;
    state.simulation_only_ignore_unknown = runtime_.simulation_only_ignore_unknown;
    return state;
}
JointState PlanningRuntime::measuredJoints() const { return measured_.value(); }
JointPath PlanningRuntime::currentPath() const { return current_path_.value(); }
void PlanningRuntime::beginCycle() {
    last_error_.clear();
    if (!refresh_pending_ && !runtime_.rrt_fallback_pending)
        runtime_.rrt_block_reason.reset();
}
void PlanningRuntime::setRrtBlock(const std::string& reason) { runtime_.rrt_block_reason = reason; }
bool PlanningRuntime::feedbackReady() {
    return runtime_.feedbackReady(measured_.has_value(), now());
}
bool PlanningRuntime::obstaclesReady() { return runtime_.obstaclesReady(now()); }
bool PlanningRuntime::observedReady() const {
    return human_.observation.status == "OBSERVED" && human_.observation.expires_at &&
           now() <= *human_.observation.expires_at;
}
bool PlanningRuntime::humanDataReady() { return observedReady(); }
bool PlanningRuntime::humanChecksEnabled() const { return scene_->humanChecksEnabled(); }
bool PlanningRuntime::rrtHumanReady() {
    return runtime_.rrtHumanReady(now(), humanChecksEnabled(), [&] { return observedReady(); });
}
void PlanningRuntime::synchronizeHuman() {
    if (!runtime_.human_avoidance_enabled) {
        scene_->observeHuman({{"EMPTY", "DISABLED", std::numeric_limits<double>::infinity()}, {}},
                             false);
    } else if (observedReady()) {
        scene_->observeHuman(human_, true);
    } else if (runtime_.freshEmptyHumanScene(now()) || runtime_.simulationCameraOptional()) {
        scene_->observeHuman(
            {{"EMPTY", "",
              runtime_.freshEmptyHumanScene(now()) ? *runtime_.human_empty_until
                                                   : std::numeric_limits<double>::infinity()},
             {}},
            false);
    } else {
        scene_->observeHuman(human_, true);
    }
}
void PlanningRuntime::setFault() { runtime_.fault = true; }
void PlanningRuntime::requirePlanning() { runtime_.planning_required = true; }
void PlanningRuntime::waitForMarginData() { runtime_.human_margin_waiting_for_data = true; }
void PlanningRuntime::disableContactRecovery() { runtime_.safe_recovery_active = false; }
void PlanningRuntime::disableMarginRecovery() {
    runtime_.human_margin_recovery_active = false;
    margin_previous_.reset();
}
void PlanningRuntime::invalidatePath() {
    runtime_.obstacle_validation_pending = false;
    runtime_.rrt_fallback_pending = false;
    refresh_pending_ = false;
    request_.reset();
    delivery_.reset();
    runtime_.path_source.reset();
    current_path_.reset();
    goal_.reset();
    runtime_.planning_required = true;
    runtime_.path_sent = false;
    disableMarginRecovery();
    runtime_.safe_position_active = false;
    runtime_.human_paused_execution = false;
}
std::string PlanningRuntime::waitForHuman(const std::string& reason, const std::string& status) {
    runtime_.human_validation_pending = true;
    runtime_.human_path_validation_reason = reason;
    if (runtime_.human_margin_recovery_active) {
        waitForMarginData();
        invalidatePath();
        return "HUMAN_RETREAT_DATA_UNKNOWN";
    }
    if (runtime_.stopRequired() && executed_path_ && current_path_ && !runtime_.planning_required) {
        runtime_.human_paused_execution = true;
    }
    return status;
}
void PlanningRuntime::recordError(const std::string& context, const std::exception& error) {
    last_error_ = context + ": " + error.what();
}
void PlanningRuntime::clearPathFailure() { path_failed_ = false; }
bool PlanningRuntime::hasPathFailure() const { return path_failed_; }
void PlanningRuntime::capturePathFailure(const std::string& stage, const JointPath& path) {
    ++rejection_.id;
    rejection_.stage = stage;
    rejection_.path_points = path.size();
    rejection_.revision = scene_->revision();
    if (options_.planner_mode == "combined" && runtime_.rrt_fallback_enabled &&
        runtime_.execute_path &&
        (runtime_.path_source == "GNG_ASTAR" || runtime_.path_source == "GNG_DIJKSTRA") &&
        (rejection_.check == "WAYPOINT" || rejection_.check == "EDGE_SAMPLE"))
        runtime_.rrt_path_rejected = true;
}
void PlanningRuntime::setHumanPathReason(const std::string& reason) {
    runtime_.human_path_validation_reason = reason;
}
void PlanningRuntime::discardPreparedPath() {
    current_path_.reset();
    runtime_.planning_required = false;
    disableContactRecovery();
}
void PlanningRuntime::rememberHumanBlock() {
    runtime_.human_replan_blocked = true;
    retry_revision_ = scene_->revision();
    retry_ready_ = observedReady();
    retry_joints_ = measured_;
}
void PlanningRuntime::retryHumanPlan() {
    const bool moved = measured_ && retry_joints_ &&
                       maxError(*measured_, *retry_joints_) > runtime_.recovery_stability_tolerance;
    if (runtime_.human_replan_blocked && !runtime_.stopRequired() &&
        (retry_revision_ != scene_->revision() || retry_ready_ != observedReady() || moved ||
         goal_state_.retryDue(now()))) {
        runtime_.human_replan_blocked = false;
        runtime_.planning_required = true;
        runtime_.recovery_blocked = false;
    }
}
void PlanningRuntime::rememberExecutionPath(const JointPath& path) {
    executed_path_ = path;
    execution_flat_.clear();
    execution_flat_.reserve(path.size() * 5);
    for (const auto& q : path)
        execution_flat_.insert(execution_flat_.end(), q.begin(), q.end());
}
PlanningDecision PlanningRuntime::decision(const std::optional<std::string>& status) {
    if (status)
        runtime_.status = *status;
    return {"NONE", runtime_.status, std::nullopt};
}
PlanningDecision PlanningRuntime::send(const std::string& action, const std::string& status,
                                       const std::optional<JointPath>& path) {
    runtime_.recordCommand(action, now());
    runtime_.status = status;
    if (action == "EXECUTE") {
        if (runtime_.human_margin_recovery_active)
            runtime_.path_source = "HUMAN_RETREAT";
        else if (runtime_.safe_recovery_active)
            runtime_.path_source = "SAFE_RECOVERY";
        else if (runtime_.safe_position_active)
            runtime_.path_source = "SAFE_POSITION";
        progress_.reset();
        ++execution_id_;
        next_waypoint_ = 1;
        progress_reason_ = "COMMAND_SENT";
        runtime_.failure_reason = "NONE";
    }
    return {action, status, path};
}
bool PlanningRuntime::marginEndpointValid(const JointState& goal) {
    return scene_->marginState(goal).has_value();
}
bool PlanningRuntime::marginTransitionValid(const JointState& a, const JointState& b, bool) {
    return scene_->marginTransition(a, b);
}
bool PlanningRuntime::contactStartValid() {
    return measured_ && scene_->contactState(*measured_).has_value();
}
bool PlanningRuntime::contactRevisionCurrent() const {
    return runtime_.safe_recovery_revision == scene_->revision();
}
bool PlanningRuntime::contactTransitionValid(const JointState& a, const JointState& b) {
    return scene_->contactTransition(a, b);
}
RecoveryCertificate PlanningRuntime::recoveryCertificate() {
    return {measured_ ? scene_->contactState(*measured_) : std::nullopt, recovery_initial_,
            scene_->revision(), runtime_.safe_recovery_revision};
}
RecoveryAnchor PlanningRuntime::recoveryAnchor() const {
    return {recovery_anchor_, recovery_began_, runtime_.recovery_stability_tolerance,
            runtime_.recovery_settle_time};
}
void PlanningRuntime::setRecoveryAnchor(const JointState& q, double time) {
    recovery_anchor_ = q;
    recovery_began_ = time;
}
bool PlanningRuntime::recoveryStateSafe() {
    return measured_ && scene_->state(*measured_).issue == StateIssue::None;
}
JointPath PlanningRuntime::preparePath(const JointPath& path) {
    if (!scene_->ready())
        throw std::invalid_argument("Human Vision data unavailable");
    auto prepared = interpolateExecutionPath(path, options_.max_segment_delta_rad);
    if (!validPath(prepared))
        throw std::invalid_argument("Execution path failed collision validation");
    return prepared;
}
bool PlanningRuntime::finalPathValid(const JointPath& path) { return validPath(path); }
std::optional<RrtWorkerResult> PlanningRuntime::takeVisualResult() {
    auto result = std::move(visual_result_);
    visual_result_.reset();
    return result;
}

bool PlanningRuntime::updateJoints(const JointState& joints, std::optional<JointState> velocity) {
    const auto finite = [](const JointState& q) {
        return std::all_of(q.begin(), q.end(), [](double x) { return std::isfinite(x); });
    };
    if (!finite(joints) || (velocity && !finite(*velocity)))
        return false;
    const double time = now();
    if (!velocity && measured_ && runtime_.feedback_time && time > *runtime_.feedback_time) {
        JointState estimated;
        for (int j = 0; j < 5; ++j)
            estimated[j] = (joints[j] - (*measured_)[j]) / (time - *runtime_.feedback_time);
        velocity = estimated;
    }
    advanceProgress(feedbackReady() ? measured_ : std::nullopt, joints);
    measured_ = joints;
    velocity_ = velocity;
    runtime_.feedback_time = time;
    return true;
}
void PlanningRuntime::advanceProgress(const std::optional<JointState>& previous,
                                      const JointState& measured) {
    if (!executed_path_ || !runtime_.stopRequired() || !previous) {
        progress_reason_ =
            executed_path_ && runtime_.stopRequired() ? "NO_CONTINUOUS_FEEDBACK" : "NO_EXECUTION";
    } else {
        const auto passage =
            advanceDirectWaypoints(execution_flat_.data(), executed_path_->size(), next_waypoint_,
                                   *previous, measured, options_.joint_tolerance_rad);
        next_waypoint_ = static_cast<int>(passage.next_waypoint);
        progress_reason_ = passage.reason;
    }
    if (!options_.segment_progress || !executed_path_ || !runtime_.stopRequired()) {
        progress_.reset();
        return;
    }
    const auto reset = [&] {
        progress_ = std::make_unique<OrderedSegmentProgress>(
            *executed_path_, options_.progress_corridor_rad, options_.progress_confirmations,
            options_.progress_handoff, options_.max_feedback_step_rad, next_waypoint_);
    };
    if (!previous || !progress_)
        reset();
    if (!previous)
        return;
    progress_->synchronize(next_waypoint_);
    progress_->observe(*previous, measured);
    const auto reason = progress_->reason;
    if (reason == "FEEDBACK_JUMP" || reason == "INVALID_FEEDBACK" ||
        reason == "OUTSIDE_LOCAL_CORRIDOR" || reason == "FEEDBACK_CHORD_OUTSIDE_CORRIDOR" ||
        reason == "BACKWARD_APPROACH") {
        reset();
        progress_->reason = reason;
        progress_reason_ = "SEGMENT_" + reason;
    }
    if (progress_->next_waypoint > next_waypoint_)
        progress_reason_ = "SEGMENT_CANDIDATE_PENDING_VALIDATION";
}
int PlanningRuntime::candidateCursor() const {
    return progress_ ? std::max(next_waypoint_, progress_->next_waypoint) : next_waypoint_;
}
bool PlanningRuntime::updateTarget(const Point3& target) {
    const auto change = runtime_.setTarget(
        target, scene_->worldFromRobot(target), runtime_.failure_reason, [&](const Point3& world) {
            scene_->setObstacle("target", world, {1., 0., 0., 0.}, std::nullopt);
        });
    if (change == TargetChange::Unchanged)
        return false;
    runtime_.rrt_path_rejected = false;
    graph_deadline_.reset();
    using_dijkstra_ = options_.graph_algorithm == "dijkstra";
    cancelGraph("TARGET_CHANGED");
    cancelRefresh("TARGET_CHANGED");
    if (!runtime_.safe_recovery_active) {
        runtime_.recovery_blocked = false;
        runtime_.safe_recovery_attempted = false;
    }
    if (change == TargetChange::ResumeAfterFault) {
        recovery_anchor_.reset();
        recovery_began_.reset();
        failed_path_.reset();
        executed_path_.reset();
    }
    runtime_.safe_recovery_active = false;
    staging_revision_.reset();
    invalidatePath();
    return true;
}
bool PlanningRuntime::updateObstacles(const std::vector<ObstacleUpdate>& updates) {
    std::map<std::string, ObstacleUpdate> normalized;
    for (auto update : updates) {
        if (normalized.count(update.name))
            throw std::invalid_argument("Duplicate obstacle: " + update.name);
        for (double x : update.position)
            if (!std::isfinite(x))
                throw std::invalid_argument("Invalid obstacle position");
        const double norm = std::sqrt(std::inner_product(
            update.quaternion.begin(), update.quaternion.end(), update.quaternion.begin(), 0.));
        if (!std::isfinite(norm) || norm < 1e-8)
            throw std::invalid_argument("Invalid obstacle quaternion");
        for (double& x : update.quaternion)
            x /= norm;
        normalized.emplace(update.name, update);
    }
    if (!obstacles_.empty()) {
        if (normalized.size() != obstacles_.size())
            throw std::invalid_argument("Obstacle set changed");
        for (const auto& [name, update] : normalized)
            if (!obstacles_.count(name))
                throw std::invalid_argument("Obstacle set changed");
    }
    bool changed = false;
    for (const auto& [name, update] : normalized) {
        const auto old = obstacles_.find(name);
        bool differs = old == obstacles_.end();
        if (!differs) {
            const double dot =
                std::inner_product(update.quaternion.begin(), update.quaternion.end(),
                                   old->second.quaternion.begin(), 0.);
            differs = update.removed != old->second.removed || std::abs(dot) <= 1. - 1e-8;
            for (int j = 0; j < 3; ++j)
                differs = differs || std::abs(update.position[j] - old->second.position[j]) > 1e-6;
        }
        if (!differs)
            continue;
        if (update.removed)
            scene_->removeObstacle(name);
        else
            scene_->setObstacle(name, update.position, update.quaternion, std::nullopt);
        changed = true;
    }
    obstacles_ = std::move(normalized);
    runtime_.obstacles_ready = true;
    runtime_.obstacle_time = now();
    if (changed) {
        cancelRefresh("OBSTACLES_CHANGED");
        runtime_.safe_recovery_attempted = false;
        runtime_.recovery_blocked = false;
        if (!runtime_.fault && !runtime_.recovery_pending)
            runtime_.recovery_attempted = false;
        if (current_path_ && !runtime_.planning_required && !runtime_.safe_recovery_active &&
            !runtime_.safe_position_active && !runtime_.human_margin_recovery_active &&
            runtime_.path_source)
            runtime_.obstacle_validation_pending = true;
        else
            invalidatePath();
    }
    return changed;
}
void PlanningRuntime::updateHuman(const HumanSnapshot& snapshot) {
    human_ = snapshot;
    if (human_.observation.status == "OBSERVED") {
        const auto canonical = canonicalCapsules(human_.capsules);
        if (canonical) {
            human_.capsules = *canonical;
            const double receipt_deadline = now() + options_.human_timeout_s;
            human_.observation.expires_at = std::min(
                human_.observation.expires_at.value_or(receipt_deadline), receipt_deadline);
        } else
            human_ = {{"UNKNOWN", "INVALID_GEOMETRY", std::nullopt}, {}};
    } else if (human_.observation.status == "EMPTY" && !human_.capsules.empty()) {
        human_ = {{"UNKNOWN", "INVALID_GEOMETRY", std::nullopt}, {}};
    } else {
        human_.capsules.clear();
    }
    runtime_.human_status = human_.observation.status;
    runtime_.human_reason = human_.observation.reason;
    if (runtime_.human_status == "OBSERVED")
        runtime_.human_observed_since_empty = true;
    runtime_.human_empty_until.reset();
    if (runtime_.human_status == "EMPTY" && snapshot.capsules.empty())
        runtime_.human_empty_until =
            std::min(now() + options_.human_timeout_s,
                     snapshot.observation.expires_at.value_or(now() + options_.human_timeout_s));
    synchronizeHuman();
}
void PlanningRuntime::updateFailure(const std::string& reason) {
    runtime_.failure_reason = reason;
    if (runtime_.motion_status == "CONTROL_ERROR" && reason != "NONE")
        classifyMotionError();
}
void PlanningRuntime::classifyMotionError() {
    runtime_.awaiting_failure_reason_since.reset();
    if (canRecoverMotionError(runtime_.motion_status.value_or(""), runtime_.failure_reason,
                              runtime_.recovery_attempted, runtime_.execute_path)) {
        runtime_.recovery_pending = true;
        runtime_.recovery_attempted = true;
        recovery_anchor_.reset();
        recovery_began_.reset();
    } else {
        runtime_.fault = true;
        runtime_.recovery_pending = false;
    }
}
void PlanningRuntime::updateMotion(const std::string& status) {
    const auto response = runtime_.receiveStatus(status, runtime_.failure_reason);
    switch (response) {
    case MotionResponse::Error:
    case MotionResponse::AwaitFailureReason:
        failed_path_ = executed_path_;
        invalidatePath();
        runtime_.safe_recovery_active = false;
        if (response == MotionResponse::AwaitFailureReason)
            runtime_.awaiting_failure_reason_since = now();
        else
            classifyMotionError();
        break;
    case MotionResponse::StopAcknowledged:
    case MotionResponse::ExternalStop:
        runtime_.feedback_time.reset();
        if (response == MotionResponse::ExternalStop) {
            runtime_.safe_recovery_active = false;
            cancelGraph("EXTERNAL_STOP");
            invalidatePath();
        }
        break;
    case MotionResponse::Released:
        runtime_.recovery_pending = false;
        if (runtime_.resume_after_fault && runtime_.rrt_fallback_enabled)
            runtime_.feedback_time.reset();
        runtime_.resume_after_fault = false;
        break;
    case MotionResponse::ExecutionCompleted:
        executed_path_.reset();
        execution_flat_.clear();
        failed_path_.reset();
        progress_.reset();
        runtime_.recovery_attempted = false;
        if (runtime_.safe_position_active || runtime_.safe_recovery_active ||
            runtime_.human_margin_recovery_active) {
            runtime_.safe_recovery_active = false;
            invalidatePath();
            runtime_.recovery_blocked = false;
        }
        break;
    default:
        break;
    }
}
} // namespace planning
