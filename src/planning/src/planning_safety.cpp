#include "planning/runtime.hh"
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace planning {
namespace {
std::string issueName(StateIssue issue) {
    switch (issue) {
    case StateIssue::None:
        return "VALID";
    case StateIssue::InvalidJoints:
        return "INVALID_JOINTS";
    case StateIssue::Contact:
        return "MUJOCO_CONTACT";
    case StateIssue::HumanNear:
        return "HUMAN_COLLISION";
    case StateIssue::HumanDataUnknown:
        return "HUMAN_DATA_UNKNOWN";
    case StateIssue::HumanGeometryUnknown:
        return "HUMAN_GEOMETRY_UNKNOWN";
    }
    return "UNKNOWN";
}
} // namespace
bool PlanningRuntime::validPath(const JointPath& path) {
    clearPathFailure();
    const auto revision = scene_->revision();
    StateCertificate last{StateIssue::None, std::nullopt, std::nullopt, std::nullopt};
    const auto fail = [&](const std::string& check) {
        path_failed_ = true;
        rejection_.revision = revision;
        rejection_.check = check;
        rejection_.reason = issueName(last.issue);
        rejection_.clearance_m = last.human_clearance_m;
        rejection_.robot_geom = last.human_robot_geom;
        return false;
    };
    rejection_.waypoint.reset();
    rejection_.edge.reset();
    if (path.empty() || !scene_->ready()) {
        last.issue = StateIssue::HumanDataUnknown;
        return fail("INPUT");
    }
    for (std::size_t i = 0; i < path.size(); ++i) {
        last = scene_->state(path[i]);
        if (last.issue != StateIssue::None) {
            rejection_.waypoint = i;
            return fail("WAYPOINT");
        }
    }
    for (std::size_t i = 1; i < path.size(); ++i) {
        const auto edge = checkEdge(
            path[i - 1], path[i], scene_->maxJointStep(),
            [&](const JointState& q) {
                last = scene_->state(q);
                return last.issue == StateIssue::None;
            },
            [&] { return scene_->revision() == revision; });
        if (edge.status != EdgeCheck::Status::Clear) {
            rejection_.edge = i - 1;
            return fail("EDGE_SAMPLE");
        }
    }
    if (!scene_->ready() || scene_->revision() != revision) {
        last.issue = StateIssue::HumanDataUnknown;
        return fail("FINAL_SCENE");
    }
    return true;
}
void PlanningRuntime::updateHumanReport() {
    human_report_ = CurrentHumanReport{};
    if (!observedReady()) {
        human_report_.reason = runtime_.human_reason;
        return;
    }
    if (!measured_) {
        human_report_.reason = "WAITING_FOR_FEEDBACK";
        return;
    }
    const auto report = scene_->humanClearance(*measured_);
    if (!report) {
        human_report_.reason = "HUMAN_GEOMETRY_UNKNOWN";
        return;
    }
    human_report_.clearance_m = report->nearest.clearance_m;
    human_report_.status =
        report->nearest.clearance_m <= options_.collision.human_margin_m ? "NEAR" : "FAR";
    human_report_.reason.clear();
    human_report_.robot_geom = scene_->geometryName(report->geom_id);
    if (report->nearest.capsule < human_.capsules.size()) {
        const auto& capsule = human_.capsules[report->nearest.capsule];
        human_report_.body_id = capsule.body_id;
        human_report_.segment_id = capsule.segment_id;
    }
}

std::optional<std::string> PlanningRuntime::humanGuard(bool check_human) {
    if (!check_human)
        return validateRetainedRoute();
    if (runtime_.simulation_only_ignore_unknown && runtime_.freshEmptyHumanScene(now()) &&
        (runtime_.human_margin_waiting_for_data || runtime_.human_margin_recovery_active)) {
        const bool active = runtime_.stopRequired() || runtime_.pending_action == "RELEASE";
        runtime_.human_margin_waiting_for_data = false;
        invalidatePath();
        if (active)
            return "HUMAN_RETREAT_CLEAR";
    }
    if (runtime_.human_margin_recovery_active)
        return guardMarginRetreat();
    if (!observedReady()) {
        human_report_ = CurrentHumanReport{};
        human_report_.reason = runtime_.human_reason;
        if (runtime_.human_margin_waiting_for_data)
            return "HUMAN_RETREAT_DATA_UNKNOWN";
        const bool empty = runtime_.freshEmptyHumanScene(now());
        if (empty && runtime_.simulation_only_ignore_unknown)
            runtime_.human_observed_since_empty = false;
        if (!empty && !runtime_.simulationCameraOptional())
            return waitForHuman(runtime_.human_status == "OBSERVED" ? "DATA_EXPIRED"
                                                                    : runtime_.human_reason,
                                "HUMAN_VISION_UNKNOWN");
        synchronizeHuman();
        retryHumanPlan();
        if (runtime_.human_validation_pending && !empty)
            return waitForHuman(runtime_.human_reason, "HUMAN_VISION_UNKNOWN");
        if (!runtime_.human_validation_pending && !runtime_.obstacle_validation_pending) {
            human_revision_ = scene_->revision();
            return std::nullopt;
        }
    } else
        synchronizeHuman();
    runtime_.human_margin_waiting_for_data = false;
    if (!feedbackReady()) {
        human_report_ = CurrentHumanReport{};
        human_report_.reason = "WAITING_FOR_FEEDBACK";
        if (!runtime_.human_paused_execution && !runtime_.human_validation_pending &&
            (current_path_ || runtime_.path_sent))
            invalidatePath();
        return "WAITING_FOR_FEEDBACK";
    }
    if (humanChecksEnabled()) {
        updateHumanReport();
        if (!observedReady())
            return waitForHuman("DATA_EXPIRED", "HUMAN_VISION_UNKNOWN");
        if (human_report_.status == "UNKNOWN") {
            if (scene_->state(*measured_).issue == StateIssue::InvalidJoints) {
                human_report_.reason = "INVALID_JOINTS";
                if (current_path_ || runtime_.path_sent)
                    invalidatePath();
                rememberHumanBlock();
                return "START_INVALID";
            }
            return waitForHuman("HUMAN_GEOMETRY_UNKNOWN", "HUMAN_VALIDATION_ERROR");
        }
        if (human_report_.status == "NEAR") {
            runtime_.human_path_validation_reason = "CURRENT_CLEARANCE";
            cancelRefresh("HUMAN_TOO_CLOSE");
            invalidatePath();
            rememberHumanBlock();
            return "HUMAN_TOO_CLOSE";
        }
    }
    retryHumanPlan();
    return validateRetainedRoute();
}
std::optional<std::string> PlanningRuntime::validateRetainedRoute() {
    if (!feedbackReady())
        return "WAITING_FOR_FEEDBACK";
    if (!obstaclesReady())
        return "WAITING_FOR_OBSTACLES";
    const auto revision = scene_->revision();
    const bool active = runtime_.stopRequired();
    const int cursor =
        active || runtime_.human_paused_execution ? candidateCursor() : next_waypoint_;
    const bool progress_pending = cursor > next_waypoint_;
    if (human_revision_ == revision && !runtime_.human_validation_pending &&
        !runtime_.obstacle_validation_pending && !progress_pending)
        return std::nullopt;
    auto path = current_path_;
    if (active || runtime_.human_paused_execution) {
        path.reset();
        if (executed_path_) {
            path = JointPath{*measured_};
            const auto first = std::min<std::size_t>(std::max(cursor, 0), executed_path_->size());
            path->insert(path->end(), executed_path_->begin() + first, executed_path_->end());
        }
    }
    if (runtime_.path_sent && runtime_.motion_status == "COMPLETED")
        path = JointPath{*measured_};
    if (!path) {
        if (active) {
            invalidatePath();
            rememberHumanBlock();
            return "HUMAN_PATH_BLOCKED";
        }
        human_revision_ = revision;
        runtime_.human_validation_pending = false;
        runtime_.human_path_validation_reason = "NO_PATH";
        runtime_.obstacle_validation_pending = false;
        return std::nullopt;
    }
    bool valid = false;
    try {
        const auto state = scene_->state(*measured_);
        if (state.issue == StateIssue::None)
            valid = validPath(*path);
        else {
            path_failed_ = true;
            rejection_.check = "CURRENT_STATE";
            rejection_.reason = issueName(state.issue);
            rejection_.clearance_m = state.human_clearance_m;
            rejection_.robot_geom = state.human_robot_geom;
            rejection_.waypoint = 0;
            rejection_.edge.reset();
        }
    } catch (const std::exception& error) {
        recordError("human path validation", error);
        return waitForHuman("COLLISION_CHECK_ERROR", "HUMAN_VALIDATION_ERROR");
    }
    if (humanChecksEnabled() && !observedReady())
        return waitForHuman("DATA_EXPIRED", "HUMAN_VISION_UNKNOWN");
    if (scene_->revision() != revision)
        return waitForHuman("ENVIRONMENT_CHANGED", "HUMAN_VALIDATION_PENDING");
    if (!valid) {
        const bool obstacle_changed = runtime_.obstacle_validation_pending;
        capturePathFailure(obstacle_changed ? "obstacle_update" : "human_guard", *path);
        runtime_.human_path_validation_reason = "PATH_COLLISION";
        runtime_.human_validation_pending = false;
        invalidatePath();
        rememberHumanBlock();
        return obstacle_changed ? "OBSTACLE_PATH_BLOCKED" : "HUMAN_PATH_BLOCKED";
    }
    if (progress_pending) {
        if (!feedbackReady() || !obstaclesReady())
            return !feedbackReady() ? "WAITING_FOR_FEEDBACK" : "WAITING_FOR_OBSTACLES";
        next_waypoint_ = cursor;
        progress_reason_ = "SEGMENT_PROGRESS_VALIDATED";
    }
    if (runtime_.human_paused_execution) {
        current_path_ = *path;
        runtime_.planning_required = false;
        runtime_.path_sent = false;
        runtime_.human_paused_execution = false;
    }
    human_revision_ = revision;
    runtime_.human_validation_pending = false;
    runtime_.obstacle_validation_pending = false;
    runtime_.human_path_validation_reason = "CLEAR";
    return std::nullopt;
}
bool PlanningRuntime::prepareMarginRetreat(double time) {
    if (!runtime_.human_margin_recovery_enabled || !runtime_.execute_path || runtime_.fault ||
        runtime_.motion_status != "STOPPED" || !runtime_.stop_owned || runtime_.pending_action ||
        !feedbackReady() || !obstaclesReady())
        return false;
    if (velocity_ && maxError(*velocity_, JointState{}) >
                         runtime_.recovery_stability_tolerance / runtime_.recovery_settle_time) {
        retreat_reason_ = "ROBOT_STILL_MOVING";
        return false;
    }
    const auto revision = scene_->revision();
    if ((margin_attempt_revision_ == revision && margin_attempt_joints_ &&
         margin_attempt_ready_ == observedReady() &&
         maxError(*measured_, *margin_attempt_joints_) <= runtime_.recovery_stability_tolerance) ||
        (margin_attempt_time_ && time - *margin_attempt_time_ < runtime_.recovery_settle_time))
        return false;
    margin_attempt_revision_ = revision;
    margin_attempt_joints_ = measured_;
    margin_attempt_time_ = time;
    try {
        const auto retreat = scene_->marginRetreat(*measured_, 32, options_.max_segment_delta_rad,
                                                   options_.max_joint_delta_rad);
        margin_attempt_ready_ = observedReady();
        margin_search_ = retreat;
        retreat_reason_ = retreat.reason;
        const auto& path = retreat.path;
        if (!path.empty())
            retreat_reason_ = "RETREAT_REVALIDATION_FAILED";
        if (path.size() != 2 || path.front() != *measured_ ||
            maxError(path.front(), path.back()) >
                std::min(options_.max_joint_delta_rad, options_.max_segment_delta_rad))
            return false;
        const auto initial = scene_->marginState(*measured_),
                   endpoint = scene_->marginState(path.back());
        if (!scene_->marginTransition(path.front(), path.back()) || !initial || !endpoint ||
            (endpoint->status == "NEAR" &&
             endpoint->clearance_m - initial->clearance_m < options_.collision.static_margin_m) ||
            revision != scene_->revision() || !observedReady() || !feedbackReady() ||
            !obstaclesReady())
            return false;
        current_path_ = path;
        goal_ = path.back();
        runtime_.path_sent = false;
        runtime_.planning_required = false;
        runtime_.human_margin_recovery_active = true;
        retreat_reason_ = "NONE";
        margin_previous_ = measured_;
        runtime_.human_replan_blocked = false;
        return true;
    } catch (const std::exception& error) {
        recordError("human margin retreat search", error);
        margin_attempt_ready_ = observedReady();
        retreat_reason_ = "RETREAT_CHECK_ERROR";
        return false;
    }
}
std::optional<std::string> PlanningRuntime::guardMarginRetreat() {
    updateHumanReport();
    if (!observedReady()) {
        waitForMarginData();
        invalidatePath();
        return "HUMAN_RETREAT_DATA_UNKNOWN";
    }
    if (!feedbackReady() || !obstaclesReady()) {
        invalidatePath();
        return !feedbackReady() ? "WAITING_FOR_FEEDBACK" : "WAITING_FOR_OBSTACLES";
    }
    if (!runtime_.stopRequired() && velocity_ &&
        maxError(*velocity_, JointState{}) >
            runtime_.recovery_stability_tolerance / runtime_.recovery_settle_time) {
        waitForMarginData();
        invalidatePath();
        return "WAITING_FOR_ROBOT_SETTLE";
    }
    try {
        const auto state = scene_->marginState(*measured_);
        if (!state)
            throw std::invalid_argument("Cannot establish fresh non-contact retreat state");
        if (state->status == "FAR") {
            const bool active = runtime_.stopRequired() || runtime_.pending_action == "RELEASE";
            invalidatePath();
            return active ? std::optional<std::string>("HUMAN_RETREAT_CLEAR") : std::nullopt;
        }
        if (runtime_.stopRequired()) {
            const auto previous =
                margin_previous_ ? scene_->marginState(*margin_previous_) : std::nullopt;
            if (!previous ||
                !nonWorseningPairs(*previous, *state, options_.collision.human_margin_m))
                throw std::invalid_argument("Measured robot motion reduced human clearance");
        }
        if (!current_path_ || !scene_->marginState(current_path_->back()) ||
            !scene_->marginTransition(*measured_, current_path_->back()))
            throw std::invalid_argument("Retreat no longer safe");
    } catch (const std::exception& error) {
        recordError("human margin retreat validation", error);
        waitForMarginData();
        invalidatePath();
        return "HUMAN_RETREAT_UNSAFE";
    }
    margin_previous_ = measured_;
    return std::nullopt;
}

bool PlanningRuntime::prepareContactRecovery() {
    if (runtime_.human_avoidance_enabled || runtime_.safe_recovery_attempted ||
        !runtime_.execute_path || !measured_)
        return false;
    runtime_.safe_recovery_attempted = true;
    auto path = scene_->contactRetreat(*measured_, 12, options_.max_segment_delta_rad);
    if (path.size() < 2 || maxError(path.front(), *measured_) > .01)
        return false;
    const auto revision = scene_->revision();
    auto state = scene_->contactState(path.front());
    if (!state)
        return false;
    for (std::size_t i = 1; i < path.size(); ++i) {
        if (!scene_->contactTransition(path[i - 1], path[i], state))
            return false;
        state = scene_->contactState(path[i]);
        if (!state)
            return false;
    }
    if (scene_->revision() != revision || scene_->state(path.back()).issue != StateIssue::None)
        return false;
    current_path_ = path;
    goal_.reset();
    runtime_.path_sent = false;
    runtime_.safe_recovery_active = true;
    runtime_.safe_recovery_revision = revision;
    recovery_initial_ = scene_->contactState(path.front());
    runtime_.recovery_blocked = false;
    return true;
}
bool PlanningRuntime::prepareSafePosition() {
    if (!runtime_.execute_path || !feedbackReady() || !obstaclesReady() || !scene_->ready())
        return false;
    try {
        const auto revision = scene_->revision();
        if (staging_revision_ == revision || scene_->state(*measured_).issue != StateIssue::None)
            return false;
        std::vector<std::pair<double, int>> candidates;
        for (std::size_t i = 0; i < roadmap_.joints.size(); ++i) {
            const double delta = maxError(roadmap_.joints[i], *measured_);
            if (delta > .05 && delta <= options_.max_joint_delta_rad)
                candidates.emplace_back(delta, i);
        }
        std::stable_sort(candidates.begin(), candidates.end());
        for (std::size_t i = 0; i < std::min<std::size_t>(40, candidates.size()); ++i) {
            if (!feedbackReady() || !obstaclesReady() || !scene_->ready())
                return false;
            const auto goal = roadmap_.joints[candidates[i].second];
            if (scene_->state(goal).issue != StateIssue::None ||
                scene_->edge(*measured_, goal).status != EdgeCheck::Status::Clear)
                continue;
            const JointPath path{*measured_, goal};
            if (!validPath(preparePath(path)))
                continue;
            if (scene_->revision() != revision || !feedbackReady() || !obstaclesReady() ||
                !scene_->ready())
                return false;
            current_path_ = path;
            goal_ = goal;
            runtime_.path_sent = false;
            runtime_.planning_required = false;
            runtime_.safe_position_active = true;
            staging_revision_ = revision;
            runtime_.human_replan_blocked = false;
            runtime_.recovery_blocked = false;
            return true;
        }
        if (scene_->revision() == revision && feedbackReady() && obstaclesReady() &&
            scene_->ready())
            staging_revision_ = revision;
        return false;
    } catch (const std::exception& error) {
        recordError("safe-position search", error);
        return false;
    }
}
PlanningDecision PlanningRuntime::recover(double time) {
    if (!feedbackReady() || !obstaclesReady())
        return decision("RECOVERY_WAITING_FOR_FEEDBACK");
    if (!runtime_.target_base) {
        setFault();
        return decision("RECOVERY_NO_TARGET");
    }
    if (!recovery_anchor_ ||
        maxError(*measured_, *recovery_anchor_) > runtime_.recovery_stability_tolerance) {
        setRecoveryAnchor(*measured_, time);
        return decision("RECOVERY_SETTLING");
    }
    if (!recovery_began_ || time - *recovery_began_ < runtime_.recovery_settle_time)
        return decision("RECOVERY_SETTLING");
    if (!recoveryStateSafe()) {
        setFault();
        return decision("RECOVERY_UNSAFE");
    }
    runtime_.planning_required = false;
    try {
        auto goal = selectGoal();
        bool planned = goal && finishBlockingRoute(*goal);
        if (!planned && goal && graph_reason_ == "NO_GRAPH_PATH") {
            auto settings = options_.goals;
            settings.require_human = options_.human_enabled;
            settings.observation_has_capsules = !human_.capsules.empty();
            settings.empty_until_s = runtime_.human_empty_until;
            settings.body_name = options_.tool_frame;
            GoalSearch search(
                goal_dataset_, goal_state_, scene_->clone(),
                Eigen::Vector3d((*runtime_.target_base)[0], (*runtime_.target_base)[1],
                                (*runtime_.target_base)[2]),
                options_.goal_tolerance_m, options_.target_clearance_m, settings, measured_);
            GraphGoalAttempts attempts(options_.max_goal_candidates);
            attempts.add(*goal);
            while (!search.done() && !attempts.full()) {
                const auto alternative = search.advance();
                if (!alternative || attempts.add(*alternative) != GoalAttempt::Accepted)
                    continue;
                if (finishBlockingRoute(*alternative)) {
                    goal = alternative;
                    planned = true;
                    break;
                }
                if (graph_reason_ != "NO_GRAPH_PATH")
                    break;
            }
        }
        if (!planned) {
            setFault();
            return decision("RECOVERY_NO_PATH");
        }
        const auto prepared = preparePath(*current_path_);
        if (!feedbackReady() || !obstaclesReady())
            return decision("RECOVERY_WAITING_FOR_FEEDBACK");
        if (failed_path_ && failed_path_->size() == prepared.size()) {
            bool same = true;
            for (std::size_t i = 1; i < prepared.size(); ++i)
                same = same && maxError(prepared[i], (*failed_path_)[i]) <= .02;
            if (same) {
                setFault();
                return decision("RECOVERY_SAME_PATH");
            }
        }
        goal_ = goal;
        runtime_.path_sent = false;
        runtime_.stop_owned = true;
        return send("RELEASE", "WAITING_FOR_RELEASE");
    } catch (const std::exception& error) {
        recordError("recovery planning", error);
        setFault();
        return decision("RECOVERY_PLANNING_ERROR");
    }
}
} // namespace planning
