#include "planning/rrt/rrt_fallback.hh"

#include "planning/path/path_validation.hh"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace planning {

double rrtSceneExpiry(std::optional<double> valid_until_s, std::optional<double> received_at_s,
                      std::optional<double> expires_at_s, double timeout_s) {
    if (valid_until_s) {
        return *valid_until_s;
    }
    if (!received_at_s) {
        return -std::numeric_limits<double>::infinity();
    }
    return std::min(*received_at_s + timeout_s,
                    expires_at_s.value_or(std::numeric_limits<double>::infinity()));
}

bool rrtSceneReady(std::string_view human_data_kind, bool obstacles_enabled, bool has_capsules,
                   double expires_at_s, const std::function<double()>& monotonic_now,
                   const std::function<bool()>& observed_ready) {
    if (human_data_kind == "EMPTY" || human_data_kind == "SIMULATION_CAMERA_OPTIONAL") {
        return !obstacles_enabled && !has_capsules && monotonic_now() < expires_at_s;
    }
    return obstacles_enabled && observed_ready();
}

std::pair<RrtJobGate, double> checkRrtJob(const std::function<bool()>& scene_ready,
                                           double request_deadline_s,
                                           const std::function<double()>& monotonic_now) {
    if (!scene_ready()) {
        return {RrtJobGate::HumanVisionUnknown, 0.0};
    }
    const double remaining_s = request_deadline_s - monotonic_now();
    if (remaining_s <= 0.0) {
        return {RrtJobGate::BudgetExhausted, remaining_s};
    }
    return {RrtJobGate::Ready, remaining_s};
}

RrtJobGate checkRrtResult(const std::function<bool()>& scene_ready, bool search_paused, bool failed,
                          double total_budget_s, double request_deadline_s,
                          const std::function<double()>& elapsed,
                          const std::function<double()>& monotonic_now) {
    if (!scene_ready()) {
        return RrtJobGate::HumanVisionUnknown;
    }
    // A paused slice can resume within the deadline of its original request.
    if ((!search_paused && elapsed() >= total_budget_s) ||
        (!failed && monotonic_now() >= request_deadline_s)) {
        return RrtJobGate::BudgetExhausted;
    }
    return RrtJobGate::Ready;
}

RrtJobOutcome runRrtJob(std::string_view kind, double request_deadline_s,
                        const std::function<void()>& restore,
                        const std::function<bool()>& scene_ready,
                        const std::function<std::string(double)>& search,
                        const std::function<void()>& validate,
                        const std::function<double()>& total_budget,
                        const std::function<double()>& elapsed,
                        const std::function<double()>& monotonic_now) {
    restore();
    const auto [admission, remaining_s] = checkRrtJob(scene_ready, request_deadline_s, monotonic_now);
    if (admission != RrtJobGate::Ready) return {admission, false};

    bool paused = false;
    if (kind == "search") {
        paused = search(remaining_s) == "SEARCH_PAUSED";
    } else if (kind == "validate") {
        validate();
    } else {
        throw std::invalid_argument("Unknown shadow job kind");
    }
    const auto gate = checkRrtResult(scene_ready, paused, false, total_budget(),
                                     request_deadline_s, elapsed, monotonic_now);
    return {gate, true};
}

RrtDelivery assessRrtDelivery(double now_s, double snapshot_expiry_s, double job_deadline_s,
                             double request_deadline_s, const JointState& measured,
                             const JointState& certified_start, std::int64_t scene_revision,
                             std::int64_t live_revision) {
    if (now_s >= snapshot_expiry_s || now_s >= job_deadline_s) {
        return {"VALIDATION_SNAPSHOT_EXPIRED", 0.0, false};
    }
    if (rrtStartMoved(measured, certified_start)) {
        return {"START_MOVED", 0.0, false};
    }
    return {std::nullopt, std::min(snapshot_expiry_s, request_deadline_s),
            scene_revision != live_revision};
}

JointPath prepareRrtHandoff(JointPath path, const JointState& measured_start,
                            double max_segment_delta_rad,
                            const std::function<bool()>& human_data_ready,
                            const std::function<bool(const JointPath&)>& validate_path) {
    if (!human_data_ready()) {
        throw std::invalid_argument("Human Vision data unavailable");
    }
    if (path.empty()) {
        throw std::invalid_argument("Invalid execution path");
    }
    path.front() = measured_start;
    auto prepared = interpolateExecutionPath(path, max_segment_delta_rad);
    if (!validate_path(prepared)) {
        throw std::invalid_argument("Execution path failed collision validation");
    }
    return prepared;
}

std::optional<std::string> rrtPathIssue(const JointPath& path, const JointState& start,
                                        const JointState& goal, std::size_t max_waypoints) {
    if (path.size() < 2 || path.size() > max_waypoints) {
        return "INVALID_SHAPE";
    }
    const auto finite_configuration = [](const JointState& joints) {
        return std::all_of(joints.begin(), joints.end(), [](double joint) {
            return std::isfinite(joint);
        });
    };
    if (!finite_configuration(start) ||
        !std::all_of(path.begin(), path.end(), finite_configuration)) {
        return "NON_FINITE";
    }
    if (path.front() != start) {
        return "START_MISMATCH";
    }
    if (path.back() != goal) {
        return "GOAL_MISMATCH";
    }
    return std::nullopt;
}

std::optional<std::string> rrtPreparedPathIssue(
    const JointPath& path, const JointState& start, const JointState& goal,
    const JointState& lower, const JointState& upper, double max_segment_delta_rad
) {
    if (const auto issue = rrtPathIssue(path, start, goal, 10000)) {
        return issue;
    }
    for (const auto& joints : path) {
        for (std::size_t joint = 0; joint < joints.size(); ++joint) {
            if (joints[joint] < lower[joint] || joints[joint] > upper[joint]) {
                return "JOINT_LIMIT";
            }
        }
    }
    for (std::size_t waypoint = 1; waypoint < path.size(); ++waypoint) {
        for (std::size_t joint = 0; joint < start.size(); ++joint) {
            const double delta_rad = path[waypoint][joint] - path[waypoint - 1][joint];
            if (std::abs(delta_rad) > max_segment_delta_rad + 1e-9) {
                return "SEGMENT_TOO_LARGE";
            }
        }
    }
    return std::nullopt;
}

bool rrtStartMoved(const JointState& measured, const JointState& expected) {
    constexpr double tolerance_rad = 0.01;
    for (std::size_t joint = 0; joint < measured.size(); ++joint) {
        if (std::abs(measured[joint] - expected[joint]) > tolerance_rad) {
            return true;
        }
    }
    return false;
}

double rrtWorkAllowance(double requested_s, double request_deadline_s,
                        double scene_expiry_s, double now_s) {
    return std::min({requested_s, request_deadline_s - now_s, scene_expiry_s - now_s});
}

std::pair<bool, std::optional<std::string>> RrtCoordinatorState::admitFallback(
    std::int64_t sequence, double request_deadline_s, double now_s, double retry_interval_s,
    const std::function<std::optional<std::string>()>& context_issue
) {
    if (sequence <= last_sequence) return {false, std::nullopt};
    auto issue = context_issue();
    if (!issue && now_s >= request_deadline_s) issue = "TIME_BUDGET_EXHAUSTED";
    if (issue) {
        last_sequence = sequence;
        return {false, issue};
    }

    // A request held by cooldown remains eligible on the next poll.
    if (now_s - last_started_s < retry_interval_s) return {false, std::nullopt};
    last_sequence = sequence;
    return {true, std::nullopt};
}

void RrtCoordinatorState::setRequestDeadline(
    double request_deadline_s, double now_s, double fallback_budget_s
) {
    deadline_s = std::min(request_deadline_s, now_s + fallback_budget_s);
}

void RrtCoordinatorState::markSubmitted(double now_s) {
    discard_reason.reset();
    last_started_s = now_s;
    retry_count = 0;
}

std::optional<std::string> RrtCoordinatorState::rejectInFlight(
    std::optional<std::string> issue, double now_s
) {
    // Report only the first rejection while the transport drains the job.
    if (discard_reason) return std::nullopt;
    if (!issue && now_s >= deadline_s.value()) issue = "TIME_BUDGET_EXHAUSTED";
    discard_reason = std::move(issue);
    return discard_reason;
}

RrtWorkWindow RrtCoordinatorState::searchWindow(
    double requested_s, double scene_expiry_s, double now_s
) const {
    const double deadline = deadline_s.value();
    return {rrtWorkAllowance(requested_s, deadline, scene_expiry_s, now_s),
            std::min(deadline, scene_expiry_s)};
}

RrtWorkWindow RrtCoordinatorState::validationWindow(
    double requested_s, double scene_expiry_s, double now_s
) const {
    const double allowance = rrtWorkAllowance(requested_s * (1.0 + 0.5 * retry_count),
                                               deadline_s.value(), scene_expiry_s, now_s);
    return {allowance, now_s + allowance};
}

bool rrtMotionIdle(std::string_view status, bool owns_stop) {
    return status == "IDLE" || status == "COMPLETED" || (status == "STOPPED" && owns_stop);
}

std::optional<std::string> rrtCandidateContextIssue(
    double now_s, double deadline_s, double expires_at_s, bool target_matches,
    const std::function<bool()>& inputs_ready, const std::function<bool()>& motion_allows_rrt
) {
    if (now_s >= deadline_s || now_s >= expires_at_s) {
        return "VALIDATION_SNAPSHOT_EXPIRED";
    }
    if (!target_matches) {
        return "TARGET_CHANGED";
    }
    if (!inputs_ready()) {
        return "INPUTS_STALE";
    }
    if (!motion_allows_rrt()) {
        return "MOTION_CONTEXT_CHANGED";
    }
    return std::nullopt;
}

std::optional<std::string> rrtRevalidationContextIssue(
    double now_s, double deadline_s, const std::function<bool()>& inputs_ready,
    const std::function<bool()>& same_scene, const std::function<bool()>& target_matches,
    const std::function<bool()>& start_moved, const std::function<bool()>& motion_allows_rrt
) {
    if (now_s >= deadline_s) {
        return "TIME_BUDGET_EXHAUSTED";
    }
    if (!inputs_ready()) {
        return "INPUTS_STALE";
    }
    if (!same_scene()) {
        return "ENVIRONMENT_CHANGED";
    }
    if (!target_matches()) {
        return "TARGET_CHANGED";
    }
    if (start_moved()) {
        return "START_MOVED";
    }
    if (!motion_allows_rrt()) {
        return "MOTION_CONTEXT_CHANGED";
    }
    return std::nullopt;
}

std::optional<std::string> rrtInFlightContextIssue(
    bool attempt_current, bool target_matches, const std::function<bool()>& motion_allows_rrt,
    const std::function<bool()>& feedback_ready, const std::function<bool()>& obstacles_ready,
    const std::function<bool()>& start_moved, const std::function<bool()>& human_ready
) {
    if (!attempt_current) {
        return "PLANNING_ATTEMPT_SUPERSEDED";
    }
    if (!target_matches) {
        return "TARGET_CHANGED";
    }
    if (!motion_allows_rrt()) {
        return "MOTION_CONTEXT_CHANGED";
    }
    if (!feedback_ready()) {
        return "FEEDBACK_STALE";
    }
    if (!obstacles_ready()) {
        return "OBSTACLES_STALE";
    }
    if (start_moved()) {
        return "START_MOVED";
    }
    if (!human_ready()) {
        return "HUMAN_VISION_UNKNOWN";
    }
    return std::nullopt;
}

bool rrtFeedbackNeedsRepair(std::string_view reason) {
    return reason == "VALIDATION_FAILED";
}

RrtManagerAction chooseRrtManagerAction(std::string_view reason, bool has_retry_candidate,
                                       const std::function<bool()>& retry_allowed) {
    if (reason == "NONE") {
        return RrtManagerAction::Accept;
    }

    const bool can_retry_reason =
        rrtFeedbackNeedsRepair(reason) || reason == "TIME_BUDGET_EXHAUSTED" ||
        reason == "ENVIRONMENT_CHANGED";
    // Collision failure needs new branches. A timeout or newer scene can recheck the candidate.
    if (has_retry_candidate && can_retry_reason && retry_allowed()) {
        return rrtFeedbackNeedsRepair(reason) ? RrtManagerAction::Repair : RrtManagerAction::Revalidate;
    }

    if (reason == "ENVIRONMENT_CHANGED" || reason == "TARGET_CHANGED" || reason == "START_MOVED" ||
        reason == "MOTION_CONTEXT_CHANGED" || reason == "INPUTS_STALE") {
        return RrtManagerAction::Replan;
    }
    return RrtManagerAction::Fail;
}

RrtWorkerAction chooseRrtWorkerAction(std::string_view job_kind, std::string_view reason) {
    if (reason == "SEARCH_PAUSED") {
        return RrtWorkerAction::ContinueSearch;
    }
    if (job_kind == "validate" &&
        (rrtFeedbackNeedsRepair(reason) || reason == "TIME_BUDGET_EXHAUSTED")) {
        return RrtWorkerAction::RetryValidation;
    }
    if (reason != "NONE") {
        return RrtWorkerAction::Reject;
    }
    return job_kind == "search" ? RrtWorkerAction::ValidateCandidate : RrtWorkerAction::Deliver;
}

}  // namespace planning
