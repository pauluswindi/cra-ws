#pragma once

#include "planning/joint_state.hh"

#include <functional>
#include <limits>
#include <cstddef>
#include <cstdint>
#include <string>
#include <optional>
#include <string_view>
#include <utility>

namespace planning {

enum class RrtJobGate { Ready, HumanVisionUnknown, BudgetExhausted };

double rrtSceneExpiry(std::optional<double> valid_until_s, std::optional<double> received_at_s,
                      std::optional<double> expires_at_s, double timeout_s);

bool rrtSceneReady(std::string_view human_data_kind, bool obstacles_enabled, bool has_capsules,
                   double expires_at_s, const std::function<double()>& monotonic_now,
                   const std::function<bool()>& observed_ready);

std::pair<RrtJobGate, double> checkRrtJob(const std::function<bool()>& scene_ready,
                                           double request_deadline_s,
                                           const std::function<double()>& monotonic_now);
RrtJobGate checkRrtResult(const std::function<bool()>& scene_ready, bool search_paused, bool failed,
                          double total_budget_s, double request_deadline_s,
                          const std::function<double()>& elapsed,
                          const std::function<double()>& monotonic_now);

struct RrtJobOutcome {
    RrtJobGate gate;
    bool ran_job;
};

// Both search and validation run against the restored snapshot in the worker.
RrtJobOutcome runRrtJob(std::string_view kind, double request_deadline_s,
                        const std::function<void()>& restore,
                        const std::function<bool()>& scene_ready,
                        const std::function<std::string(double)>& search,
                        const std::function<void()>& validate,
                        const std::function<double()>& total_budget,
                        const std::function<double()>& elapsed,
                        const std::function<double()>& monotonic_now);

struct RrtDelivery {
    std::optional<std::string_view> rejection;
    double expires_at_s;
    bool requires_revalidation;
};

RrtDelivery assessRrtDelivery(double now_s, double snapshot_expiry_s, double job_deadline_s,
                             double request_deadline_s, const JointState& measured,
                             const JointState& certified_start, std::int64_t scene_revision,
                             std::int64_t live_revision);

JointPath prepareRrtHandoff(JointPath path, const JointState& measured_start, double max_segment_delta_rad,
                            const std::function<bool()>& human_data_ready,
                            const std::function<bool(const JointPath&)>& validate_path);

// A worker path must match its endpoints before it can be used as a candidate.
std::optional<std::string> rrtPathIssue(const JointPath& path, const JointState& start,
                                        const JointState& goal, std::size_t max_waypoints);
std::optional<std::string> rrtPreparedPathIssue(
    const JointPath& path, const JointState& start, const JointState& goal,
    const JointState& lower, const JointState& upper, double max_segment_delta_rad);
bool rrtStartMoved(const JointState& measured, const JointState& expected);
double rrtWorkAllowance(double requested_s, double request_deadline_s,
                        double scene_expiry_s, double now_s);

struct RrtWorkWindow {
    double allowance_s;
    double deadline_s;
};

// State shared by the observation and fallback coordinators. Transport and
// job payloads stay with the caller while this state owns admission and expiry.
class RrtCoordinatorState {
public:
    std::pair<bool, std::optional<std::string>> admitFallback(
        std::int64_t sequence, double request_deadline_s, double now_s, double retry_interval_s,
        const std::function<std::optional<std::string>()>& context_issue);
    void setRequestDeadline(double request_deadline_s, double now_s, double fallback_budget_s);
    void markSubmitted(double now_s);
    std::optional<std::string> rejectInFlight(std::optional<std::string> issue, double now_s);
    RrtWorkWindow searchWindow(double requested_s, double scene_expiry_s, double now_s) const;
    RrtWorkWindow validationWindow(double requested_s, double scene_expiry_s, double now_s) const;

    std::int64_t last_sequence = 0;
    double last_started_s = -std::numeric_limits<double>::infinity();
    std::optional<std::string> discard_reason;
    std::optional<double> deadline_s;
    int retry_count = 0;
};

bool rrtMotionIdle(std::string_view status, bool owns_stop);

std::optional<std::string> rrtCandidateContextIssue(
    double now_s, double deadline_s, double expires_at_s, bool target_matches,
    const std::function<bool()>& inputs_ready, const std::function<bool()>& motion_allows_rrt);
std::optional<std::string> rrtRevalidationContextIssue(
    double now_s, double deadline_s, const std::function<bool()>& inputs_ready,
    const std::function<bool()>& same_scene, const std::function<bool()>& target_matches,
    const std::function<bool()>& start_moved, const std::function<bool()>& motion_allows_rrt);
std::optional<std::string> rrtInFlightContextIssue(
    bool attempt_current, bool target_matches, const std::function<bool()>& motion_allows_rrt,
    const std::function<bool()>& feedback_ready, const std::function<bool()>& obstacles_ready,
    const std::function<bool()>& start_moved, const std::function<bool()>& human_ready);

enum class RrtManagerAction { Accept, Repair, Revalidate, Replan, Fail };
enum class RrtWorkerAction { ContinueSearch, RetryValidation, ValidateCandidate, Deliver, Reject };

RrtManagerAction chooseRrtManagerAction(std::string_view reason, bool has_retry_candidate,
                                       const std::function<bool()>& retry_allowed);
RrtWorkerAction chooseRrtWorkerAction(std::string_view job_kind, std::string_view reason);
bool rrtFeedbackNeedsRepair(std::string_view reason);

}  // namespace planning
