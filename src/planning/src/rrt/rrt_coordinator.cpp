#include "planning/rrt/rrt_coordinator.hh"
#include "planning/runtime.hh"
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace planning {
namespace {

RrtFallbackEvent reject(RrtFallbackPort& runtime, const std::string& reason,
                        bool include_worker_report = false) {
    runtime.reject(reason);
    RrtFallbackEvent event;
    event.event = "FALLBACK_REJECTED";
    event.reason = reason;
    event.include_worker_report = include_worker_report;
    return event;
}

RrtFallbackEvent validateCandidate(RrtCoordinatorState& state, RrtFallbackPort& runtime,
                                   const RrtCoordinatorSettings& settings) {
    const double now_s = runtime.now();
    const double expiry_s = runtime.captureScene();
    const auto window = state.validationWindow(settings.validation_budget_s, expiry_s, now_s);
    if (window.allowance_s <= 0.)
        return reject(runtime, "TIME_BUDGET_EXHAUSTED");
    runtime.submitValidation(window);
    RrtFallbackEvent event;
    event.event = "VALIDATION_RETRIED";
    event.retry = state.retry_count;
    event.budget_s = window.allowance_s;
    return event;
}

RrtFallbackEvent resumeAfterValidation(RrtCoordinatorState& state, RrtFallbackPort& runtime,
                                       const RrtCoordinatorSettings& settings,
                                       const std::string& reason) {
    ++state.retry_count;
    RrtFallbackEvent event;
    if (!rrtFeedbackNeedsRepair(reason)) {
        event = validateCandidate(state, runtime, settings);
    } else {
        const double now_s = runtime.now();
        const double expiry_s = runtime.captureScene();
        const auto window = state.searchWindow(settings.search_budget_s, expiry_s, now_s);
        if (window.allowance_s <= 0.)
            return reject(runtime, "TIME_BUDGET_EXHAUSTED");
        runtime.submitSearch(window, true);
        event.event = "SESSION_REPAIR_SUBMITTED";
    }
    event.validation_reason = reason;
    return event;
}

} // namespace

RrtScenePolicy selectRrtScenePolicy(std::string_view human_status, bool observed_ready,
                                    bool checks_enabled, bool has_capsules,
                                    double observed_expiry_s, std::optional<double> empty_until_s,
                                    double now_s,
                                    const std::function<bool()>& simulation_camera_optional) {
    if (human_status == "OBSERVED" && observed_ready)
        return {"OBSERVED", observed_expiry_s, checks_enabled};
    if (human_status == "EMPTY" && empty_until_s && now_s < *empty_until_s && !has_capsules) {
        return {"EMPTY", *empty_until_s, false};
    }
    if (simulation_camera_optional() && !checks_enabled && !has_capsules) {
        return {"SIMULATION_CAMERA_OPTIONAL", std::numeric_limits<double>::infinity(), false};
    }
    throw std::invalid_argument("No eligible human snapshot or simulation camera exemption");
}

std::optional<RrtFallbackEvent> pollRrtFallback(RrtCoordinatorState& state,
                                                RrtFallbackPort& runtime,
                                                const RrtCoordinatorSettings& settings) {
    for (double value : {settings.fallback_budget_s, settings.search_budget_s,
                         settings.validation_budget_s, settings.retry_interval_s}) {
        if (!std::isfinite(value) || value <= 0.)
            throw std::invalid_argument("Invalid RRT coordinator budgets");
    }
    const double now_s = runtime.now();
    if (runtime.hasWorker()) {
        const auto rejection = state.rejectInFlight(runtime.contextIssue(), now_s);
        if (rejection)
            return reject(runtime, *rejection);
        if (!runtime.workerReady())
            return std::nullopt;
        const auto result = runtime.takeWorkerResult();
        if (state.discard_reason) {
            RrtFallbackEvent event;
            event.event = "DISCARDED";
            event.disposition = *state.discard_reason;
            return event;
        }
        RrtFallbackEvent event;
        event.event = "RESULT";
        event.reason = result.reason;
        event.include_worker_report = true;
        switch (chooseRrtWorkerAction(result.kind, result.reason)) {
        case RrtWorkerAction::ContinueSearch: {
            const double expiry_s = runtime.captureScene();
            const auto window = state.searchWindow(settings.search_budget_s, expiry_s, now_s);
            if (window.allowance_s <= 0.)
                return reject(runtime, "TIME_BUDGET_EXHAUSTED");
            runtime.continueSearch(window);
            event.event = "SEARCH_CONTINUED";
            return event;
        }
        case RrtWorkerAction::RetryValidation:
            return resumeAfterValidation(state, runtime, settings, result.reason);
        case RrtWorkerAction::Reject:
            return reject(runtime, result.reason, true);
        case RrtWorkerAction::ValidateCandidate: {
            const auto attempt = runtime.attempt();
            if (rrtPathIssue(result.path, attempt.start, attempt.goal, 3000)) {
                return reject(runtime, "ENDPOINT_MISMATCH");
            }
            runtime.setCandidate(result.path);
            const auto submitted = validateCandidate(state, runtime, settings);
            if (submitted.event == "FALLBACK_REJECTED")
                return submitted;
            event.event = "LATEST_VALIDATION_SUBMITTED";
            return event;
        }
        case RrtWorkerAction::Deliver:
            break;
        }
        const auto certificate = runtime.certificateContext();
        const auto delivery = assessRrtDelivery(
            now_s, certificate.snapshot_expiry_s, certificate.job_deadline_s,
            state.deadline_s.value(), certificate.measured, certificate.certified_start,
            certificate.scene_revision, certificate.live_revision);
        if (delivery.rejection)
            return reject(runtime, std::string(*delivery.rejection));
        runtime.deliver(result.prepared_path, certificate, delivery.expires_at_s);
        event.event = delivery.requires_revalidation ? "CANDIDATE_REVALIDATION_REQUIRED"
                                                     : "FALLBACK_VALIDATED";
        event.points = static_cast<int>(result.prepared_path.size());
        return event;
    }
    if (!runtime.requestPending())
        return std::nullopt;
    if (const auto feedback = runtime.takeFeedback()) {
        if (const auto issue = runtime.contextIssue())
            return reject(runtime, *issue);
        if (now_s >= state.deadline_s.value())
            return reject(runtime, "TIME_BUDGET_EXHAUSTED");
        runtime.setCandidate(feedback->candidate);
        return resumeAfterValidation(state, runtime, settings, feedback->reason);
    }
    const auto request = runtime.request();
    const auto [admitted, rejection] = state.admitFallback(request.sequence, request.deadline_s,
                                                           now_s, settings.retry_interval_s, [&] {
                                                               runtime.retainRequest();
                                                               return runtime.contextIssue();
                                                           });
    if (!admitted) {
        if (rejection)
            return reject(runtime, *rejection);
        return std::nullopt;
    }
    if (runtime.takeWaitingRetry())
        runtime.updateRequestDeadline(now_s + settings.fallback_budget_s);
    runtime.retainRequest();
    const double expiry_s = runtime.captureScene();
    state.setRequestDeadline(runtime.request().deadline_s, now_s, settings.fallback_budget_s);
    const auto window = state.searchWindow(settings.search_budget_s, expiry_s, now_s);
    if (window.allowance_s <= 0.)
        return reject(runtime, "TIME_BUDGET_EXHAUSTED");
    state.markSubmitted(now_s);
    runtime.clearCandidate();
    runtime.markManagerRetry(now_s + settings.retry_interval_s);
    runtime.submitSearch(window, false);
    RrtFallbackEvent event;
    event.event = "SEARCH_SUBMITTED";
    event.scene_revision = runtime.capturedRevision();
    return event;
}

PlanningDecision PlanningRuntime::startRrt(const JointState& goal, const std::string& trigger) {
    if (!rrtHumanReady()) {
        setRrtBlock("HUMAN_VISION_UNKNOWN");
        rememberHumanBlock();
        return decision("RRT_HUMAN_VISION_UNKNOWN");
    }
    if (scene_->state(*measured_).issue != StateIssue::None) {
        setRrtBlock("START_INVALID");
        rememberHumanBlock();
        return decision("START_INVALID");
    }
    const auto goal_state = scene_->state(goal);
    if (goal_state.issue != StateIssue::None) {
        setRrtBlock("GOAL_INVALID");
        rememberHumanBlock();
        return decision(goal_state.issue == StateIssue::HumanNear ? "TARGET_BLOCKED_BY_HUMAN"
                                                                  : "GOAL_UNREACHABLE");
    }
    if (requestFallback(goal, trigger))
        return decision("RRT_SEARCHING");
    if (refresh_pending_)
        return waitForRefresh();
    rememberHumanBlock();
    return decision("RRT_NOT_READY");
}
bool PlanningRuntime::requestFallback(const JointState& goal, const std::string& trigger) {
    const auto issue = rrtAdmissionIssue(
        options_.planner_mode, runtime_.rrt_fallback_enabled, runtime_.execute_path, true,
        runtime_.fault,
        runtime_.recovery_pending || runtime_.resume_after_fault || runtime_.safe_recovery_active ||
            runtime_.safe_position_active || runtime_.human_margin_recovery_active,
        {runtime_.motion_status.value_or(""), runtime_.motion_active,
         runtime_.pending_action.has_value(), runtime_.stop_owned},
        [&] { return rrtHumanReady(); }, [&] { return feedbackReady(); },
        [&] { return obstaclesReady(); });
    runtime_.rrt_block_reason =
        issue ? std::optional<std::string>(std::string(*issue)) : std::nullopt;
    if (issue) {
        if (*issue == "FEEDBACK_STALE" || *issue == "OBSTACLES_STALE" ||
            *issue == "HUMAN_VISION_UNKNOWN") {
            refresh_pending_ = true;
            refresh_goal_ = goal;
            refresh_deadline_ = now() + options_.rrt.fallback_budget_s;
            refresh_generation_ = runtime_.target_generation;
            runtime_.planning_required = false;
        }
        return false;
    }
    double deadline = now() + options_.rrt.fallback_budget_s;
    if (refresh_deadline_)
        deadline = std::min(deadline, *refresh_deadline_);
    waiting_retry_ = now() < runtime_.rrt_retry_not_before;
    if (waiting_retry_)
        deadline = runtime_.rrt_retry_not_before + options_.rrt.fallback_budget_s;
    request_ =
        RrtAttempt{attempt_sequence_, runtime_.target_generation, *measured_, goal, deadline};
    rrt_trigger_ = trigger;
    refresh_pending_ = false;
    refresh_deadline_.reset();
    runtime_.rrt_fallback_pending = true;
    delivery_.reset();
    feedback_.reset();
    runtime_.rrt_last_reason = waiting_retry_ ? "WAITING_RETRY" : "WAITING";
    current_path_.reset();
    goal_.reset();
    runtime_.path_source.reset();
    runtime_.planning_required = false;
    return true;
}
std::optional<std::string> PlanningRuntime::refreshContextIssue(double time) {
    if (!refresh_pending_)
        return std::nullopt;
    if (!runtime_.target_base || runtime_.target_generation != refresh_generation_)
        return "TARGET_CHANGED";
    if (!refresh_deadline_ || time >= *refresh_deadline_)
        return "TIME_BUDGET_EXHAUSTED";
    if (runtime_.fault || runtime_.resume_after_fault || runtime_.recovery_pending)
        return "MOTION_CONTEXT_CHANGED";
    return std::nullopt;
}
void PlanningRuntime::cancelRefresh(const std::string& reason) {
    if (!refresh_pending_)
        return;
    refresh_pending_ = false;
    refresh_deadline_.reset();
    refresh_goal_.reset();
    runtime_.rrt_block_reason = reason;
    runtime_.planning_required = true;
}
PlanningDecision PlanningRuntime::waitForRefresh() {
    const std::string status = !feedbackReady()    ? "RRT_WAITING_FOR_FEEDBACK"
                               : !obstaclesReady() ? "RRT_WAITING_FOR_OBSTACLES"
                                                   : "RRT_WAITING_FOR_VISION";
    return runtime_.stopRequired() ? send("STOP", status) : decision(status);
}
PlanningDecision PlanningRuntime::pollRefresh() {
    if (!feedbackReady() || !obstaclesReady() || !rrtHumanReady())
        return waitForRefresh();
    const auto goal = refresh_goal_;
    if (!goal) {
        cancelRefresh("NO_GOAL");
        return decision("RRT_REPLANNING");
    }
    return startRrt(*goal, rrt_trigger_.empty() ? "INPUTS_REFRESHED" : rrt_trigger_);
}
std::optional<RrtFallbackEvent> PlanningRuntime::tickRrt() {
    try {
        if (options_.rrt_mode == "shadow")
            return tickShadow();
        return pollRrtFallback(rrt_state_, *this, options_.rrt);
    } catch (const std::exception& error) {
        recordError("RRT coordinator", error);
        worker_.cancel();
        if (attempt_)
            reject("WORKER_ERROR");
        RrtFallbackEvent event;
        event.event = "FALLBACK_REJECTED";
        event.reason = "WORKER_ERROR";
        return event;
    }
}
bool PlanningRuntime::hasWorker() const { return worker_pending_; }
bool PlanningRuntime::workerReady() {
    if (!completed_worker_)
        completed_worker_ = worker_.poll();
    return completed_worker_.has_value();
}
RrtCompletedJob PlanningRuntime::takeWorkerResult() {
    if (!workerReady())
        throw std::logic_error("RRT job not ready");
    worker_pending_ = false;
    auto result = std::move(*completed_worker_);
    completed_worker_.reset();
    RrtCompletedJob completed{worker_validation_ ? "validate" : "search", result.reason,
                              worker_validation_ ? JointPath{} : result.path,
                              worker_validation_ ? result.path : JointPath{}};
    if (!rrt_state_.discard_reason && options_.visualize_rrt && !worker_validation_) {
        visual_expiry_s_ = job_expiry_s_;
        visual_generation_ = attempt_->target_generation;
        visual_session_ = attempt_->sequence;
        visual_human_kind_ = job_human_kind_;
        visual_result_ = std::move(result);
    }
    return completed;
}
bool PlanningRuntime::requestPending() const {
    return runtime_.rrt_fallback_pending && request_.has_value();
}
RrtAttempt PlanningRuntime::request() const { return request_.value(); }
RrtAttempt PlanningRuntime::attempt() const { return attempt_.value(); }
void PlanningRuntime::retainRequest() { attempt_ = request_; }
std::optional<std::string> PlanningRuntime::contextIssue() {
    const bool current = requestPending() && attempt_ && request_->sequence == attempt_->sequence &&
                         !runtime_.planning_required;
    const bool target = attempt_ && runtime_.target_base &&
                        runtime_.target_generation == attempt_->target_generation;
    return rrtInFlightContextIssue(
        current, target,
        [&] {
            return !runtime_.fault && !runtime_.motion_active && !runtime_.pending_action &&
                   !runtime_.recovery_pending && !runtime_.resume_after_fault &&
                   !runtime_.safe_recovery_active && !runtime_.safe_position_active &&
                   !runtime_.human_margin_recovery_active &&
                   rrtMotionIdle(runtime_.motion_status.value_or(""), runtime_.stop_owned);
        },
        [&] { return feedbackReady(); }, [&] { return obstaclesReady(); },
        [&] { return !measured_ || !attempt_ || rrtStartMoved(*measured_, attempt_->start); },
        [&] { return rrtHumanReady(); });
}
std::optional<RrtFeedback> PlanningRuntime::takeFeedback() {
    auto feedback = std::move(feedback_);
    feedback_.reset();
    return feedback;
}
bool PlanningRuntime::takeWaitingRetry() {
    const bool waiting = waiting_retry_;
    waiting_retry_ = false;
    return waiting;
}
void PlanningRuntime::updateRequestDeadline(double deadline) { request_->deadline_s = deadline; }
double PlanningRuntime::captureScene() {
    const auto policy = selectRrtScenePolicy(
        runtime_.human_status, observedReady(), humanChecksEnabled(), !human_.capsules.empty(),
        human_.observation.expires_at.value_or(0.), runtime_.human_empty_until, now(),
        [&] { return runtime_.simulationCameraOptional(); });
    captured_human_kind_ = policy.kind;
    captured_scene_ = scene_->withSamplingStep(.01);
    captured_revision_ = scene_->revision();
    captured_expiry_s_ = policy.expires_at_s;
    if (policy.kind != "OBSERVED")
        captured_scene_->observeHuman({{policy.kind, "", policy.expires_at_s}, {}}, false);
    // Revisions in a worker certificate refer to the live captured scene.
    captured_revision_ = scene_->revision();
    return captured_expiry_s_;
}
std::int64_t PlanningRuntime::capturedRevision() const { return captured_revision_; }
void PlanningRuntime::setCandidate(const JointPath& path) { candidate_ = path; }
void PlanningRuntime::clearCandidate() { candidate_.clear(); }
void PlanningRuntime::markManagerRetry(double time) { runtime_.rrt_retry_not_before = time; }
void PlanningRuntime::startWorker(RrtWorkWindow window, bool validation, bool repair) {
    if (worker_pending_)
        throw std::logic_error("RRT worker already in flight");
    worker_request_ = options_.worker;
    worker_request_.start = validation ? *measured_ : attempt_->start;
    worker_request_.goal = attempt_->goal;
    worker_request_.seed = attempt_->sequence;
    worker_request_.attempt = attempt_->sequence;
    worker_request_.target_generation = attempt_->target_generation;
    worker_request_.persistent = options_.rrt_mode != "shadow";
    worker_request_.repair = repair;
    worker_request_.validation_only = validation;
    worker_request_.candidate = validation ? candidate_ : JointPath{};
    worker_request_.max_segment_delta_rad = options_.max_segment_delta_rad;
    worker_request_.deadline_s = window.deadline_s;
    worker_request_.total_deadline_s = window.deadline_s;
    worker_request_.visualize = options_.visualize_rrt && !validation;
    worker_request_.projection_body = options_.tool_frame;
    if (options_.rrt_mode == "shadow" && !validation) {
        worker_request_.use_preference = true;
        worker_request_.selection_budget_s = options_.shadow_selection_budget_s;
        worker_request_.preference.preferred_clearance_m = options_.preferred_clearance_m;
        worker_request_.preference.search_budget_s = options_.preference_search_budget_s;
        worker_request_.deadline_s =
            std::min(window.deadline_s, now() + options_.rrt.search_budget_s);
    }
    job_revision_ = captured_revision_;
    job_human_kind_ = captured_human_kind_;
    job_expiry_s_ = captured_expiry_s_;
    job_deadline_s_ = window.deadline_s;
    job_start_ = worker_request_.start;
    worker_validation_ = validation;
    completed_worker_.reset();
    if (!validation && captured_human_kind_ == "OBSERVED" &&
        options_.planning_human_margin_m > options_.collision.human_margin_m) {
        captured_scene_ =
            planningSearchScene(*captured_scene_, .01, attempt_->goal);
    }
    worker_.submit(std::move(captured_scene_), worker_request_);
    worker_pending_ = true;
}
void PlanningRuntime::submitSearch(RrtWorkWindow window, bool repair) {
    window.deadline_s = std::min(window.deadline_s, now() + window.allowance_s);
    startWorker(window, false, repair);
}
void PlanningRuntime::continueSearch(RrtWorkWindow window) {
    submitSearch(window, worker_request_.repair);
}
void PlanningRuntime::submitValidation(RrtWorkWindow window) { startWorker(window, true, false); }
RrtCertificateContext PlanningRuntime::certificateContext() const {
    return {job_expiry_s_, job_deadline_s_, measured_.value(),
            job_start_,    job_revision_,   scene_->revision()};
}
void PlanningRuntime::deliver(const JointPath& path, const RrtCertificateContext& certificate,
                              double expiry) {
    delivery_ = Delivery{path,   certificate,        expiry,
                         "NONE", attempt_->sequence, attempt_->target_generation};
}
void PlanningRuntime::reject(const std::string& reason) {
    delivery_ = Delivery{{},
                         {},
                         0.,
                         reason,
                         attempt_ ? attempt_->sequence : 0,
                         attempt_ ? attempt_->target_generation : 0};
}
PlanningDecision PlanningRuntime::pollFallback() {
    if (!request_) {
        runtime_.rrt_fallback_pending = false;
        return decision("RRT_FAILED");
    }
    // An old worker may finish while a new target already owns the mailbox.
    if (delivery_ && (delivery_->sequence != request_->sequence ||
                      delivery_->target_generation != request_->target_generation))
        delivery_.reset();
    if (!delivery_ && now() < request_->deadline_s)
        return decision(waiting_retry_ ? "RRT_WAITING_RETRY" : "RRT_SEARCHING");
    std::string reason = delivery_ ? delivery_->reason : "TIME_BUDGET_EXHAUSTED";
    JointPath path;
    bool retry_candidate = false;
    if (reason == "NONE") {
        const auto issue = rrtCandidateContextIssue(
            now(), request_->deadline_s, delivery_->expiry_s,
            runtime_.target_base && runtime_.target_generation == request_->target_generation,
            [&] { return feedbackReady() && obstaclesReady() && rrtHumanReady(); },
            [&] {
                return !runtime_.resume_after_fault && !runtime_.motion_active &&
                       !runtime_.pending_action &&
                       rrtMotionIdle(runtime_.motion_status.value_or(""), runtime_.stop_owned);
            });
        if (issue)
            reason = *issue;
        else {
            path = delivery_->path;
            if (rrtPreparedPathIssue(path, delivery_->certificate.certified_start, request_->goal,
                                     scene_->arm().lower, scene_->arm().upper,
                                     options_.max_segment_delta_rad))
                reason = "INVALID_WORKER_PATH";
            else if (rrtStartMoved(*measured_, delivery_->certificate.certified_start) ||
                     rrtStartMoved(*measured_, request_->start))
                reason = "START_MOVED";
            else {
                retry_candidate = true;
                if (delivery_->certificate.scene_revision != scene_->revision()) {
                    const auto revision = scene_->revision();
                    const double deadline = std::min({now() + options_.manager_validation_budget_s,
                                                      request_->deadline_s, delivery_->expiry_s});
                    auto fine = scene_->withSamplingStep(.01);
                    path.front() = *measured_;
                    try {
                        path = interpolateExecutionPath(path, options_.max_segment_delta_rad);
                    } catch (const std::exception&) {
                        reason = "VALIDATION_FAILED";
                    }
                    if (reason == "NONE") {
                        PathValidation validation(path.size());
                        const auto ready = [&] {
                            return now() < deadline && fine->ready() &&
                                   scene_->revision() == revision;
                        };
                        if (!validation.run(
                                ready,
                                [&](int i) {
                                    return fine->state(path[i]).issue == StateIssue::None;
                                },
                                [&](int i) {
                                    return fine->edge(path[i], path[i + 1]).status ==
                                           EdgeCheck::Status::Clear;
                                },
                                ready))
                            reason = "VALIDATION_FAILED";
                        if (now() >= deadline)
                            reason = "TIME_BUDGET_EXHAUSTED";
                        if (!rrtHumanReady() || !feedbackReady() || !obstaclesReady())
                            reason = "INPUTS_STALE";
                    }
                }
            }
        }
    }
    const auto action = chooseRrtManagerAction(reason, retry_candidate, [&] {
        return now() < request_->deadline_s &&
               runtime_.target_generation == request_->target_generation && measured_ &&
               !rrtStartMoved(*measured_, request_->start) && feedbackReady() && obstaclesReady() &&
               rrtHumanReady();
    });
    if (action == RrtManagerAction::Repair || action == RrtManagerAction::Revalidate) {
        feedback_ = RrtFeedback{reason, delivery_->path};
        delivery_.reset();
        runtime_.rrt_last_reason =
            action == RrtManagerAction::Repair ? "REPAIRING" : "REVALIDATING";
        return decision("RRT_" + runtime_.rrt_last_reason);
    }
    const auto goal = request_->goal;
    runtime_.rrt_fallback_pending = false;
    request_.reset();
    delivery_.reset();
    runtime_.rrt_last_reason = reason;
    if (action == RrtManagerAction::Accept) {
        current_path_ = path;
        goal_ = goal;
        goal_state_.remember(goal);
        runtime_.path_source = "RRT_CONNECT";
        using_dijkstra_ = options_.graph_algorithm == "dijkstra";
        runtime_.path_sent = false;
        runtime_.human_replan_blocked = false;
        runtime_.recovery_blocked = false;
        return decision("RRT_PATH_READY");
    }
    if (action == RrtManagerAction::Replan) {
        invalidatePath();
        return decision("RRT_REPLANNING");
    }
    rememberHumanBlock();
    if (options_.planner_mode != "rrt" && prepareSafePosition())
        return decision("SAFE_POSITION_READY");
    return decision("RRT_FAILED");
}
std::optional<RrtFallbackEvent> PlanningRuntime::tickShadow() {
    const auto issue = [&](const RrtAttempt& attempt) -> std::optional<std::string> {
        if (!runtime_.target_base || runtime_.target_generation != attempt.target_generation)
            return "TARGET_CHANGED";
        if (!shadow_attempt_ || shadow_attempt_->sequence != attempt.sequence)
            return "PLANNING_ATTEMPT_SUPERSEDED";
        if (runtime_.fault || runtime_.motion_active || runtime_.pending_action ||
            runtime_.safe_recovery_active || runtime_.safe_position_active ||
            runtime_.human_margin_recovery_active ||
            (runtime_.motion_status != "IDLE" && runtime_.motion_status != "COMPLETED" &&
             runtime_.motion_status != "STOPPED"))
            return "MOTION_CONTEXT_CHANGED";
        if (!feedbackReady())
            return "FEEDBACK_STALE";
        if (!obstaclesReady())
            return "OBSTACLES_STALE";
        if (!measured_ || rrtStartMoved(*measured_, attempt.start))
            return "START_MOVED";
        if (!humanChecksEnabled() || !observedReady())
            return "HUMAN_VISION_UNKNOWN";
        return std::nullopt;
    };
    if (worker_pending_) {
        if (!rrt_state_.discard_reason)
            rrt_state_.discard_reason = issue(*attempt_);
        if (!workerReady())
            return std::nullopt;
        const auto result = takeWorkerResult();
        RrtFallbackEvent event;
        event.event = "RESULT";
        event.reason = result.reason;
        if (rrt_state_.discard_reason) {
            event.event = "DISCARDED";
            event.disposition = *rrt_state_.discard_reason;
            return event;
        }
        if (result.kind == "search" && result.reason == "NONE") {
            if (rrtPathIssue(result.path, attempt_->start, attempt_->goal, 3000)) {
                event.event = "DISCARDED";
                event.disposition = "ENDPOINT_MISMATCH";
                return event;
            }
            setCandidate(result.path);
            const double expiry = captureScene();
            const double budget = std::min(options_.rrt.validation_budget_s, expiry - now());
            if (budget <= 0.) {
                event.disposition = "VALIDATION_SNAPSHOT_EXPIRED";
                return event;
            }
            submitValidation({budget, now() + budget});
            event.event = "LATEST_VALIDATION_SUBMITTED";
        } else if (result.kind == "validate") {
            event.disposition =
                result.reason != "NONE"                   ? "LATEST_VALIDATION_FAILED"
                : scene_->revision() != job_revision_     ? "ENVIRONMENT_CHANGED_AFTER_VALIDATION"
                : maxError(*measured_, job_start_) > 1e-9 ? "START_CHANGED_AFTER_VALIDATION"
                : now() >= job_expiry_s_                  ? "VALIDATION_SNAPSHOT_EXPIRED"
                                                          : "VALID_FOR_CURRENT_SCENE_NO_DISPATCH";
        }
        return event;
    }
    if (!shadow_attempt_ || shadow_attempt_->sequence <= rrt_state_.last_sequence ||
        now() - rrt_state_.last_started_s < options_.rrt.retry_interval_s)
        return std::nullopt;
    if (const auto blocked = issue(*shadow_attempt_)) {
        if (shadow_skip_ && shadow_skip_->first == shadow_attempt_->sequence &&
            shadow_skip_->second == *blocked)
            return std::nullopt;
        shadow_skip_ = std::make_pair(shadow_attempt_->sequence, *blocked);
        RrtFallbackEvent event;
        event.event = "SKIPPED";
        event.reason = *blocked;
        return event;
    }
    attempt_ = shadow_attempt_;
    rrt_state_.last_sequence = attempt_->sequence;
    rrt_state_.markSubmitted(now());
    const double expiry = captureScene();
    const double budget = options_.rrt.search_budget_s + options_.shadow_selection_budget_s;
    startWorker({budget, std::min(expiry, now() + budget)}, false, false);
    RrtFallbackEvent event;
    event.event = "SEARCH_SUBMITTED";
    event.scene_revision = captured_revision_;
    return event;
}

} // namespace planning
