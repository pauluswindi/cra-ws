#include "planning/planner_modes.hh"
#include "planning/runtime.hh"

#include <stdexcept>

namespace planning {
void PlanningRuntime::startGraph() {
    graph_began_s_ = now();
    graph_statistics_ = GraphSliceStatistics{};
    graph_job_ = std::make_unique<GraphJob>(
        options_.planner_mode == "rrt" ? 1 : options_.max_goal_candidates);
    auto& job = *graph_job_;
    job.goal_state = goal_state_;
    job.observed_snapshot = human_.observation.status == "OBSERVED";
    job.scene = scene_->clone();
    job.start = *measured_;
    job.generation = runtime_.target_generation;
    job.cache = std::make_shared<RoadmapCollisionCache>();
    auto settings = options_.goals;
    settings.require_human = options_.human_enabled;
    settings.observation_has_capsules = !human_.capsules.empty();
    settings.empty_until_s = runtime_.human_empty_until;
    settings.body_name = options_.tool_frame;
    job.goals = std::make_unique<GoalSearch>(
        goal_dataset_, job.goal_state, job.scene->clone(),
        Eigen::Vector3d((*runtime_.target_base)[0], (*runtime_.target_base)[1],
                        (*runtime_.target_base)[2]),
        options_.goal_tolerance_m, options_.target_clearance_m, settings, measured_);
}
GraphStep PlanningRuntime::graphStep() {
    auto& job = *graph_job_;
    if (job.done)
        return GraphStep::Complete;
    if (!job.scene->ready()) {
        job.reason = "HUMAN_VISION_UNKNOWN";
        job.done = true;
    } else if (job.route) {
        if (job.route->advance()) {
            job.reason = job.route->reason();
            if (job.route->path()) {
                job.path = job.route->path();
                job.done = true;
            } else if (job.reason != "NO_GRAPH_PATH" || job.attempts.full())
                job.done = true;
            job.route.reset();
        }
    } else {
        const auto goal = job.goals->advance();
        goal_report_ = job.goals->report();
        if (goal) {
            const auto attempt = job.attempts.add(*goal);
            if (attempt == GoalAttempt::Limit)
                job.done = true;
            else if (attempt != GoalAttempt::Duplicate) {
                job.goal = goal;
                if (options_.planner_mode == "rrt") {
                    job.reason = "NONE";
                    job.done = true;
                } else {
                    PathPlannerSettings settings;
                    settings.algorithm =
                        using_dijkstra_ ? GraphAlgorithm::Dijkstra : GraphAlgorithm::AStar;
                    settings.max_joint_delta_rad = options_.max_joint_delta_rad;
                    job.route = std::make_unique<PathPlanner>(
                        graph_, job.cache,
                        planningSearchScene(*job.scene, job.scene->maxJointStep(), *goal),
                        job.start, *goal, settings);
                }
            }
        } else if (job.goals->done()) {
            job.reason = job.goal ? "NO_GRAPH_PATH" : "GOAL_UNREACHABLE";
            job.done = true;
        }
    }
    if (job.done) {
        job.completed_s = now();
        graph_reason_ = job.reason;
        return GraphStep::Complete;
    }
    return GraphStep::Continue;
}
void PlanningRuntime::advanceGraph() {
    if (!graph_job_ || graph_job_->done)
        return;
    if (const auto issue = graphContextIssue()) {
        cancelGraph(*issue);
        return;
    }
    if (graph_deadline_ && now() >= *graph_deadline_)
        return;
    try {
        graph_job_->scheduler.advance(
            options_.slice_budget_ms, options_.max_operations, [&] { return graphStep(); },
            monotonicSeconds);
    } catch (const std::exception& error) {
        recordError("graph search", error);
        graph_job_->error = error.what();
        graph_job_->reason = "PLANNING_ERROR";
        graph_job_->done = true;
        graph_job_->completed_s = now();
    }
}
std::optional<std::string> PlanningRuntime::graphContextIssue() {
    if (!graph_job_)
        return std::nullopt;
    const auto issue = graphSearchContextIssue(
        runtime_.fault || runtime_.recovery_pending || runtime_.safe_recovery_active ||
            runtime_.safe_position_active || runtime_.human_margin_recovery_active,
        runtime_.target_generation == graph_job_->generation, measured_, graph_job_->start,
        {runtime_.motion_status.value_or(""), runtime_.motion_active,
         runtime_.pending_action.has_value(), runtime_.stop_owned},
        [&] { return feedbackReady(); }, [&] { return obstaclesReady(); },
        [&] { return scene_->ready(); });
    return issue ? std::optional<std::string>(std::string(*issue)) : std::nullopt;
}
void PlanningRuntime::cancelGraph(const std::string& reason) {
    if (!graph_job_)
        return;
    graph_reason_ = reason;
    graph_statistics_ = graph_job_->scheduler.statistics();
    graph_elapsed_ms_ = (now() - graph_began_s_) * 1000.;
    graph_job_.reset();
    runtime_.planning_required = true;
}
std::optional<JointState> PlanningRuntime::selectGoal() {
    auto settings = options_.goals;
    settings.require_human = options_.human_enabled;
    settings.observation_has_capsules = !human_.capsules.empty();
    settings.empty_until_s = runtime_.human_empty_until;
    settings.body_name = options_.tool_frame;
    GoalSearch search(goal_dataset_, goal_state_, scene_->clone(),
                      Eigen::Vector3d((*runtime_.target_base)[0], (*runtime_.target_base)[1],
                                      (*runtime_.target_base)[2]),
                      options_.goal_tolerance_m, options_.target_clearance_m, settings, measured_);
    while (!search.done()) {
        const auto goal = search.advance();
        goal_report_ = search.report();
        if (goal)
            return goal;
    }
    return std::nullopt;
}
std::unique_ptr<CollisionContext> PlanningRuntime::planningSearchScene(
    CollisionContext& base, double step_rad, const std::optional<JointState>& goal) {
    double margin = options_.planning_human_margin_m;
    if (margin <= options_.collision.human_margin_m || !base.humanChecksEnabled() ||
        !base.ready())
        return base.withSamplingStep(step_rad);
    auto clamp_clearance = [&](const std::optional<JointState>& state) {
        if (!state) return;
        if (const auto c = base.humanClearance(*state, false))
            margin = std::min(margin, c->nearest.clearance_m - 0.002);
    };
    clamp_clearance(measured_);
    clamp_clearance(goal);
    margin = std::max(options_.collision.human_margin_m, margin);
    if (margin <= options_.collision.human_margin_m)
        return base.withSamplingStep(step_rad);
    return base.withClearancePreference(margin, step_rad);
}

bool PlanningRuntime::goalBlockedByHuman() const {
    const auto it = goal_report_.rejected.find("HUMAN_COLLISION");
    return it != goal_report_.rejected.end() && it->second > 0;
}

bool PlanningRuntime::finishBlockingRoute(const JointState& goal) {
    PathPlannerSettings settings;
    settings.algorithm = using_dijkstra_ ? GraphAlgorithm::Dijkstra : GraphAlgorithm::AStar;
    settings.max_joint_delta_rad = options_.max_joint_delta_rad;
    PathPlanner route(graph_, std::make_shared<RoadmapCollisionCache>(),
                      planningSearchScene(*scene_, scene_->maxJointStep(), goal),
                      *measured_, goal, settings);
    while (!route.advance()) {
    }
    graph_reason_ = route.reason();
    if (!route.path())
        return false;
    current_path_ = route.path();
    goal_ = goal;
    return true;
}
PlanningDecision PlanningRuntime::graphFailure(const JointState& goal) {
    if (graph_reason_ == "NO_GRAPH_PATH" && options_.rrt_mode == "shadow")
        shadow_attempt_ =
            RrtAttempt{attempt_sequence_, runtime_.target_generation, *measured_, goal,
                       now() + options_.rrt.search_budget_s + options_.shadow_selection_budget_s};
    rememberHumanBlock();
    if (graph_reason_ == "HUMAN_VISION_UNKNOWN")
        return decision("HUMAN_VISION_UNKNOWN");
    if (graph_reason_ == "START_INVALID") {
        if (prepareContactRecovery())
            return decision("SAFE_RECOVERY_READY");
        runtime_.recovery_blocked = true;
        return decision("RECOVERY_BLOCKED");
    }
    if (graph_reason_ == "NO_GRAPH_PATH") {
        if (requestFallback(goal, "NO_GRAPH_PATH"))
            return decision("RRT_SEARCHING");
        if (refresh_pending_)
            return waitForRefresh();
        if (prepareSafePosition())
            return decision("SAFE_POSITION_READY");
        if (!feedbackReady() || !obstaclesReady()) {
            runtime_.planning_required = true;
            return decision(!feedbackReady() ? "WAITING_FOR_FEEDBACK" : "WAITING_FOR_OBSTACLES");
        }
    }
    graph_deadline_.reset();
    using_dijkstra_ = options_.graph_algorithm == "dijkstra";
    return decision("NO_PATH");
}
PlanningDecision PlanningRuntime::planRequestedRoute() {
    if (runtime_.stopRequired())
        return send("STOP", "WAITING_FOR_STOP");
    if (runtime_.pending_action == "RELEASE")
        return decision("WAITING_FOR_RELEASE");
    runtime_.planning_required = false;
    if (!graph_job_)
        ++attempt_sequence_;
    const bool dijkstra_available =
        canSwitchToDijkstra(options_.planner_mode, options_.graph_algorithm, using_dijkstra_);
    const bool rrt_available = options_.planner_mode == "combined" && runtime_.execute_path &&
                               runtime_.rrt_fallback_enabled;
    try {
        const auto handoff = [&](const std::string& reason) {
            cancelGraph(reason);
            runtime_.planning_required = false;
            const auto goal = rrtHumanReady() ? selectGoal() : std::nullopt;
            if (!goal) {
                rememberHumanBlock();
                return decision(rrtHumanReady()
                                    ? (goalBlockedByHuman() ? "TARGET_BLOCKED_BY_HUMAN"
                                                            : "GOAL_UNREACHABLE")
                                    : "RRT_HUMAN_VISION_UNKNOWN");
            }
            runtime_.rrt_path_rejected = false;
            return startRrt(*goal, reason);
        };
        if (runtime_.rrt_path_rejected)
            return handoff("GRAPH_PATH_REJECTED");
        if (options_.graph_mode == "incremental") {
            if (runtime_.motion_status == "STOPPED" && !runtime_.stop_owned) {
                runtime_.planning_required = true;
                return decision("STOPPED");
            }
            const auto rule = graphTimeoutFallback(
                options_.graph_algorithm, using_dijkstra_, dijkstra_available, rrt_available,
                options_.fallback_on_timeout, [&](std::string_view key) {
                    return key == "primary_budget_s"    ? options_.primary_budget_s
                           : key == "dijkstra_budget_s" ? options_.dijkstra_budget_s
                                                        : options_.fallback_after_s;
                });
            if (rule) {
                if (!graph_deadline_)
                    graph_deadline_ = now() + rule->budget_s;
                const bool accept_completed =
                    graph_job_ && graph_job_->done &&
                    (rule->accept_late_result || !graph_job_->completed_s ||
                     *graph_job_->completed_s < *graph_deadline_);
                if (now() >= *graph_deadline_ && !accept_completed) {
                    if (rule->planner == "dijkstra") {
                        cancelGraph(std::string(rule->reason));
                        graph_deadline_.reset();
                        using_dijkstra_ = true;
                        runtime_.planning_required = true;
                        return decision("DIJKSTRA_FALLBACK");
                    }
                    return handoff(std::string(rule->reason));
                }
            }
        }
        if (!graph_job_) {
            current_path_.reset();
            goal_.reset();
            runtime_.path_source.reset();
            runtime_.path_sent = false;
            startGraph();
        }
        if (options_.graph_mode == "blocking")
            while (!graph_job_->done)
                graphStep();
        if (!graph_job_->done) {
            runtime_.planning_required = true;
            return decision(options_.planner_mode == "rrt" ? "GOAL_SEARCHING"
                            : using_dijkstra_              ? "DIJKSTRA_SEARCHING"
                                                           : "ASTAR_SEARCHING");
        }
        auto job = std::move(graph_job_);
        graph_statistics_ = job->scheduler.statistics();
        graph_elapsed_ms_ = (now() - graph_began_s_) * 1000.;
        graph_reason_ = job->reason;
        goal_state_ = job->goal_state;
        if (!job->error.empty())
            throw std::runtime_error(job->error);
        if (options_.planner_mode == "rrt" && job->goal)
            return startRrt(*job->goal, "PRIMARY_RRT");
        if (!job->path) {
            const auto retry =
                graphRetryReason(job->scene->ready(), job->observed_snapshot, job->reason,
                                 [&] { return job->scene->revision() == scene_->revision(); });
            if (retry) {
                graph_reason_ = *retry;
                runtime_.planning_required = true;
                return decision(using_dijkstra_ ? "DIJKSTRA_REPLANNING" : "ASTAR_REPLANNING");
            }
            if (job->reason == "NO_GRAPH_PATH" && dijkstra_available && !rrt_available) {
                using_dijkstra_ = true;
                graph_deadline_.reset();
                runtime_.planning_required = true;
                return decision("DIJKSTRA_FALLBACK");
            }
            if (!job->goal) {
                graph_deadline_.reset();
                rememberHumanBlock();
                return decision(goalBlockedByHuman() ? "TARGET_BLOCKED_BY_HUMAN"
                                                     : "GOAL_UNREACHABLE");
            }
            return graphFailure(*job->goal);
        }
        current_path_ = job->path;
        goal_ = job->goal;
        graph_deadline_.reset();
        runtime_.path_sent = false;
        runtime_.path_source = using_dijkstra_ ? "GNG_DIJKSTRA" : "GNG_ASTAR";
        runtime_.human_replan_blocked = false;
        runtime_.recovery_blocked = false;
        goal_state_.remember(*goal_);
        return decision("PATH_READY");
    } catch (const std::exception& error) {
        cancelGraph("PLANNING_ERROR");
        recordError("planning", error);
        current_path_.reset();
        goal_.reset();
        return decision("PLANNING_ERROR");
    }
}
} // namespace planning
