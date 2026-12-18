#pragma once

#include "planning/graph/roadmap_data.hh"
#include "planning/path/execution_progress.hh"
#include "planning/path/goal_search.hh"
#include "planning/path_planner.hh"
#include "planning/planning_cycle.hh"
#include "planning/rrt/rrt_coordinator.hh"
#include "planning/rrt/rrt_worker.hh"

#include <map>

namespace planning {

struct RuntimeOptions {
    std::string planner_mode = "combined", graph_algorithm = "astar", graph_mode = "incremental";
    std::string rrt_mode = "fallback", base_frame = "base_link", tool_frame = "end_effector";
    bool simulation = true, execute = true, human_enabled = true, camera_optional = true;
    bool fallback_on_timeout = false, segment_progress = true, visualize_rrt = true;
    bool delay_motion_for_playback = false;
    double playback_duration_s = 2.;
    double human_timeout_s = 10., future_tolerance_s = .1, planning_human_margin_m = .05;
    double feedback_timeout_s = 1., obstacle_timeout_s = 1.;
    double goal_tolerance_m = .12, target_clearance_m = .04, max_segment_delta_rad = .6;
    double joint_tolerance_rad = .02, max_joint_delta_rad = .8;
    double primary_budget_s = 10., dijkstra_budget_s = 10., fallback_after_s = 10.;
    double slice_budget_ms = 10., slice_period_ms = 10.;
    int max_operations = 2048, max_goal_candidates = 4;
    double progress_corridor_rad = .04, progress_handoff = .9, max_feedback_step_rad = .05;
    int progress_confirmations = 2;
    CollisionSettings collision;
    GoalSearchSettings goals;
    RrtCoordinatorSettings rrt;
    RrtWorkerRequest worker;
    double manager_validation_budget_s = .5, shadow_selection_budget_s = 2.;
    double preference_search_budget_s = .8, preferred_clearance_m = .07;
};

RuntimeOptions loadRuntimeOptions(const std::string& config_path,
                                  const std::string& rrt_override = "");
std::vector<std::string> loadJointNames(const std::string& config_path);

struct ObstacleUpdate {
    std::string name;
    Point3 position;
    std::array<double, 4> quaternion;
    bool removed = false;
};

struct CurrentHumanReport {
    std::string status = "UNKNOWN", reason = "NO_DATA", robot_geom;
    std::optional<double> clearance_m;
    std::optional<std::int64_t> body_id;
    std::optional<int> segment_id;
};

struct PathRejection {
    std::int64_t id = 0, revision = 0;
    std::string stage, check, reason;
    std::optional<std::size_t> waypoint, edge;
    std::optional<double> clearance_m;
    std::optional<std::string> robot_geom;
    std::size_t path_points = 0;
};

// Owns all runtime state and implements the same service ports as the temporary
// Python adapters. No Python object, interpreter, or ROS type enters this class.
class PlanningRuntime final : public PlanningCyclePort, public RrtFallbackPort {
public:
    PlanningRuntime(const std::string& model_path, const std::string& graph_path,
                    std::vector<std::string> joint_names, RuntimeOptions options);
    ~PlanningRuntime() override;
    PlanningDecision step();
    void advanceGraph();
    std::optional<RrtFallbackEvent> tickRrt();
    bool updateJoints(const JointState& joints, std::optional<JointState> velocity = std::nullopt);
    bool updateTarget(const Point3& target);
    bool updateObstacles(const std::vector<ObstacleUpdate>& obstacles);
    void updateHuman(const HumanSnapshot& snapshot);
    void updateMotion(const std::string& status);
    void updateFailure(const std::string& reason);
    void setVisualizationRequested(bool enabled) {
        options_.visualize_rrt = visualization_configured_ && enabled;
    }
    const RuntimeOptions& options() const { return options_; }
    const PlanningRuntimeState& runtimeState() const { return runtime_; }
    const RoadmapData& roadmap() const { return roadmap_; }
    const HumanSnapshot& human() const { return human_; }
    const PathRejection& pathRejection() const { return rejection_; }
    const CurrentHumanReport& humanReport() const { return human_report_; }
    const std::string& retreatReason() const { return retreat_reason_; }
    const std::optional<MarginRetreat>& retreatSearch() const { return margin_search_; }
    const std::string& lastError() const { return last_error_; }
    const std::string& graphReason() const { return graph_reason_; }
    const std::string& rrtTrigger() const { return rrt_trigger_; }
    const GraphSliceStatistics& graphStatistics() const {
        return graph_job_ ? graph_job_->scheduler.statistics() : graph_statistics_;
    }
    double graphElapsedMs() const {
        return graph_job_ ? (now() - graph_began_s_) * 1000. : graph_elapsed_ms_;
    }
    const std::string& graphAlgorithm() const {
        return using_dijkstra_ ? dijkstra_name_ : astar_name_;
    }
    const GoalSearchReport& goalReport() const { return goal_report_; }
    std::optional<RrtWorkerProgress> takeProgress() { return worker_.progress(); }
    std::optional<RrtWorkerResult> takeVisualResult();
    void startPlaybackHold(double duration_s, std::int64_t generation) {
        playback_hold_until_ = now() + duration_s;
        playback_hold_generation_ = generation;
    }
    bool playbackHoldActive() const override {
        return options_.simulation && options_.delay_motion_for_playback &&
               !options_.worker.live_progress && runtime_.path_source == "RRT_CONNECT" &&
               playback_hold_generation_ == runtime_.target_generation &&
               now() < playback_hold_until_;
    }
    CollisionContext& collision() { return *scene_; }
    const std::optional<JointPath>& path() const { return current_path_; }
    void rejectObstacleInput() {
        runtime_.obstacles_ready = false;
        invalidatePath();
    }
    void rejectTargetInput() {
        runtime_.target_base.reset();
        invalidatePath();
    }
    std::int64_t rrtSessionId() const { return attempt_ ? attempt_->sequence : 0; }
    std::int64_t rrtGeneration() const {
        return attempt_ ? attempt_->target_generation : runtime_.target_generation;
    }
    std::int64_t rrtRevision() const { return job_revision_; }
    double rrtExpiry() const { return job_expiry_s_; }
    const std::string& rrtHumanKind() const { return job_human_kind_; }
    double visualExpiry() const { return visual_expiry_s_; }
    std::int64_t visualGeneration() const { return visual_generation_; }
    std::int64_t visualSession() const { return visual_session_; }
    const std::string& visualHumanKind() const { return visual_human_kind_; }
    int nextWaypoint() const { return next_waypoint_; }
    const std::string& progressReason() const { return progress_reason_; }
    std::int64_t executionId() const { return execution_id_; }

    double now() const override;
    PlanningCycleState state() const override;
    JointState measuredJoints() const override;
    JointPath currentPath() const override;
    void beginCycle() override;
    std::optional<std::string> graphContextIssue() override;
    std::optional<std::string> refreshContextIssue(double now_s) override;
    void cancelGraph(const std::string& reason) override;
    void cancelRefresh(const std::string& reason) override;
    void setRrtBlock(const std::string& reason) override;
    bool rrtHumanReady() override;
    bool feedbackReady() override;
    bool obstaclesReady() override;
    std::string waitForHuman(const std::string& reason, const std::string& status) override;
    std::optional<std::string> humanGuard(bool check_human) override;
    void waitForMarginData() override;
    bool prepareMarginRetreat(double now_s) override;
    void classifyMotionError() override;
    void setFault() override;
    RecoveryCertificate recoveryCertificate() override;
    void disableContactRecovery() override;
    RecoveryAnchor recoveryAnchor() const override;
    void setRecoveryAnchor(const JointState& joints, double now_s) override;
    bool recoveryStateSafe() override;
    void requirePlanning() override;
    void invalidatePath() override;
    void clearPathFailure() override;
    bool humanChecksEnabled() const override;
    bool humanDataReady() override;
    bool marginEndpointValid(const JointState& goal) override;
    bool marginTransitionValid(const JointState& start, const JointState& goal,
                               bool final_check) override;
    bool contactStartValid() override;
    bool contactRevisionCurrent() const override;
    bool contactTransitionValid(const JointState& start, const JointState& goal) override;
    JointPath preparePath(const JointPath& path) override;
    bool finalPathValid(const JointPath& path) override;
    void recordError(const std::string& context, const std::exception& error) override;
    bool hasPathFailure() const override;
    void capturePathFailure(const std::string& stage, const JointPath& path) override;
    void setHumanPathReason(const std::string& reason) override;
    void disableMarginRecovery() override;
    void discardPreparedPath() override;
    void rememberHumanBlock() override;
    void rememberExecutionPath(const JointPath& path) override;
    PlanningDecision decision(const std::optional<std::string>& status = std::nullopt) override;
    PlanningDecision send(const std::string& action, const std::string& status,
                          const std::optional<JointPath>& path = std::nullopt) override;
    PlanningDecision recover(double now_s) override;
    PlanningDecision waitForRefresh() override;
    PlanningDecision pollRefresh() override;
    PlanningDecision pollFallback() override;
    PlanningDecision planRequestedRoute() override;

    bool hasWorker() const override;
    bool workerReady() override;
    RrtCompletedJob takeWorkerResult() override;
    bool requestPending() const override;
    RrtAttempt request() const override;
    RrtAttempt attempt() const override;
    void retainRequest() override;
    std::optional<std::string> contextIssue() override;
    std::optional<RrtFeedback> takeFeedback() override;
    bool takeWaitingRetry() override;
    void updateRequestDeadline(double deadline_s) override;
    double captureScene() override;
    std::int64_t capturedRevision() const override;
    void setCandidate(const JointPath& path) override;
    void clearCandidate() override;
    void markManagerRetry(double not_before_s) override;
    void submitSearch(RrtWorkWindow window, bool repair) override;
    void continueSearch(RrtWorkWindow window) override;
    void submitValidation(RrtWorkWindow window) override;
    RrtCertificateContext certificateContext() const override;
    void deliver(const JointPath& path, const RrtCertificateContext& certificate,
                 double expiry_s) override;
    void reject(const std::string& reason) override;

private:
    struct GraphJob {
        GoalSelectionState goal_state;
        bool observed_snapshot = false;
        std::unique_ptr<CollisionContext> scene;
        std::unique_ptr<GoalSearch> goals;
        std::unique_ptr<PathPlanner> route;
        std::shared_ptr<RoadmapCollisionCache> cache;
        GraphGoalAttempts attempts;
        GraphSliceScheduler scheduler;
        JointState start;
        std::int64_t generation;
        std::optional<JointState> goal;
        std::optional<JointPath> path;
        std::string reason = "SEARCHING", error;
        bool done = false;
        std::optional<double> completed_s;
        explicit GraphJob(int limit) : attempts(limit) {}
    };
    struct Delivery {
        JointPath path;
        RrtCertificateContext certificate;
        double expiry_s;
        std::string reason;
        std::int64_t sequence = 0, target_generation = 0;
    };
    static double maxError(const JointState& a, const JointState& b);
    bool observedReady() const;
    void synchronizeHuman();
    void retryHumanPlan();
    void updateHumanReport();
    std::optional<std::string> validateRetainedRoute();
    std::optional<std::string> guardMarginRetreat();
    bool prepareContactRecovery();
    bool prepareSafePosition();
    bool validPath(const JointPath& path);
    void startGraph();
    GraphStep graphStep();
    std::optional<JointState> selectGoal();
    PlanningDecision startRrt(const JointState& goal, const std::string& trigger);
    bool requestFallback(const JointState& goal, const std::string& trigger);
    PlanningDecision graphFailure(const JointState& goal);
    void startWorker(RrtWorkWindow window, bool validation, bool repair);
    std::optional<RrtFallbackEvent> tickShadow();
    void advanceProgress(const std::optional<JointState>& previous, const JointState& measured);
    int candidateCursor() const;
    bool finishBlockingRoute(const JointState& goal);

    RuntimeOptions options_;
    bool visualization_configured_ = false;
    PlanningRuntimeState runtime_;
    RoadmapData roadmap_;
    std::shared_ptr<JointGraph> graph_;
    std::shared_ptr<GoalDataset> goal_dataset_;
    GoalSelectionState goal_state_;
    GoalSearchReport goal_report_;
    std::unique_ptr<CollisionContext> scene_;
    HumanSnapshot human_{{"UNKNOWN", "NO_DATA", std::nullopt}, {}};
    std::optional<JointState> measured_, velocity_, goal_, recovery_anchor_, margin_previous_;
    std::optional<double> recovery_began_;
    std::optional<JointPath> current_path_, executed_path_, failed_path_;
    std::unique_ptr<OrderedSegmentProgress> progress_;
    std::vector<double> execution_flat_;
    int next_waypoint_ = 1;
    std::string progress_reason_ = "NO_EXECUTION", last_error_, graph_reason_ = "NOT_RUN";
    std::string astar_name_ = "astar", dijkstra_name_ = "dijkstra";
    bool goalBlockedByHuman() const;
    std::unique_ptr<CollisionContext> planningSearchScene(
        CollisionContext& base, double step_rad,
        const std::optional<JointState>& goal = std::nullopt);
    std::optional<std::int64_t> human_revision_, retry_revision_, staging_revision_,
        margin_attempt_revision_;
    std::optional<JointState> retry_joints_, margin_attempt_joints_;
    std::optional<bool> retry_ready_, margin_attempt_ready_;
    std::optional<double> margin_attempt_time_;
    std::optional<ContactState> recovery_initial_;
    PathRejection rejection_;
    CurrentHumanReport human_report_;
    std::string retreat_reason_ = "NO_CERTIFIED_RETREAT";
    std::optional<MarginRetreat> margin_search_;
    bool path_failed_ = false, using_dijkstra_ = false;
    std::int64_t execution_id_ = 0, attempt_sequence_ = 0;
    std::unique_ptr<GraphJob> graph_job_;
    GraphSliceStatistics graph_statistics_;
    double graph_began_s_ = 0., graph_elapsed_ms_ = 0.;
    std::optional<double> graph_deadline_;
    std::map<std::string, ObstacleUpdate> obstacles_;
    RrtCoordinatorState rrt_state_;
    RrtWorker worker_;
    bool worker_pending_ = false, worker_validation_ = false, waiting_retry_ = false;
    RrtWorkerRequest worker_request_;
    std::optional<RrtWorkerResult> completed_worker_, visual_result_;
    double visual_expiry_s_ = 0.;
    std::int64_t visual_generation_ = 0, visual_session_ = 0;
    std::string visual_human_kind_;
    std::optional<RrtAttempt> request_, attempt_, shadow_attempt_;
    std::optional<RrtFeedback> feedback_;
    std::unique_ptr<CollisionContext> captured_scene_;
    std::int64_t captured_revision_ = 0, job_revision_ = 0;
    std::string captured_human_kind_, job_human_kind_;
    double captured_expiry_s_ = 0., job_expiry_s_ = 0., job_deadline_s_ = 0.;
    JointState job_start_{};
    JointPath candidate_;
    std::optional<Delivery> delivery_;
    bool refresh_pending_ = false;
    std::optional<double> refresh_deadline_;
    std::optional<JointState> refresh_goal_;
    std::int64_t refresh_generation_ = 0;
    std::string rrt_trigger_;
    double playback_hold_until_ = 0.;
    std::int64_t playback_hold_generation_ = -1;
    std::optional<std::pair<std::int64_t, std::string>> shadow_skip_;
};

} // namespace planning
