#pragma once

#include "planning/collision/collision_context.hh"
#include "planning/path/goal_selection.hh"

#include <map>
#include <memory>

namespace planning {

struct GoalDataset {
    SeedConfigurations joints;
    GoalPositions tool_positions_m;
};

struct GoalSearchSettings {
    bool retain_valid_goal = false;
    bool ik_enabled = false;
    int clearance_candidates = 1;
    double preferred_clearance_m = .07;
    int max_seeds = 6;
    int max_iterations = 80;
    double time_budget_ms = 100.;
    double retry_interval_s = 1.;
    double position_tolerance_m = .001;
    double damping = .01;
    double step_size = .5;
    double max_joint_step_rad = .1;
    bool require_human = false;
    bool observation_has_capsules = false;
    std::optional<double> empty_until_s;
    std::string body_name = "end_effector";
};

struct GoalRejection {
    std::string source;
    std::string reason;
    std::optional<double> clearance_m;
    std::optional<RobotContact> contact;
    std::optional<std::string> robot_geom;
};

struct GoalSearchReport {
    std::string reason = "SEARCHING";
    std::string graph_outcome;
    std::string source;
    int window_candidates = 0;
    int checked = 0;
    int valid_graph = 0;
    int valid_ik = 0;
    int valid_retained = 0;
    std::map<std::string, int> rejected;
    std::vector<GoalRejection> examples;
    int ik_attempts = 0;
    int ik_cache_hits = 0;
    double ik_elapsed_ms = 0.;
};

// advance() performs one bounded goal-selection operation. Returned joint goals
// require a complete route certificate before the runtime can command Motion.
class GoalSearch {
public:
    GoalSearch(std::shared_ptr<const GoalDataset> dataset, GoalSelectionState& state,
               std::unique_ptr<CollisionContext> scene, Eigen::Vector3d target,
               double tolerance_m, double clearance_m, GoalSearchSettings settings,
               std::optional<JointState> seed);
    ~GoalSearch() { close(); }
    std::optional<JointState> advance();
    bool done() const { return stage_ == Stage::Done; }
    const GoalSearchReport& report() const { return report_; }
    void close();

private:
    enum class Stage { Retained, Pool, Ranked, Remaining, CachedIk, BeginIk, SolveIk, CheckIk, Done };
    bool alive();
    bool ikReady() const;
    bool ikAlive();
    bool valid(const JointState& joints, const std::string& source);
    bool inWindow(const JointState& joints);
    JointState graphJoints(int index) const;
    void finishIk();
    void finishGraph();

    std::shared_ptr<const GoalDataset> dataset_;
    GoalSelectionState& state_;
    std::unique_ptr<CollisionContext> scene_;
    Eigen::Vector3d target_;
    double tolerance_m_;
    double clearance_m_;
    GoalSearchSettings settings_;
    std::optional<JointState> seed_;
    std::int64_t revision_;
    GoalSearchReport report_;
    Stage stage_ = Stage::Retained;
    GoalWindow window_;
    std::optional<JointState> retained_;
    std::vector<std::tuple<int, double, double>> pool_;
    std::vector<int> ranked_;
    std::size_t window_index_ = 0;
    std::size_t ranked_index_ = 0;
    std::size_t cached_index_ = 0;
    std::vector<GoalJoints> seeds_;
    std::vector<Eigen::Vector3d> points_;
    std::unique_ptr<PositionIkSearch> ik_;
    std::optional<JointState> ik_solution_;
    double ik_began_s_ = 0.;
    double ik_deadline_s_ = 0.;
    bool ik_started_ = false;
    bool ik_finished_ = false;
};

}  // namespace planning
