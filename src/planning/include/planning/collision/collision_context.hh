#pragma once

#include "planning/collision/collision_filter.hh"
#include "planning/collision/human_capsule_monitor.hh"
#include "planning/collision/obstacle_scene.hh"
#include "planning/path/goal_selection.hh"
#include "planning/path/recovery_paths.hh"

#include <list>
#include <map>
#include <memory>

namespace planning {

struct CollisionSettings {
    double static_margin_m = .005;
    double human_margin_m = .05;
    double human_revision_deadband_m = .0;
    double max_joint_step_rad = .02;
    std::size_t state_cache_capacity = 256;
};

// Each planning worker owns a context. Mutable MuJoCo state is never shared.
class CollisionContext {
public:
    CollisionContext(const std::string& model_path, const std::vector<std::string>& joint_names,
                     CollisionSettings settings, Rotation3 robot_from_mujoco);
    std::unique_ptr<CollisionContext> clone() const;
    std::unique_ptr<CollisionContext> withSamplingStep(double step_rad) const;
    static std::unique_ptr<CollisionContext>
    copyOf(const mjModel& model, const mjData& data, const std::vector<std::string>& joint_names,
           CollisionSettings settings, Rotation3 conversion, const HumanSnapshot& human,
           bool checks_enabled, std::int64_t revision);
    void restore(const ObstacleSnapshot& obstacles, const HumanSnapshot& human, bool checks_enabled,
                 std::int64_t revision);

    void observeHuman(const HumanSnapshot& observation, bool checks_enabled);
    void setObstacle(const std::string& name, const Point3& position,
                     const std::array<double, 4>& quaternion, std::optional<Point3> size);
    void removeObstacle(const std::string& name);
    StateCertificate state(const JointState& joints, bool precise_clearance = false);
    std::unique_ptr<CollisionContext> withClearancePreference(double clearance_m,
                                                              double step_rad) const;
    double humanMargin() const { return settings_.human_margin_m; }
    bool humanChecksEnabled() const { return human_checks_; }
    EdgeCheck edge(const JointState& start, const JointState& goal);
    bool ready() const;
    std::optional<RobotClearance> humanClearance(const JointState& joints,
                                                 bool include_pairs = false);
    bool contactTransition(const JointState& start, const JointState& goal,
                           std::optional<ContactState> initial = std::nullopt);
    bool marginTransition(const JointState& start, const JointState& goal);
    Point3 worldFromRobot(const Point3& point) const;
    Point3 geometryWorldPosition(const JointState& joints, const std::string& geom_name);
    std::vector<std::string> obstacleNames() const;
    std::string geometryName(int geom_id) const;
    std::optional<ContactState> contactState(const JointState& joints);
    std::optional<MarginState> marginState(const JointState& joints);
    JointPath contactRetreat(const JointState& start, int max_steps, double max_segment_delta_rad);
    MarginRetreat marginRetreat(const JointState& start, int max_steps,
                                double max_segment_delta_rad, double max_joint_delta_rad);
    std::int64_t revision() const { return revision_; }
    const ArmModelInfo& arm() const { return arm_; }
    double maxJointStep() const { return settings_.max_joint_step_rad; }
    Point3 project(const JointState& joints, const std::string& body_name);
    JointState currentJoints() const;
    std::optional<JointState> advanceIk(PositionIkSearch& search, const std::string& body_name);

private:
    using Model = std::unique_ptr<mjModel, decltype(&mj_deleteModel)>;
    using Data = std::unique_ptr<mjData, decltype(&mj_deleteData)>;
    CollisionContext(Model model, Data data, ArmModelInfo arm, CollisionSettings settings,
                     Rotation3 conversion);

    Model model_;
    Data data_;
    ArmModelInfo arm_;
    CollisionSettings settings_;
    Rotation3 robot_from_mujoco_;
    ObstacleScene obstacles_;
    std::vector<std::pair<int, LocalBox>> boxes_;
    HumanSnapshot human_{{"UNKNOWN", "NO_DATA", std::nullopt}, {}};
    std::vector<HumanCapsule> revision_capsules_;
    bool human_checks_ = true;
    bool precise_clearance_ = false;
    std::int64_t revision_ = 0;
    using StateKey = std::pair<JointState, bool>;
    using CacheOrder = std::list<StateKey>;
    CacheOrder cache_order_;
    std::map<StateKey, std::pair<StateCertificate, CacheOrder::iterator>> state_cache_;
    void clearStateCache();
    void rememberState(const StateKey& key, const StateCertificate& certificate);
};

double monotonicSeconds();

} // namespace planning
