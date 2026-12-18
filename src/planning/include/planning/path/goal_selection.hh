#pragma once

#include "planning/joint_state.hh"

#include <Eigen/Core>
#include <mujoco/mujoco.h>

#include <optional>
#include <cstdint>
#include <functional>
#include <limits>
#include <string>
#include <string_view>
#include <tuple>
#include <utility>
#include <vector>

namespace planning {
using GoalJoints = Eigen::Matrix<double, 5, 1>;
using PositionJacobian = Eigen::Matrix<double, 3, 5>;

// Retained goals and IK retry history belong to one Cartesian goal window.
class GoalSelectionState {
public:
    void begin(const Eigen::Vector3d& target, double tolerance_m, double clearance_m);
    void remember(const JointState& goal);
    void cacheIkGoal(const JointState& goal);
    std::optional<std::string_view> beginIk(
        std::int64_t revision, const JointState& seed, double retry_interval_s,
        const std::function<double()>& monotonic_now);
    bool retryDue(double now_s) const;
    std::size_t seedIndex(std::size_t attempt, std::size_t seed_count) const;
    void finishIk(std::size_t attempts);

    std::optional<JointState> last_goal;
    std::optional<std::string_view> last_source;
    JointPath cached_ik;

private:
    std::optional<std::array<double, 5>> window_;
    std::optional<std::int64_t> ik_revision_;
    std::optional<JointState> ik_start_;
    double next_ik_time_s_ = -std::numeric_limits<double>::infinity();
    bool delayed_retry_ = false;
    std::size_t seed_offset_ = 0;
};

std::vector<Eigen::Vector3d> positionIkTargets(
    const Eigen::Vector3d& target, const Eigen::Vector3d& seed_position,
    const std::optional<Eigen::Vector3d>& nearest_graph_position, double radius_m);
std::string_view classifyGraphGoalRejections(bool has_samples, const std::vector<std::string>& reasons);

struct PositionKinematics {
    int base_id;
    int body_id;
    Eigen::Matrix3d robot_from_mujoco_base;
    std::array<int, 5> joint_ids;
};

Eigen::Vector3d goalPosition(const mjModel& model, const mjData& data,
                             const PositionKinematics& kinematics);
std::pair<Eigen::Vector3d, PositionJacobian> goalPositionAndJacobian(
    const mjModel& model, const mjData& data, const PositionKinematics& kinematics);

// Projection mutates the supplied private MuJoCo data and never certifies motion.
Eigen::Vector3d projectJointConfiguration(
    const mjModel& model, mjData& data, const std::array<int, 5>& addresses,
    const PositionKinematics& kinematics, const JointState& joints);

// The scheduler can pause between iterations to check the scene and deadline.
class PositionIkSearch {
public:
    PositionIkSearch(const GoalJoints& seed, const Eigen::Vector3d& target,
                     const GoalJoints& lower, const GoalJoints& upper, int max_iterations,
                     double position_tolerance_m, double damping, double max_joint_step_rad,
                     double step_size);

    bool hasNext() const { return iterations_remaining_ > 0; }
    std::optional<GoalJoints> advance(
        const mjModel& model, mjData& data, const PositionKinematics& kinematics,
        const std::array<int, 5>& qpos_addresses, const JointState& lower,
        const JointState& upper, const std::array<bool, 5>& limited);

private:
    GoalJoints current_;
    Eigen::Vector3d target_;
    int iterations_remaining_;
    double position_tolerance_m_;
    double damping_;
    double max_joint_step_rad_;
    double step_size_;
};

// A position IK update proposes joint angles. The caller must certify the goal and route.
std::optional<GoalJoints> positionIkStep(const GoalJoints& current, const PositionJacobian& jacobian,
                                        const Eigen::Vector3d& position_error, const GoalJoints& lower,
                                        const GoalJoints& upper, double damping, double max_joint_step,
                                        double step_size);

using GoalPositions = Eigen::Matrix<double, Eigen::Dynamic, 3, Eigen::RowMajor>;
using SeedConfigurations = Eigen::Matrix<double, Eigen::Dynamic, 5, Eigen::RowMajor>;
using GoalWindow = std::vector<std::pair<int, double>>;
GoalWindow selectGoalWindow(const Eigen::Ref<const GoalPositions>& positions,
                            const Eigen::Vector3d& target, double clearance_m, double tolerance_m);
std::vector<int> rankGraphGoals(std::vector<std::tuple<int, double, double>> candidates,
                                double preferred_clearance_m);
std::vector<GoalJoints> positionIkSeeds(const Eigen::Ref<const SeedConfigurations>& joints,
                                        const Eigen::Ref<const GoalPositions>& positions,
                                        const Eigen::Vector3d& target, const GoalJoints& seed,
                                        const GoalJoints& lower, const GoalJoints& upper, int max_seeds);
}
