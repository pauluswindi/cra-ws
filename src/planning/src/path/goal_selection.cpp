#include "planning/path/goal_selection.hh"
#include "planning/collision/collision_filter.hh"
#include <Eigen/LU>
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace planning {
namespace {

using WorldPosition = Eigen::Map<const Eigen::Vector3d>;

bool jointsWithin(const JointState& first, const JointState& second, double tolerance_rad) {
    for (std::size_t joint = 0; joint < first.size(); ++joint) {
        if (!(std::abs(first[joint] - second[joint]) <= tolerance_rad)) return false;
    }
    return true;
}

Eigen::Matrix3d worldToRobot(const mjModel& model, const mjData& data,
                             const PositionKinematics& kinematics) {
    if (kinematics.base_id < 0 || kinematics.base_id >= model.nbody ||
        kinematics.body_id < 0 || kinematics.body_id >= model.nbody) {
        throw std::invalid_argument("Invalid IK body index");
    }
    using WorldRotation = Eigen::Map<const Eigen::Matrix<double, 3, 3, Eigen::RowMajor>>;
    const WorldRotation base_rotation(data.xmat + 9 * kinematics.base_id);
    return kinematics.robot_from_mujoco_base * base_rotation.transpose();
}

Eigen::Vector3d worldPositionOffset(const mjData& data, const PositionKinematics& kinematics) {
    return WorldPosition(data.xpos + 3 * kinematics.body_id) -
           WorldPosition(data.xpos + 3 * kinematics.base_id);
}

}  // namespace

void GoalSelectionState::begin(const Eigen::Vector3d& target, double tolerance_m, double clearance_m) {
    if (!target.allFinite() || !std::isfinite(tolerance_m) ||
        !(clearance_m >= 0.0 && clearance_m < tolerance_m)) {
        throw std::invalid_argument("Invalid Cartesian goal window");
    }
    const std::array<double, 5> window{target.x(), target.y(), target.z(), tolerance_m, clearance_m};
    if (window_ != window) {
        *this = GoalSelectionState{};
        window_ = window;
    }
    delayed_retry_ = false;
}

void GoalSelectionState::remember(const JointState& goal) {
    last_goal = goal;
    const bool from_ik = std::any_of(cached_ik.begin(), cached_ik.end(), [&](const auto& cached) {
        return jointsWithin(goal, cached, 1e-6);
    });
    last_source = from_ik ? "IK" : "GRAPH";
}

void GoalSelectionState::cacheIkGoal(const JointState& goal) {
    const bool duplicate = std::any_of(cached_ik.begin(), cached_ik.end(), [&](const auto& cached) {
        return jointsWithin(goal, cached, 1e-3);
    });
    if (duplicate) return;
    cached_ik.push_back(goal);
    constexpr int kCacheSize = 4;
    if (cached_ik.size() > kCacheSize) cached_ik.erase(cached_ik.begin(), cached_ik.end() - kCacheSize);
}

std::optional<std::string_view> GoalSelectionState::beginIk(
    std::int64_t revision, const JointState& seed, double retry_interval_s,
    const std::function<double()>& monotonic_now
) {
    if (ik_revision_ == revision && ik_start_ && jointsWithin(seed, *ik_start_, .01)) {
        return "IK_SCENE_ALREADY_TRIED";
    }
    if (monotonic_now() < next_ik_time_s_) {
        delayed_retry_ = true;
        return "IK_RETRY_COOLDOWN";
    }
    ik_revision_ = revision;
    ik_start_ = seed;
    next_ik_time_s_ = monotonic_now() + retry_interval_s;
    return std::nullopt;
}

bool GoalSelectionState::retryDue(double now_s) const {
    return delayed_retry_ && now_s >= next_ik_time_s_;
}

std::size_t GoalSelectionState::seedIndex(std::size_t attempt, std::size_t seed_count) const {
    if (seed_count == 0) throw std::invalid_argument("IK requires at least one seed");
    return (attempt + seed_offset_) % seed_count;
}

void GoalSelectionState::finishIk(std::size_t attempts) {
    seed_offset_ += attempts;
}

std::vector<Eigen::Vector3d> positionIkTargets(
    const Eigen::Vector3d& target, const Eigen::Vector3d& seed_position,
    const std::optional<Eigen::Vector3d>& nearest_graph_position, double radius_m
) {
    std::vector<Eigen::Vector3d> points;
    if (nearest_graph_position) points.push_back(*nearest_graph_position);
    const Eigen::Vector3d direction = seed_position - target;
    const double distance_m = direction.norm();
    if (distance_m > 1e-9) points.push_back(target + direction / distance_m * radius_m);
    for (int axis = 0; axis < 3; ++axis) {
        points.push_back(target + Eigen::Vector3d::Unit(axis) * radius_m);
    }
    return points;
}

std::string_view classifyGraphGoalRejections(
    bool has_samples, const std::vector<std::string>& reasons
) {
    if (!has_samples) return "NO_GRAPH_SAMPLES";
    if (reasons.size() == 1 && reasons.front() == "HUMAN_COLLISION") {
        return "GRAPH_GOALS_BLOCKED_HUMAN";
    }
    if (std::all_of(reasons.begin(), reasons.end(), [](const auto& reason) {
            return reason == "MUJOCO_CONTACT" || reason == "INVALID_JOINTS";
        })) {
        return "GRAPH_GOALS_BLOCKED_STATIC_OR_LIMITS";
    }
    return "GRAPH_GOALS_REJECTED_MIXED";
}

Eigen::Vector3d goalPosition(const mjModel& model, const mjData& data,
                             const PositionKinematics& kinematics) {
    const Eigen::Matrix3d world_to_robot = worldToRobot(model, data, kinematics);
    return world_to_robot * worldPositionOffset(data, kinematics);
}

std::pair<Eigen::Vector3d, PositionJacobian> goalPositionAndJacobian(
    const mjModel& model, const mjData& data, const PositionKinematics& kinematics
) {
    const Eigen::Matrix3d world_to_robot = worldToRobot(model, data, kinematics);
    Eigen::Matrix<double, 3, Eigen::Dynamic, Eigen::RowMajor> world_jacobian(3, model.nv);
    world_jacobian.setZero();
    mj_jacBody(&model, &data, world_jacobian.data(), nullptr, kinematics.body_id);
    PositionJacobian arm_jacobian;
    for (std::size_t joint = 0; joint < kinematics.joint_ids.size(); ++joint) {
        const int joint_id = kinematics.joint_ids[joint];
        if (joint_id < 0 || joint_id >= model.njnt) {
            throw std::invalid_argument("Invalid IK joint index");
        }
        arm_jacobian.col(joint) = world_jacobian.col(model.jnt_dofadr[joint_id]);
    }
    return {world_to_robot * worldPositionOffset(data, kinematics),
            world_to_robot * arm_jacobian};
}

Eigen::Vector3d projectJointConfiguration(
    const mjModel& model, mjData& data, const std::array<int, 5>& addresses,
    const PositionKinematics& kinematics, const JointState& joints
) {
    for (std::size_t joint = 0; joint < joints.size(); ++joint) {
        if (addresses[joint] < 0 || addresses[joint] >= model.nq || !std::isfinite(joints[joint])) {
            throw std::invalid_argument("Invalid joint configuration");
        }
    }
    for (std::size_t joint = 0; joint < joints.size(); ++joint) {
        data.qpos[addresses[joint]] = joints[joint];
    }
    mj_forward(&model, &data);
    return goalPosition(model, data, kinematics);
}

PositionIkSearch::PositionIkSearch(
    const GoalJoints& seed, const Eigen::Vector3d& target, const GoalJoints& lower,
    const GoalJoints& upper, int max_iterations, double position_tolerance_m,
    double damping, double max_joint_step_rad, double step_size
)
    : current_(seed.cwiseMax(lower).cwiseMin(upper)),
      target_(target),
      iterations_remaining_(max_iterations),
      position_tolerance_m_(position_tolerance_m),
      damping_(damping),
      max_joint_step_rad_(max_joint_step_rad),
      step_size_(step_size) {
    if (seed.hasNaN() || lower.hasNaN() || upper.hasNaN()) {
        current_.setConstant(std::numeric_limits<double>::quiet_NaN());
    }
}

std::optional<GoalJoints> PositionIkSearch::advance(
    const mjModel& model, mjData& data, const PositionKinematics& kinematics,
    const std::array<int, 5>& qpos_addresses, const JointState& lower,
    const JointState& upper, const std::array<bool, 5>& limited
) {
    if (!hasNext()) return std::nullopt;
    --iterations_remaining_;
    JointState joints;
    std::copy_n(current_.data(), joints.size(), joints.begin());
    if (!setJointConfiguration(model, data, joints, qpos_addresses, lower, upper, limited)) {
        iterations_remaining_ = 0;
        return std::nullopt;
    }

    const auto [position, jacobian] = goalPositionAndJacobian(model, data, kinematics);
    const Eigen::Vector3d error = target_ - position;
    if (error.norm() <= position_tolerance_m_) {
        iterations_remaining_ = 0;
        return current_;
    }

    const Eigen::Map<const GoalJoints> lower_bound(lower.data());
    const Eigen::Map<const GoalJoints> upper_bound(upper.data());
    const auto next = positionIkStep(current_, jacobian, error, lower_bound, upper_bound,
                                    damping_, max_joint_step_rad_, step_size_);
    if (next) {
        current_ = *next;
    } else {
        iterations_remaining_ = 0;
    }
    return std::nullopt;
}

std::optional<GoalJoints> positionIkStep(const GoalJoints& current, const PositionJacobian& jacobian,
                                        const Eigen::Vector3d& position_error, const GoalJoints& lower,
                                        const GoalJoints& upper, double damping, double max_joint_step,
                                        double step_size) {
    Eigen::Matrix3d system = jacobian * jacobian.transpose();
    system.diagonal().array() += damping * damping;
    GoalJoints delta = jacobian.transpose() * system.partialPivLu().solve(position_error);
    const double norm = delta.norm();
    if (!std::isfinite(norm)) return std::nullopt;
    if (norm > max_joint_step) delta *= max_joint_step / norm;
    return (current + step_size * delta).cwiseMax(lower).cwiseMin(upper);
}

namespace {
GoalWindow distancesTo(const Eigen::Ref<const GoalPositions>& positions,
                       const Eigen::Vector3d& target, double minimum, double maximum) {
    GoalWindow candidates;
    for (Eigen::Index i = 0; i < positions.rows(); ++i) {
        const double distance = (positions.row(i).transpose() - target).norm();
        if (distance >= minimum && distance <= maximum)
            candidates.emplace_back(i, distance);
    }
    std::stable_sort(candidates.begin(), candidates.end(),
                     [](const auto& a, const auto& b) { return a.second < b.second; });
    return candidates;
}
}

GoalWindow selectGoalWindow(const Eigen::Ref<const GoalPositions>& positions,
                            const Eigen::Vector3d& target, double clearance_m, double tolerance_m) {
    return distancesTo(positions, target, clearance_m, tolerance_m);
}

std::vector<int> rankGraphGoals(std::vector<std::tuple<int, double, double>> candidates,
                                double preferred_clearance_m) {
    auto key = [preferred_clearance_m](const auto& row) {
        const auto& [index, distance, clearance] = row;
        return std::make_tuple(-std::min(clearance, preferred_clearance_m), distance, index);
    };
    std::sort(candidates.begin(), candidates.end(),
              [&](const auto& a, const auto& b) { return key(a) < key(b); });
    std::vector<int> order;
    for (const auto& row : candidates) order.push_back(std::get<0>(row));
    return order;
}

std::vector<GoalJoints> positionIkSeeds(const Eigen::Ref<const SeedConfigurations>& joints,
                                        const Eigen::Ref<const GoalPositions>& positions,
                                        const Eigen::Vector3d& target, const GoalJoints& seed,
                                        const GoalJoints& lower, const GoalJoints& upper, int max_seeds) {
    if (joints.rows() != positions.rows() || max_seeds < 1)
        throw std::invalid_argument("Invalid IK seed configurations");
    auto nearest = distancesTo(positions, target, 0., std::numeric_limits<double>::infinity());
    if (nearest.size() > 64) nearest.resize(64);
    std::vector<GoalJoints> seeds{seed};
    const double offsets[5][5] = {
        {0., .6, -.6, .6, 0.}, {0., -.6, .6, -.6, 0.}, {.7, .3, -.4, .2, .7},
        {-.7, -.3, .4, -.2, -.7}, {0., 0., 0., .8, -.8},
    };
    for (int attempt = 0; attempt < max_seeds - 1; ++attempt) {
        GoalJoints next = seed;
        double best = -1.;
        // Choose the candidate furthest from its nearest previously chosen seed.
        for (const auto& candidate : nearest) {
            const GoalJoints q = joints.row(candidate.first).transpose();
            double distance = std::numeric_limits<double>::infinity();
            for (const auto& other : seeds) distance = std::min(distance, (q - other).norm());
            if (distance > best) {
                best = distance;
                next = q;
            }
        }
        if (best < .2) {
            const Eigen::Map<const GoalJoints> offset(offsets[attempt % 5]);
            next = (seed + offset).cwiseMax(lower).cwiseMin(upper);
        }
        seeds.push_back(next);
    }
    return seeds;
}
}
