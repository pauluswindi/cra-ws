#include "planning/collision/collision_filter.hh"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <stdexcept>

namespace planning {
namespace {

constexpr double kHumanClearanceToleranceM = 1e-9;
constexpr double kContactClearanceToleranceM = 1e-5;

struct JointSegment {
    JointState start;
    JointState delta;
    std::int64_t steps;

    JointState sample(double fraction) const {
        JointState joints;
        for (std::size_t joint = 0; joint < joints.size(); ++joint) {
            joints[joint] = start[joint] + delta[joint] * fraction;
        }
        return joints;
    }
};

std::optional<JointSegment> sampleSegment(const JointState& start, const JointState& goal,
                                          double max_joint_step_rad, std::int64_t minimum_steps) {
    if (!std::isfinite(max_joint_step_rad) || max_joint_step_rad <= 0.0) {
        return std::nullopt;
    }

    JointState delta;
    double largest_delta_rad = 0.0;
    for (std::size_t joint = 0; joint < start.size(); ++joint) {
        delta[joint] = goal[joint] - start[joint];
        if (!std::isfinite(delta[joint])) {
            return std::nullopt;
        }
        largest_delta_rad = std::max(largest_delta_rad, std::abs(delta[joint]));
    }

    const double required_steps = std::ceil(largest_delta_rad / max_joint_step_rad);
    if (required_steps >= static_cast<double>(std::numeric_limits<std::int64_t>::max())) {
        return std::nullopt;
    }
    const auto steps = std::max(minimum_steps, static_cast<std::int64_t>(required_steps));
    return JointSegment{start, delta, steps};
}

template <typename CheckSample>
bool checkRecoverySamples(
    const JointState& start, const JointState& goal, double max_joint_step_rad,
    CheckSample check_sample
) {
    const auto segment = sampleSegment(start, goal, max_joint_step_rad, 2);
    if (!segment) {
        return false;
    }
    // The caller has already obtained the initial contact or clearance state.
    for (std::int64_t index = 1; index <= segment->steps; ++index) {
        const double fraction = static_cast<double>(index) / segment->steps;
        if (!check_sample(segment->sample(fraction))) {
            return false;
        }
    }
    return true;
}

}  // namespace

ArmModelInfo describeArmModel(const mjModel& model, const std::vector<std::string>& joint_names) {
    ArmModelInfo result{};
    if (joint_names.size() != result.joint_ids.size()) {
        throw std::invalid_argument("Expected five arm joints");
    }
    for (std::size_t i = 0; i < joint_names.size(); ++i) {
        const auto& name = joint_names[i];
        const int joint = mj_name2id(&model, mjOBJ_JOINT, name.c_str());
        if (joint < 0) {
            throw std::invalid_argument("Joint not found: " + name);
        }
        if (model.jnt_type[joint] != mjJNT_HINGE) {
            throw std::invalid_argument("Expected hinge joint: " + name);
        }
        result.joint_ids[i] = joint;
        result.qpos_addresses[i] = model.jnt_qposadr[joint];
        result.lower[i] = model.jnt_range[2 * joint];
        result.upper[i] = model.jnt_range[2 * joint + 1];
        result.limited[i] = model.jnt_limited[joint];
    }

    result.base_id = mj_name2id(&model, mjOBJ_BODY, "base_link");
    if (result.base_id < 0) {
        throw std::invalid_argument("Robot body 'base_link' not found");
    }
    // Only collision-enabled geometries below base_link belong to the arm.
    for (int geom = 0; geom < model.ngeom; ++geom) {
        if (model.geom_contype[geom] == 0 && model.geom_conaffinity[geom] == 0) {
            continue;
        }
        for (int body = model.geom_bodyid[geom]; body > 0; body = model.body_parentid[body]) {
            if (body == result.base_id) {
                result.robot_geoms.push_back(geom);
                break;
            }
        }
    }
    if (result.robot_geoms.empty()) {
        throw std::runtime_error("No robot collision geoms found");
    }
    return result;
}

void initializeCollisionMargins(mjModel& model, mjData& data, double margin_m) {
    for (int geom = 0; geom < model.ngeom; ++geom) {
        model.geom_margin[geom] = std::max(model.geom_margin[geom], margin_m);
    }
    mj_forward(&model, &data);
}

bool setJointConfiguration(const mjModel& model, mjData& data, const JointState& joints,
                           const std::array<int, 5>& qpos_addresses, const JointState& lower,
                           const JointState& upper, const std::array<bool, 5>& limited) {
    for (std::size_t joint = 0; joint < joints.size(); ++joint) {
        const int address = qpos_addresses[joint];
        const double angle_rad = joints[joint];
        if (address < 0 || address >= model.nq || !std::isfinite(angle_rad)) {
            return false;
        }
        if (limited[joint] && !(angle_rad >= lower[joint] && angle_rad <= upper[joint])) {
            return false;
        }
    }

    // Update MuJoCo only after the whole configuration passes validation.
    for (std::size_t joint = 0; joint < joints.size(); ++joint) {
        data.qpos[qpos_addresses[joint]] = joints[joint];
    }
    std::fill_n(data.qvel, model.nv, 0.0);
    mj_forward(&model, &data);
    return true;
}

std::vector<RobotContact> robotContacts(const mjData& data, const std::vector<int>& robot_geoms,
                                       double margin_m, bool first_only) {
    const auto belongsToRobot = [&](int geom) {
        return std::find(robot_geoms.begin(), robot_geoms.end(), geom) != robot_geoms.end();
    };
    std::vector<RobotContact> contacts;
    for (int index = 0; index < data.ncon; ++index) {
        const auto& contact = data.contact[index];
        const bool involves_robot = belongsToRobot(contact.geom1) || belongsToRobot(contact.geom2);
        if (!involves_robot || !(contact.dist <= margin_m)) {
            continue;
        }
        contacts.push_back({
            contact.geom1, contact.geom2, contact.dist,
            {contact.pos[0], contact.pos[1], contact.pos[2]},
            {contact.frame[0], contact.frame[1], contact.frame[2]},
        });
        if (first_only) {
            break;
        }
    }
    return contacts;
}

StateCertificate certifyRobotState(
    const mjData& data, const std::vector<int>& robot_geoms, double safety_margin_m,
    bool human_obstacles_enabled, const std::function<bool()>& human_ready,
    const std::function<bool()>& configure_joints,
    const std::function<HumanClearance()>& human_clearance
) {
    if (human_obstacles_enabled && !human_ready()) {
        return {StateIssue::HumanDataUnknown, std::nullopt, std::nullopt};
    }
    if (!configure_joints()) {
        return {StateIssue::InvalidJoints, std::nullopt, std::nullopt};
    }
    const auto contacts = robotContacts(data, robot_geoms, safety_margin_m, true);
    if (!contacts.empty()) {
        return {StateIssue::Contact, contacts.front(), std::nullopt};
    }
    if (!human_obstacles_enabled) {
        return {StateIssue::None, std::nullopt, std::nullopt};
    }
    const auto human = human_clearance();
    switch (human.status) {
        case HumanClearance::Status::Far:
            return {StateIssue::None, std::nullopt, human.clearance_m};
        case HumanClearance::Status::Near:
            return {StateIssue::HumanNear, std::nullopt, human.clearance_m};
        case HumanClearance::Status::Unknown:
            return {StateIssue::HumanGeometryUnknown, std::nullopt, human.clearance_m};
    }
    return {StateIssue::HumanGeometryUnknown, std::nullopt, std::nullopt};
}

bool humanObservationFresh(std::string_view status, std::optional<double> received_at_s,
                           std::optional<double> expires_at_s, double now_s, double timeout_s) {
    return status == "OBSERVED" && received_at_s && now_s - *received_at_s <= timeout_s &&
           (!expires_at_s || now_s <= *expires_at_s);
}

EdgeCheck checkEdge(const JointState& start, const JointState& goal, double max_joint_step_rad,
                    const std::function<bool(const JointState&)>& state_valid,
                    const std::function<bool()>& revision_current) {
    using Status = EdgeCheck::Status;
    const auto segment = sampleSegment(start, goal, max_joint_step_rad, 1);
    if (!segment) {
        return {Status::InvalidInput};
    }

    for (std::int64_t index = 0; index <= segment->steps; ++index) {
        const double fraction = static_cast<double>(index) / segment->steps;
        if (!state_valid(segment->sample(fraction))) {
            return {Status::StateInvalid, index, segment->steps + 1, fraction};
        }
        if (!revision_current()) {
            return {Status::SceneChanged};
        }
    }
    return {Status::Clear};
}

bool nonWorseningPairs(const MarginState& before, const MarginState& after, double margin_m) {
    if (before.pairs.size() != after.pairs.size()) {
        return false;
    }

    for (const auto& [pair, clearance_m] : after.pairs) {
        const auto prior = before.pairs.find(pair);
        if (prior == before.pairs.end()) {
            return false;
        }

        // Pairs inside the margin may hold clearance. Pairs outside must stay outside.
        const double clearance_floor_m = std::min(prior->second, margin_m);
        if (clearance_m < clearance_floor_m - kHumanClearanceToleranceM) {
            return false;
        }
    }
    return true;
}

bool checkMarginTransition(
    const JointState& start, const JointState& goal, double max_joint_step_rad, double margin_m,
    const std::function<std::optional<MarginState>(const JointState&)>& state_at,
    const std::function<bool()>& revision_current, const std::function<bool()>& human_ready
) {
    auto previous = state_at(start);
    if (!previous) {
        return false;
    }
    const auto check_sample = [&](const JointState& joints) {
        auto candidate = state_at(joints);
        if (!candidate || !revision_current() ||
            !nonWorseningPairs(*previous, *candidate, margin_m)) {
            return false;
        }
        previous = std::move(candidate);
        return true;
    };
    return checkRecoverySamples(start, goal, max_joint_step_rad, check_sample) &&
           human_ready() && revision_current();
}

bool checkContactTransition(
    const JointState& start, const JointState& goal, double max_joint_step_rad, double margin_m,
    std::optional<ContactState> initial,
    const std::function<std::optional<ContactState>(const JointState&)>& state_at,
    const std::function<bool()>& revision_current
) {
    if (!initial) {
        initial = state_at(start);
    }
    if (!initial) {
        return false;
    }

    using PairDistances = std::map<std::pair<int, int>, double>;
    const PairDistances original_pairs(initial->pairs.begin(), initial->pairs.end());
    auto previous_distances = original_pairs;
    const auto check_sample = [&](const JointState& joints) {
        const auto candidate = state_at(joints);
        if (!candidate || !revision_current()) {
            return false;
        }

        PairDistances distances(candidate->pairs.begin(), candidate->pairs.end());
        for (const auto& entry : distances) {
            if (original_pairs.count(entry.first) == 0) {
                return false;
            }
        }
        // Treat pairs missing from the contact report as clear at the search margin.
        for (const auto& entry : original_pairs) {
            const auto before = previous_distances.find(entry.first);
            const auto after = distances.find(entry.first);
            const double before_m = before == previous_distances.end() ? margin_m : before->second;
            const double after_m = after == distances.end() ? margin_m : after->second;
            if (after_m + kContactClearanceToleranceM < before_m) {
                return false;
            }
        }
        previous_distances = std::move(distances);
        return true;
    };
    return checkRecoverySamples(start, goal, max_joint_step_rad, check_sample);
}

}  // namespace planning
