#include "planning/collision/collision_context.hh"

#include <algorithm>
#include <map>

namespace planning {

std::optional<ContactState> CollisionContext::contactState(const JointState& joints) {
    if (!setJointConfiguration(*model_, *data_, joints, arm_.qpos_addresses, arm_.lower, arm_.upper,
                               arm_.limited))
        return std::nullopt;
    const auto contacts = robotContacts(*data_, arm_.robot_geoms, settings_.static_margin_m, false);
    ContactState state{"CLEAR", {}, settings_.static_margin_m};
    std::map<std::pair<int, int>, double> pairs;
    for (const auto& contact : contacts) {
        const auto key = std::make_pair(std::min(contact.geom1, contact.geom2),
                                        std::max(contact.geom1, contact.geom2));
        const auto found = pairs.find(key);
        if (found == pairs.end())
            pairs.emplace(key, contact.distance);
        else
            found->second = std::min(found->second, contact.distance);
    }
    for (const auto& pair : pairs) {
        state.pairs.push_back(pair);
        state.min_distance = std::min(state.min_distance, pair.second);
    }
    if (!pairs.empty())
        state.status = state.min_distance < 0.    ? "PENETRATION"
                       : state.min_distance == 0. ? "CONTACT"
                                                  : "SAFETY_MARGIN";
    return state;
}

std::optional<MarginState> CollisionContext::marginState(const JointState& joints) {
    if (!human_checks_ || !ready())
        return std::nullopt;
    const auto contact = contactState(joints);
    if (!contact || contact->status != "CLEAR")
        return std::nullopt;
    std::vector<CapsuleSegment> capsules;
    for (const auto& capsule : human_.capsules)
        capsules.push_back({capsule.start, capsule.end, capsule.radius});
    const auto report = robotHumanClearance(*model_, *data_, arm_.base_id, boxes_, capsules,
                                            robot_from_mujoco_, true);
    if (!report || !ready() || report->nearest.clearance_m <= 0. || capsules.empty() ||
        report->nearest.pair_clearances_m.size() != boxes_.size() * capsules.size())
        return std::nullopt;
    MarginState state{report->nearest.clearance_m <= settings_.human_margin_m ? "NEAR" : "FAR",
                      report->nearest.clearance_m,
                      {}};
    for (std::size_t index = 0; index < report->nearest.pair_clearances_m.size(); ++index) {
        const auto& capsule = human_.capsules[index % capsules.size()];
        state.pairs.emplace(std::make_tuple(static_cast<int>(index / capsules.size()),
                                            capsule.body_id, capsule.segment_id),
                            report->nearest.pair_clearances_m[index]);
    }
    return state;
}

bool CollisionContext::contactTransition(const JointState& start, const JointState& goal,
                                         std::optional<ContactState> initial) {
    if (human_checks_)
        return false;
    const auto revision = revision_;
    return checkContactTransition(
        start, goal, std::min(settings_.max_joint_step_rad, .005), settings_.static_margin_m,
        std::move(initial), [&](const JointState& q) { return contactState(q); },
        [&] { return revision_ == revision; });
}

bool CollisionContext::marginTransition(const JointState& start, const JointState& goal) {
    const auto revision = revision_;
    return checkMarginTransition(
        start, goal, std::min(settings_.max_joint_step_rad, .005), settings_.human_margin_m,
        [&](const JointState& q) { return marginState(q); }, [&] { return revision_ == revision; },
        [&] { return ready() && human_checks_; });
}

JointPath CollisionContext::contactRetreat(const JointState& start, int max_steps,
                                           double max_segment_delta_rad) {
    if (human_checks_)
        return {};
    const auto revision = revision_;
    const auto unchanged = [&] { return revision_ == revision; };
    return findContactRetreat(
        start, max_steps, std::min({settings_.max_joint_step_rad, max_segment_delta_rad, .01}),
        settings_.static_margin_m, arm_.limited, arm_.lower, arm_.upper,
        [&](const JointState& q) { return contactState(q); },
        [&](const JointState& a, const JointState& b, const ContactState& initial) {
            return checkContactTransition(
                a, b, std::min(settings_.max_joint_step_rad, .005), settings_.static_margin_m,
                initial, [&](const JointState& q) { return contactState(q); }, unchanged);
        },
        [&](const JointState& q) { return state(q).issue == StateIssue::None; }, unchanged);
}

MarginRetreat CollisionContext::marginRetreat(const JointState& start, int max_steps,
                                              double max_segment_delta_rad,
                                              double max_joint_delta_rad) {
    const auto revision = revision_;
    const auto unchanged = [&] { return revision_ == revision; };
    return findMarginRetreat(
        start, max_steps, std::min({.01, settings_.max_joint_step_rad, max_segment_delta_rad}),
        std::min(max_segment_delta_rad, max_joint_delta_rad), settings_.human_margin_m,
        settings_.static_margin_m, [&](const JointState& q) { return marginState(q); },
        [&](const JointState& a, const JointState& b) {
            return checkMarginTransition(
                a, b, std::min(settings_.max_joint_step_rad, .005), settings_.human_margin_m,
                [&](const JointState& q) { return marginState(q); }, unchanged,
                [&] { return ready(); });
        },
        [&](const JointState& q) { return state(q).issue == StateIssue::None; },
        [&](const JointState& q) -> std::string {
            const auto certificate = state(q);
            switch (certificate.issue) {
            case StateIssue::None:
                return "NOT_IN_HUMAN_MARGIN";
            case StateIssue::HumanDataUnknown:
                return "HUMAN_DATA_UNKNOWN";
            case StateIssue::InvalidJoints:
                return "INVALID_JOINTS";
            case StateIssue::Contact:
                return "MUJOCO_CONTACT";
            case StateIssue::HumanNear:
                return certificate.human_clearance_m && *certificate.human_clearance_m <= 0.
                           ? "HUMAN_OVERLAP"
                           : "HUMAN_COLLISION";
            case StateIssue::HumanGeometryUnknown:
                return "HUMAN_GEOMETRY_UNKNOWN";
            }
            return "UNKNOWN_REJECTION";
        },
        [&] { return human_checks_ && ready(); }, unchanged);
}

} // namespace planning
