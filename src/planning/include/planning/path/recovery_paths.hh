#pragma once

#include "planning/collision/collision_filter.hh"

#include <string>

namespace planning {
struct MarginRetreat {
    JointPath path;
    std::string reason;
    std::optional<std::string> stop_condition;
    int steps = 0, endpoint_checks = 0, transition_checks = 0, screened_candidates = 0;
    std::optional<double> initial_clearance_m, final_clearance_m, gain_m;
    std::optional<bool> final_transition_valid;
};

MarginRetreat findMarginRetreat(
    const JointState& start, int max_steps, double step_rad, double max_delta_rad,
    double margin_m, double min_gain_m,
    const std::function<std::optional<MarginState>(const JointState&)>& state_at,
    const std::function<bool(const JointState&, const JointState&)>& transition_valid,
    const std::function<bool(const JointState&)>& state_valid,
    const std::function<std::string(const JointState&)>& diagnose,
    const std::function<bool()>& human_ready, const std::function<bool()>& revision_current);

JointPath findContactRetreat(
    const JointState& start, int max_steps, double step_rad, double margin_m,
    const std::array<bool, 5>& limited, const JointState& lower, const JointState& upper,
    const std::function<std::optional<ContactState>(const JointState&)>& state_at,
    const std::function<bool(const JointState&, const JointState&, const ContactState&)>& transition_valid,
    const std::function<bool(const JointState&)>& state_valid, const std::function<bool()>& revision_current);
}
