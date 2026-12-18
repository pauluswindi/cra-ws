#pragma once

#include "planning/joint_state.hh"

#include <functional>
#include <optional>
#include <string_view>
#include <utility>

namespace planning {
enum class ExtensionStatus { Trapped, Advanced, Reached };

struct Extension {
    ExtensionStatus status;
    JointState candidate;
    bool added;
};

// The caller selects a certified parent. Checks must include scene freshness.
Extension extendTree(const JointState& parent, const JointState& target, double step_size_rad,
                     bool from_start, bool at_capacity, const std::function<void()>& node_limit,
                     const std::function<bool(const JointState&)>& state_valid,
                     const std::function<bool(const JointState&, const JointState&)>& edge_valid);

using ToolPosition = std::array<double, 3>;
std::optional<std::pair<JointState, double>> backwardSample(
    const JointState& start, const JointState& goal, const JointState& lower, const JointState& upper,
    double step_rad, const std::function<ToolPosition(const JointState&)>& project,
    const std::function<bool()>& alive);

std::optional<std::string_view> rrtSearchIssue(
    bool revision_current, bool human_obstacles_enabled, const std::function<bool()>& human_ready,
    const std::function<double()>& clock_seconds, double deadline_s);

// Check all states before edges, in the direction in which Motion will travel.
std::optional<std::string_view> certifyRrtPath(
    const JointPath& path, const std::function<bool(const JointState&)>& state_valid,
    const std::function<bool(const JointState&, const JointState&)>& edge_valid);

// Retain the active side and total iteration count between cooperative slices.
class BidirectionalSearch {
public:
    using Grow = std::function<int(int tree, int iteration)>;
    using Advance = std::function<std::pair<ExtensionStatus, int>(int tree, int target_node, bool first)>;
    void setMaxConnectSteps(int steps);
    // A successful connection is always returned in start-node, goal-node order.
    std::optional<std::pair<int, int>> run(int max_iterations, const std::function<bool()>& alive,
                                           const Grow& grow, const Advance& advance);
private:
    int turn_ = 0;
    int iterations_ = 0;
    int max_connect_steps_ = 0;
};
}
