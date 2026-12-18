#include "planning/rrt/rrt_connect.hh"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <stdexcept>

namespace planning {
Extension extendTree(const JointState& parent, const JointState& target, double step_size_rad,
                     bool from_start, bool at_capacity, const std::function<void()>& node_limit,
                     const std::function<bool(const JointState&)>& state_valid,
                     const std::function<bool(const JointState&, const JointState&)>& edge_valid) {
    double squared_distance = 0.0;
    for (size_t joint = 0; joint < parent.size(); ++joint) {
        const double delta = target[joint] - parent[joint];
        squared_distance += delta * delta;
    }
    const double distance = std::sqrt(squared_distance);
    if (distance <= 1e-12) return {ExtensionStatus::Reached, parent, false};
    if (at_capacity) {
        node_limit();
        return {ExtensionStatus::Trapped, parent, false};
    }

    auto candidate = target;
    const bool reached = distance <= step_size_rad;
    if (!reached) {
        for (size_t joint = 0; joint < parent.size(); ++joint) {
            candidate[joint] = parent[joint] + (target[joint] - parent[joint]) * (step_size_rad / distance);
        }
    }
    if (!state_valid(candidate)) return {ExtensionStatus::Trapped, candidate, false};
    // Validate goal-tree edges toward the root, in execution order.
    if (!edge_valid(from_start ? parent : candidate, from_start ? candidate : parent)) {
        return {ExtensionStatus::Trapped, candidate, false};
    }
    return {reached ? ExtensionStatus::Reached : ExtensionStatus::Advanced, candidate, true};
}

std::optional<std::pair<JointState, double>> backwardSample(
    const JointState& start, const JointState& goal, const JointState& lower, const JointState& upper,
    double step_rad, const std::function<ToolPosition(const JointState&)>& project,
    const std::function<bool()>& alive
) {
    if (!alive()) {
        return std::nullopt;
    }
    const auto origin = project(start);
    const auto target = project(goal);
    ToolPosition direction{};
    double squared_length = 0.0;
    for (std::size_t axis = 0; axis < direction.size(); ++axis) {
        direction[axis] = target[axis] - origin[axis];
        squared_length += direction[axis] * direction[axis];
    }
    const double length_m = std::sqrt(squared_length);
    if (length_m <= 1e-9) {
        return std::nullopt;
    }
    for (auto& component : direction) {
        component /= length_m;
    }

    std::optional<std::pair<JointState, double>> best;
    double best_projection_m = -1e-6;
    // Keep the joint and sign order deterministic for equally ranked probes.
    for (double sign : {1.0, -1.0}) {
        for (std::size_t joint = 0; joint < start.size(); ++joint) {
            if (!alive()) {
                return std::nullopt;
            }
            auto candidate = start;
            candidate[joint] = std::clamp(start[joint] + sign * step_rad, lower[joint], upper[joint]);
            const auto candidate_position = project(candidate);
            double projection_m = 0.0;
            for (std::size_t axis = 0; axis < direction.size(); ++axis) {
                projection_m += (candidate_position[axis] - origin[axis]) * direction[axis];
            }
            if (projection_m < best_projection_m) {
                best_projection_m = projection_m;
                best = std::make_pair(candidate, projection_m);
            }
        }
    }
    return best;
}

void BidirectionalSearch::setMaxConnectSteps(int steps) {
    if (steps < 0) {
        throw std::invalid_argument("Max connect steps must be nonnegative");
    }
    max_connect_steps_ = steps;
}

std::optional<std::pair<int, int>> BidirectionalSearch::run(
        int max_iterations, const std::function<bool()>& alive, const Grow& grow, const Advance& advance) {
    while (iterations_ < max_iterations && alive()) {
        const int node = grow(turn_, ++iterations_);
        if (node >= 0) {
            const int other = 1 - turn_;
            bool first = true;
            for (int steps = 0; max_connect_steps_ == 0 || steps < max_connect_steps_; ++steps) {
                auto [status, neighbor] = advance(other, node, first);
                if (status == ExtensionStatus::Trapped) break;
                if (status == ExtensionStatus::Reached) {
                    return turn_ == 0 ? std::make_pair(node, neighbor) : std::make_pair(neighbor, node);
                }
                first = false;
            }
        }
        turn_ = 1 - turn_;
    }
    return std::nullopt;
}

std::optional<std::string_view> rrtSearchIssue(
    bool revision_current, bool human_obstacles_enabled, const std::function<bool()>& human_ready,
    const std::function<double()>& clock_seconds, double deadline_s
) {
    if (!revision_current) return "ENVIRONMENT_CHANGED";
    if (human_obstacles_enabled && !human_ready()) return "HUMAN_VISION_UNKNOWN";
    if (clock_seconds() >= deadline_s) return "TIME_BUDGET_EXHAUSTED";
    return std::nullopt;
}

std::optional<std::string_view> certifyRrtPath(
    const JointPath& path, const std::function<bool(const JointState&)>& state_valid,
    const std::function<bool(const JointState&, const JointState&)>& edge_valid
) {
    for (const auto& joints : path) {
        if (!state_valid(joints)) return "state";
    }
    for (std::size_t index = 1; index < path.size(); ++index) {
        if (!edge_valid(path[index - 1], path[index])) return "edge";
    }
    return std::nullopt;
}

}
