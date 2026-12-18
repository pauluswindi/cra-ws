#include "planning/graph/joint_graph.hh"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <stdexcept>

namespace planning {

JointGraph::JointGraph(JointPath joints, const std::vector<std::array<int, 2>>& edges,
                       const std::vector<double>& costs_rad)
    : joints_(std::move(joints)), adjacency_(joints_.size()) {
    if (joints_.empty()) {
        throw std::invalid_argument("Invalid joint graph configurations");
    }
    for (const auto& configuration : joints_) {
        if (!std::all_of(configuration.begin(), configuration.end(),
                         [](double angle_rad) { return std::isfinite(angle_rad); })) {
            throw std::invalid_argument("Invalid joint graph configurations");
        }
    }
    if (edges.size() != costs_rad.size()) {
        throw std::invalid_argument("Invalid joint graph costs");
    }
    for (std::size_t edge = 0; edge < edges.size(); ++edge) {
        const auto [from, to] = edges[edge];
        if (from < 0 || to < 0 || from >= size() || to >= size()) {
            throw std::invalid_argument("Invalid joint graph edges");
        }
        const double cost_rad = costs_rad[edge];
        if (!std::isfinite(cost_rad) || cost_rad < 0.0) {
            throw std::invalid_argument("Invalid joint graph costs");
        }
        double distance_squared = 0.0;
        for (std::size_t joint = 0; joint < joints_[from].size(); ++joint) {
            const double delta_rad = joints_[from][joint] - joints_[to][joint];
            distance_squared += delta_rad * delta_rad;
        }
        const double expected_rad = std::sqrt(distance_squared);
        if (!std::isfinite(expected_rad) ||
            std::abs(expected_rad - cost_rad) > 1e-6 + 1e-4 * expected_rad) {
            throw std::invalid_argument("Joint edge costs do not match joint distances");
        }
        if (from == to) {
            continue;
        }
        adjacency_.at(from).emplace_back(to, cost_rad);
        adjacency_.at(to).emplace_back(from, cost_rad);
    }
}

const JointGraph::Neighbors& JointGraph::neighbors(int node) const {
    return adjacency_.at(node);
}

JointGraph::Neighbors JointGraph::nearby(const JointState& target, double max_joint_delta_rad,
                                        int count) const {
    return nearest(target, max_joint_delta_rad, count, {});
}

JointGraph::Neighbors JointGraph::localNeighbors(int node, const std::vector<bool>& frontier,
                                                double max_joint_delta_rad, int count) const {
    if (frontier.size() != joints_.size()) {
        throw std::invalid_argument("Invalid frontier mask");
    }

    // Skip the current frontier and any edge already stored in the roadmap.
    auto excluded = frontier;
    excluded.at(node) = true;
    for (const auto& neighbor : neighbors(node)) {
        excluded[neighbor.first] = true;
    }
    return nearest(joints_.at(node), max_joint_delta_rad, count, excluded);
}

JointGraph::Neighbors JointGraph::nearest(const JointState& target, double max_joint_delta_rad,
                                         int count, const std::vector<bool>& excluded) const {
    Neighbors candidates;
    for (std::size_t node = 0; node < joints_.size(); ++node) {
        if (!excluded.empty() && excluded[node]) {
            continue;
        }

        // Check each joint against the connector limit, then rank by total distance.
        double squared_distance = 0.0;
        double largest_delta_rad = 0.0;
        for (std::size_t joint = 0; joint < target.size(); ++joint) {
            const double delta_rad = target[joint] - joints_[node][joint];
            largest_delta_rad = std::max(largest_delta_rad, std::abs(delta_rad));
            squared_distance += delta_rad * delta_rad;
        }
        if (largest_delta_rad <= max_joint_delta_rad) {
            candidates.emplace_back(node, std::sqrt(squared_distance));
        }
    }

    const auto limit = std::min(candidates.size(), static_cast<std::size_t>(count));
    // Equal distances retain the original roadmap order.
    const auto closer = [](const auto& a, const auto& b) {
        if (a.second == b.second) {
            return a.first < b.first;
        }
        return a.second < b.second;
    };
    std::partial_sort(candidates.begin(), candidates.begin() + limit, candidates.end(), closer);
    candidates.resize(limit);
    return candidates;
}

}  // namespace planning
