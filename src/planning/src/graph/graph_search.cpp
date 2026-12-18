#include "planning/graph/graph_search.hh"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <stdexcept>

namespace planning {

RoadmapQuery::RoadmapQuery(const JointGraph& graph, const JointState& start, const JointState& goal,
                           double max_joint_delta_rad, int connection_count)
    : graph_(graph),
      start_(start),
      goal_(goal),
      max_joint_delta_rad_(max_joint_delta_rad) {
    const int start_node = graph.size();
    const int goal_node = start_node + 1;
    start_connections_ = connectEndpoint(start_node, start_, connection_count);
    goal_connections_ = connectEndpoint(goal_node, goal_, connection_count);

    double squared_distance = 0.0;
    for (std::size_t joint = 0; joint < start.size(); ++joint) {
        const double delta_rad = goal[joint] - start[joint];
        if (std::abs(delta_rad) > max_joint_delta_rad_) {
            return;
        }
        squared_distance += delta_rad * delta_rad;
    }
    const double cost_rad = std::sqrt(squared_distance);
    endpoint_edges_[start_node].emplace_back(goal_node, cost_rad);
    endpoint_edges_[goal_node].emplace_back(start_node, cost_rad);
}

JointState RoadmapQuery::configuration(int node) const {
    if (node == graph_.size()) {
        return start_;
    }
    if (node == graph_.size() + 1) {
        return goal_;
    }
    return graph_.configuration(node);
}

JointGraph::Neighbors RoadmapQuery::neighbors(int node) const {
    JointGraph::Neighbors result;
    const auto temporary = endpoint_edges_.find(node);
    if (temporary != endpoint_edges_.end()) {
        result = temporary->second;
    }
    if (node >= graph_.size()) {
        return result;
    }

    const auto& stored = graph_.neighbors(node);
    result.insert(result.end(), stored.begin(), stored.end());
    if (!reached_.empty() && reached_[node]) {
        const auto local = graph_.localNeighbors(node, reached_, max_joint_delta_rad_,
                                                local_connection_count_);
        result.insert(result.end(), local.begin(), local.end());
    }
    return result;
}

void RoadmapQuery::allowLocalConnections(const std::unordered_set<int>& reached, int count) {
    reached_.assign(graph_.size(), false);
    for (int node : reached) {
        if (0 <= node && node < graph_.size()) {
            reached_[node] = true;
        }
    }
    local_connection_count_ = count;
}

int RoadmapQuery::connectEndpoint(int endpoint, const JointState& configuration, int count) {
    auto nearby = graph_.nearby(configuration, max_joint_delta_rad_, count);
    for (const auto& [node, cost_rad] : nearby) {
        endpoint_edges_[node].emplace_back(endpoint, cost_rad);
    }
    endpoint_edges_[endpoint] = std::move(nearby);
    return static_cast<int>(endpoint_edges_[endpoint].size());
}

GraphGoalAttempts::GraphGoalAttempts(int limit) : limit_(limit) {
    if (limit < 1) throw std::invalid_argument("max_candidates must be positive");
}

GoalAttempt GraphGoalAttempts::add(const JointState& goal) {
    if (std::find(goals_.begin(), goals_.end(), goal) != goals_.end()) {
        return GoalAttempt::Duplicate;
    }
    if (full()) return GoalAttempt::Limit;
    goals_.push_back(goal);
    return GoalAttempt::Accepted;
}

void GraphSliceScheduler::advance(double budget_ms, int operation_limit,
                                  const std::function<GraphStep()>& step,
                                  const std::function<double()>& clock_seconds) {
    const double began_s = clock_seconds();
    const double deadline_s = began_s + budget_ms / 1000.0;
    ++statistics_.slices;
    statistics_.last_slice_operations = 0;

    std::string_view reason = "OPERATION_LIMIT";
    for (int operation = 0; operation < operation_limit; ++operation) {
        const auto result = step();
        if (result != GraphStep::Continue) {
            reason = result == GraphStep::Complete ? "COMPLETE" : "ERROR";
            break;
        }
        ++statistics_.last_slice_operations;
        if (clock_seconds() >= deadline_s) {
            reason = "TIME_BUDGET";
            break;
        }
    }
    if (reason == "TIME_BUDGET") {
        ++statistics_.time_budget_yields;
    } else if (reason == "OPERATION_LIMIT") {
        ++statistics_.operation_limit_yields;
    }
    statistics_.last_yield_reason = reason;
    statistics_.operations_total += statistics_.last_slice_operations;
    statistics_.last_slice_ms = (clock_seconds() - began_s) * 1000.0;
    statistics_.max_slice_ms = std::max(statistics_.max_slice_ms, statistics_.last_slice_ms);
    statistics_.work_ms += statistics_.last_slice_ms;
}

std::optional<std::string_view> graphRetryReason(
    bool snapshot_ready, bool human_observed, std::string_view search_failure,
    const std::function<bool()>& same_scene
) {
    if (!snapshot_ready) {
        return human_observed ? "SNAPSHOT_EXPIRED" : "SNAPSHOT_DATA_UNAVAILABLE";
    }
    if (search_failure == "HUMAN_VISION_UNKNOWN") return "SNAPSHOT_DATA_UNAVAILABLE";
    if (!same_scene()) return "SCENE_CHANGED";
    return std::nullopt;
}

}  // namespace planning
