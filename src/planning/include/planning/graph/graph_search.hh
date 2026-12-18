#pragma once

#include "planning/graph/joint_graph.hh"

#include <functional>
#include <optional>
#include <string_view>
#include <unordered_map>
#include <unordered_set>

namespace planning {

// Adds temporary endpoints to one stored roadmap. Collision checks run during search.
class RoadmapQuery {
public:
    RoadmapQuery(const JointGraph& graph, const JointState& start, const JointState& goal,
                 double max_joint_delta_rad, int connection_count);

    int graphSize() const { return graph_.size(); }
    int startConnectionCount() const { return start_connections_; }
    int goalConnectionCount() const { return goal_connections_; }
    JointState configuration(int node) const;
    JointGraph::Neighbors neighbors(int node) const;

    // Allow local edges from nodes reached during the first search.
    void allowLocalConnections(const std::unordered_set<int>& reached, int connection_count);

private:
    int connectEndpoint(int endpoint, const JointState& configuration, int connection_count);

    const JointGraph& graph_;
    JointState start_;
    JointState goal_;
    double max_joint_delta_rad_;
    std::unordered_map<int, JointGraph::Neighbors> endpoint_edges_;
    std::vector<bool> reached_;
    int start_connections_;
    int goal_connections_;
    int local_connection_count_ = 0;
};

enum class GraphStep { Continue, Complete, Error };

enum class GoalAttempt { Accepted, Duplicate, Limit };

// Count distinct joint goals for the same Cartesian target.
class GraphGoalAttempts {
public:
    explicit GraphGoalAttempts(int limit);
    GoalAttempt add(const JointState& goal);
    bool full() const { return count() >= limit_; }
    int count() const { return static_cast<int>(goals_.size()); }

private:
    int limit_;
    JointPath goals_;
};

struct GraphSliceStatistics {
    int slices = 0;
    int last_slice_operations = 0;
    int operations_total = 0;
    int time_budget_yields = 0;
    int operation_limit_yields = 0;
    double last_slice_ms = 0.0;
    double max_slice_ms = 0.0;
    double work_ms = 0.0;
    std::string_view last_yield_reason = "NOT_STARTED";
};

class GraphSliceScheduler {
public:
    void advance(double budget_ms, int operation_limit, const std::function<GraphStep()>& step,
                 const std::function<double()>& clock_seconds);
    const GraphSliceStatistics& statistics() const { return statistics_; }

private:
    GraphSliceStatistics statistics_;
};

std::optional<std::string_view> graphRetryReason(
    bool snapshot_ready, bool human_observed, std::string_view search_failure,
    const std::function<bool()>& same_scene);

}  // namespace planning
