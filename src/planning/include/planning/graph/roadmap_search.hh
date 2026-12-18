#pragma once

#include "planning/joint_state.hh"

#include <cstddef>
#include <functional>
#include <queue>
#include <tuple>
#include <unordered_set>
#include <utility>

namespace planning {

enum class GraphAlgorithm { AStar, Dijkstra };
double astarPriority(double cost_rad, const JointState& current, const JointState& goal);
double dijkstraPriority(double cost_rad);

class RoadmapSearch {
public:
    using Neighbors = std::vector<std::pair<int, double>>;
    using Configuration = std::function<JointState(int)>;
    using Neighborhood = std::function<Neighbors(int)>;
    using Check = std::function<bool(int, int)>;

    RoadmapSearch(int graph_size, GraphAlgorithm algorithm, Configuration configuration,
                  Neighborhood neighbors, std::function<bool()> scene_ready,
                  std::function<void()> check_revision, Check candidate_valid,
                  Check edge_valid, bool lazy_edges);

    // Advance one queue pop, neighbor check or collision query per timer operation.
    // Return true when the search has finished, with or without a route.
    bool advance();
    std::vector<int> path() const;
    const std::unordered_set<int>& expanded() const { return expanded_; }

private:
    // Priority breaks ties by path cost, then node index.
    using QueueEntry = std::tuple<double, double, int>;
    enum class Stage { Pop, Neighbor, Edge, Done };

    void enqueue(int node, double cost_rad, int parent);
    void expandNextNode();
    void considerNextNeighbor();
    void checkPendingEdge();
    void continueSearch();

    int start_;
    int goal_;
    GraphAlgorithm algorithm_;
    Configuration configuration_;
    Neighborhood neighbors_;
    std::function<bool()> scene_ready_;
    std::function<void()> check_revision_;
    Check candidate_valid_;
    Check edge_valid_;
    bool lazy_edges_;
    JointState goal_config_;

    Stage stage_ = Stage::Pop;
    bool found_ = false;
    int current_node_ = 0;
    double current_cost_rad_ = 0.0;
    Neighbors current_neighbors_;
    std::size_t next_neighbor_ = 0;
    int pending_node_ = 0;
    double pending_cost_rad_ = 0.0;

    std::priority_queue<QueueEntry, std::vector<QueueEntry>, std::greater<QueueEntry>> queue_;
    std::vector<int> parent_;
    std::vector<double> best_costs_rad_;
    std::unordered_set<int> expanded_;
};

}  // namespace planning
