#include "planning/graph/roadmap_search.hh"

#include <algorithm>
#include <limits>

namespace planning {
namespace {

constexpr double kCostToleranceRad = 1e-10;
constexpr int kNoParent = -1;

}  // namespace

RoadmapSearch::RoadmapSearch(int graph_size, GraphAlgorithm algorithm, Configuration configuration,
                             Neighborhood neighbors, std::function<bool()> scene_ready,
                             std::function<void()> check_revision, Check candidate_valid,
                             Check edge_valid, bool lazy_edges)
    : start_(graph_size),
      goal_(graph_size + 1),
      algorithm_(algorithm),
      configuration_(std::move(configuration)),
      neighbors_(std::move(neighbors)),
      scene_ready_(std::move(scene_ready)),
      check_revision_(std::move(check_revision)),
      candidate_valid_(std::move(candidate_valid)),
      edge_valid_(std::move(edge_valid)),
      lazy_edges_(lazy_edges),
      goal_config_(configuration_(goal_)),
      parent_(graph_size + 2, kNoParent),
      best_costs_rad_(graph_size + 2, std::numeric_limits<double>::infinity()) {
    enqueue(start_, 0.0, kNoParent);
}

bool RoadmapSearch::advance() {
    switch (stage_) {
    case Stage::Pop:
        expandNextNode();
        break;
    case Stage::Neighbor:
        considerNextNeighbor();
        break;
    case Stage::Edge:
        checkPendingEdge();
        break;
    case Stage::Done:
        break;
    }
    return stage_ == Stage::Done;
}

std::vector<int> RoadmapSearch::path() const {
    if (!found_) {
        return {};
    }

    std::vector<int> route;
    for (int node = goal_; node != kNoParent; node = parent_.at(node)) {
        route.push_back(node);
    }
    std::reverse(route.begin(), route.end());
    return route;
}

void RoadmapSearch::expandNextNode() {
    check_revision_();
    if (!scene_ready_()) {
        stage_ = Stage::Done;
        return;
    }

    const auto [priority, cost_rad, node] = queue_.top();
    queue_.pop();
    if (cost_rad > best_costs_rad_.at(node) + kCostToleranceRad ||
        !expanded_.insert(node).second) {
        continueSearch();
        return;
    }
    if (node == goal_) {
        found_ = true;
        stage_ = Stage::Done;
        return;
    }

    current_node_ = node;
    current_cost_rad_ = cost_rad;
    current_neighbors_ = neighbors_(node);
    next_neighbor_ = 0;
    continueSearch();
}

void RoadmapSearch::considerNextNeighbor() {
    check_revision_();
    const auto [node, edge_cost_rad] = current_neighbors_.at(next_neighbor_++);
    const double proposed_cost_rad = current_cost_rad_ + edge_cost_rad;
    if (expanded_.count(node) == 0 &&
        proposed_cost_rad + kCostToleranceRad < best_costs_rad_.at(node) &&
        candidate_valid_(current_node_, node)) {
        if (!lazy_edges_) {
            // Keep the edge query separate so the caller can yield before collision checking.
            pending_node_ = node;
            pending_cost_rad_ = proposed_cost_rad;
            stage_ = Stage::Edge;
            return;
        }
        enqueue(node, proposed_cost_rad, current_node_);
    }
    continueSearch();
}

void RoadmapSearch::checkPendingEdge() {
    if (edge_valid_(current_node_, pending_node_)) {
        enqueue(pending_node_, pending_cost_rad_, current_node_);
    }
    continueSearch();
}

void RoadmapSearch::continueSearch() {
    if (next_neighbor_ < current_neighbors_.size()) {
        stage_ = Stage::Neighbor;
    } else {
        stage_ = queue_.empty() ? Stage::Done : Stage::Pop;
    }
}

void RoadmapSearch::enqueue(int node, double cost_rad, int parent) {
    const double priority = algorithm_ == GraphAlgorithm::AStar
        ? astarPriority(cost_rad, configuration_(node), goal_config_)
        : dijkstraPriority(cost_rad);
    queue_.emplace(priority, cost_rad, node);
    best_costs_rad_.at(node) = cost_rad;
    parent_.at(node) = parent;
}

}  // namespace planning
