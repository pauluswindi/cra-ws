#pragma once

#include "planning/graph/graph_search.hh"
#include "planning/graph/roadmap_collision.hh"
#include "planning/graph/roadmap_search.hh"
#include "planning/path/path_validation.hh"

#include <memory>
#include <string>

namespace planning {

// One route request with a stable graph and a revision-scoped collision cache.
class RoadmapRoute {
public:
    using StateCheck = std::function<bool(const JointState&)>;
    using EdgeCheck = std::function<bool(const JointState&, const JointState&)>;
    using Log = std::function<void(const std::string&)>;

    RoadmapRoute(const JointGraph& graph, RoadmapCollisionCache& cache,
                 const JointState& start, const JointState& goal, GraphAlgorithm algorithm,
                 double max_joint_delta_rad, int connection_count, int local_connection_count,
                 std::function<RoadmapCollisionCache::Revision()> revision,
                 std::function<bool()> human_ready, StateCheck state_check,
                 EdgeCheck edge_check, Log log);

    // At most one collision-check callback runs per advance.
    bool advance();
    const std::optional<JointPath>& path() const { return path_; }
    bool usedLocalConnections() const { return used_local_connections_; }
    int candidateCount() const { return candidate_count_; }

private:
    enum class Stage { Start, Goal, Lazy, Certify, Eager, Local, Done };
    void checkRevision() const;
    bool validState(int node, const JointState& joints);
    bool validEdge(int from, int to);
    void beginLazySearch();
    void beginSearch(Stage stage);
    void finishTraversal();
    void certifyCandidate();
    void finishFirstPass(bool found, const std::unordered_set<int>& reached);
    void storePath();
    void logConnections() const;

    const JointGraph& graph_;
    RoadmapCollisionCache& cache_;
    JointState start_;
    JointState goal_;
    GraphAlgorithm algorithm_;
    double max_joint_delta_rad_;
    int connection_count_;
    int local_connection_count_;
    std::function<RoadmapCollisionCache::Revision()> revision_;
    RoadmapCollisionCache::Revision expected_revision_;
    std::function<bool()> human_ready_;
    StateCheck state_check_;
    EdgeCheck edge_check_;
    Log log_;
    Stage stage_ = Stage::Start;
    std::optional<RoadmapQuery> query_;
    std::unique_ptr<RoadmapSearch> search_;
    std::optional<PathValidation> certificate_;
    std::vector<int> candidate_;
    std::optional<JointPath> path_;
    int candidate_count_ = 0;
    bool used_local_connections_ = false;
};

}  // namespace planning
