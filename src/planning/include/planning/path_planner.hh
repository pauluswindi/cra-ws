#pragma once

#include "planning/collision/collision_context.hh"
#include "planning/graph/roadmap_route.hh"

#include <memory>

namespace planning {

struct PathPlannerSettings {
    GraphAlgorithm algorithm = GraphAlgorithm::AStar;
    double max_joint_delta_rad = .6;
    int connection_count = 32;
    int local_connection_count = 12;
    int max_intermediate_attempts = 8;
};

// A complete graph route request owns its collision snapshot. Goal selection
// and Motion dispatch remain separate responsibilities of the runtime manager.
class PathPlanner {
public:
    PathPlanner(std::shared_ptr<const JointGraph> graph,
                std::shared_ptr<RoadmapCollisionCache> cache,
                std::unique_ptr<CollisionContext> scene,
                JointState start, JointState goal, PathPlannerSettings settings,
                RoadmapRoute::Log log = {});
    bool advance();
    bool done() const;
    const std::string& reason() const { return reason_; }
    const std::optional<JointPath>& path() const { return path_; }
    bool usedLocalConnections() const { return used_local_connections_; }
    int candidateCount() const { return candidate_count_; }
    int intermediateAttempts() const { return intermediate_attempts_; }
    std::int64_t revision() const { return revision_; }

private:
    enum class Stage { Start, Goal, Route, Intermediate, Connector, Certify, Done };
    bool sceneReady();
    bool stateValid(const JointState& point);
    bool edgeValid(const JointState& start, const JointState& goal);
    void beginRoute(const JointState& start);
    void beginAlternatives();
    void beginCertification(JointPath candidate);
    void finish(const std::string& reason);

    // Declaration order keeps references inside route_ alive through destruction.
    std::shared_ptr<const JointGraph> graph_;
    std::shared_ptr<RoadmapCollisionCache> cache_;
    std::unique_ptr<CollisionContext> scene_;
    JointState start_;
    JointState goal_;
    PathPlannerSettings settings_;
    RoadmapRoute::Log log_;
    std::int64_t revision_;
    Stage stage_ = Stage::Start;
    std::string reason_ = "SEARCHING";
    std::unique_ptr<RoadmapRoute> route_;
    std::optional<PathValidation> certificate_;
    JointPath candidate_;
    std::optional<JointPath> path_;
    std::vector<int> intermediates_;
    std::size_t next_intermediate_ = 0;
    int intermediate_ = -1;
    int intermediate_attempts_ = 0;
    int candidate_count_ = 0;
    bool alternative_ = false;
    bool used_local_connections_ = false;
};

}  // namespace planning
