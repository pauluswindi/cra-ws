#pragma once

#include "planning/rrt/rrt_connect.hh"

#include <cstdint>
#include <functional>
#include <memory>
#include <optional>

namespace planning {

// Parent indices precede children and stay stable across search slices.
class RrtTree {
public:
    using Revision = std::int64_t;
    using StateCheck = std::function<bool(const JointState&)>;
    using EdgeCheck = std::function<bool(const JointState&, const JointState&)>;
    RrtTree(const JointState& root, int capacity, bool from_start);
    int append(const JointState& point, int parent, Revision revision);
    int size() const;
    int activeCount() const;
    bool active(int node) const;
    Revision certified(int node) const;
    const JointState& point(int node) const;
    int parent(int node) const;
    JointPath rootPath(int node) const;
    void invalidateCertificates();
    int nearest(const JointState& target) const;
    std::optional<int> nearestValid(const JointState& target, const std::function<bool()>& alive,
                                    const std::function<bool(int)>& validate) const;
    bool certify(int index, Revision revision, const StateCheck& state_valid, const EdgeCheck& edge_valid,
                 const std::function<bool()>& alive, const std::function<void(int)>& on_prune,
                 const std::function<void(int)>& on_certified);
    std::pair<ExtensionStatus, std::optional<int>> extend(
        int parent, const JointState& target, double step_size_rad, bool at_capacity,
        Revision revision, const std::function<void()>& node_limit,
        const StateCheck& state_valid, const EdgeCheck& edge_valid);
    const bool from_start;
private:
    struct Node {
        JointState point;
        int parent;
        Revision revision;
        bool active;
    };
    void prune(int node);
    std::vector<Node> nodes_;
    int capacity_;
};

JointPath joinRrtBranches(const RrtTree& start, int start_node, const RrtTree& goal, int goal_node);

enum class SlicePreparation { Ready, Direct, Interrupted, StartInvalid, GoalInvalid };

class RrtSession {
public:
    RrtSession(const JointState& start, const JointState& goal, int capacity);

    RrtTree& tree(int index);
    bool matches(const JointState& start, const JointState& goal) const;
    int slices() const { return slices_; }
    void beginSlice() { ++slices_; }
    void setMaxConnectSteps(int steps) { search_.setMaxConnectSteps(steps); }
    void requestRepair();

    SlicePreparation prepare(const std::function<bool(int, int)>& branch_valid,
                             const std::function<bool()>& alive,
                             const std::function<bool()>& direct_valid);

    std::optional<std::pair<int, int>> run(int max_iterations, const std::function<bool()>& alive,
                                           const BidirectionalSearch::Grow& grow,
                                           const BidirectionalSearch::Advance& advance);

private:
    std::array<RrtTree, 2> trees_;
    int slices_ = 0;
    bool repair_pending_ = false;
    std::optional<std::pair<int, int>> connection_;
    BidirectionalSearch search_;
};

// One worker owns at most one persistent pair of trees across jobs.
class RrtSessionStore {
public:
    void clear();
    bool select(std::int64_t attempt, std::int64_t target_generation);
    std::shared_ptr<RrtSession> open(const JointState& start, const JointState& goal, int max_nodes);

private:
    std::optional<std::pair<std::int64_t, std::int64_t>> request_;
    std::shared_ptr<RrtSession> session_;
};

}  // namespace planning
