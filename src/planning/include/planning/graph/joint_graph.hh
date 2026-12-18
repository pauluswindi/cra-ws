#pragma once

#include "planning/joint_state.hh"

#include <utility>

namespace planning {

class JointGraph {
public:
    // Each entry is a node index and its joint-space distance in radians.
    using Neighbors = std::vector<std::pair<int, double>>;

    JointGraph(JointPath joints, const std::vector<std::array<int, 2>>& edges,
               const std::vector<double>& costs_rad);
    int size() const { return static_cast<int>(joints_.size()); }
    const JointState& configuration(int node) const { return joints_.at(node); }
    const Neighbors& neighbors(int node) const;
    Neighbors nearby(const JointState& target, double max_joint_delta_rad, int count) const;
    Neighbors localNeighbors(int node, const std::vector<bool>& frontier,
                             double max_joint_delta_rad, int count) const;

private:
    Neighbors nearest(const JointState& target, double max_joint_delta_rad, int count,
                      const std::vector<bool>& excluded) const;

    JointPath joints_;
    std::vector<Neighbors> adjacency_;
};

}  // namespace planning
