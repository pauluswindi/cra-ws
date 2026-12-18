#include "planning/graph/roadmap_search.hh"

#include <cmath>
#include <cstddef>

namespace planning {

double astarPriority(double cost_rad, const JointState& current, const JointState& goal) {
    // Straight-line joint distance estimates the remaining path cost.
    double squared_distance = 0.0;
    for (std::size_t joint = 0; joint < current.size(); ++joint) {
        const double delta_rad = goal[joint] - current[joint];
        squared_distance += delta_rad * delta_rad;
    }
    return cost_rad + std::sqrt(squared_distance);
}

}  // namespace planning
