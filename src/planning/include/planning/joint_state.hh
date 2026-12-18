#pragma once

#include <array>
#include <vector>

namespace planning {

// Joint angles are stored in robot configuration order, in radians.
using JointState = std::array<double, 5>;
using JointPath = std::vector<JointState>;

}  // namespace planning
