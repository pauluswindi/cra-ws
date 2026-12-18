#pragma once

#include "planning/joint_state.hh"

#include <filesystem>

namespace planning {

struct RoadmapData {
    JointPath joints;
    std::vector<std::array<double, 3>> tool_positions_m;
    std::vector<std::array<int, 2>> edges;
    std::vector<double> costs_rad;
};

// Read the numeric joint roadmap entries written by the offline GNG tool.
RoadmapData loadRoadmap(const std::filesystem::path& path, bool require_tool_positions = true);

}  // namespace planning
