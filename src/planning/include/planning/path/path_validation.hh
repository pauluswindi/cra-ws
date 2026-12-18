#pragma once

#include "planning/joint_state.hh"

#include <functional>
#include <optional>

namespace planning {

// The caller certifies every returned waypoint and edge against its current scene.
JointPath interpolateExecutionPath(const JointPath& path, double max_segment_delta);

double jointPathLength(const JointPath& path);

// Each call performs at most one state or edge check for a cooperative planner.
class PathValidation {
public:
    explicit PathValidation(int waypoint_count);
    std::optional<bool> advance(const std::function<bool()>& scene_ready,
                                const std::function<bool(int index)>& waypoint_valid,
                                const std::function<bool(int index)>& edge_valid,
                                const std::function<bool()>& final_scene_ready);
    bool run(const std::function<bool()>& scene_ready, const std::function<bool(int)>& waypoint_valid,
             const std::function<bool(int)>& edge_valid, const std::function<bool()>& final_scene_ready);
private:
    int waypoint_count_;
    int waypoint_ = 0;
    int edge_ = 0;
    std::optional<bool> result_;
};
}
