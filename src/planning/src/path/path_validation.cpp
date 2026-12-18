#include "planning/path/path_validation.hh"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace planning {
JointPath interpolateExecutionPath(const JointPath& path, double max_segment_delta) {
    if (path.size() < 2 || !std::isfinite(max_segment_delta) || max_segment_delta <= 0.0) {
        throw std::invalid_argument("Invalid execution path");
    }
    for (const auto& joints : path) {
        for (double q : joints) {
            if (!std::isfinite(q)) throw std::invalid_argument("Invalid execution path");
        }
    }
    JointPath result{path.front()};
    for (std::size_t i = 1; i < path.size(); ++i) {
        const auto start = result.back();
        JointState delta{};
        double max_delta = 0.0;
        for (std::size_t j = 0; j < start.size(); ++j) {
            delta[j] = path[i][j] - start[j];
            max_delta = std::max(max_delta, std::abs(delta[j]));
        }
        if (max_delta <= 1e-9) continue;
        const double required = std::ceil(max_delta / max_segment_delta);
        if (required > 10000 - result.size()) {
            throw std::invalid_argument("Execution path exceeds waypoint limit");
        }
        const int steps = std::max(1, static_cast<int>(required));
        for (int step = 1; step <= steps; ++step) {
            JointState point{};
            const double fraction = static_cast<double>(step) / steps;
            for (std::size_t j = 0; j < point.size(); ++j) {
                point[j] = start[j] + delta[j] * fraction;
            }
            result.push_back(point);
        }
    }
    if (result.size() < 2) throw std::invalid_argument("Execution path has no movement");
    return result;
}

double jointPathLength(const JointPath& path) {
    double length_rad = 0.0;
    for (std::size_t index = 1; index < path.size(); ++index) {
        double squared_distance = 0.0;
        for (std::size_t joint = 0; joint < path[index].size(); ++joint) {
            const double delta_rad = path[index][joint] - path[index - 1][joint];
            squared_distance += delta_rad * delta_rad;
        }
        length_rad += std::sqrt(squared_distance);
    }
    return length_rad;
}

PathValidation::PathValidation(int waypoint_count) : waypoint_count_(waypoint_count) {
    if (waypoint_count < 1) throw std::invalid_argument("Execution path is empty");
}

bool PathValidation::run(const std::function<bool()>& scene_ready,
                         const std::function<bool(int)>& waypoint_valid,
                         const std::function<bool(int)>& edge_valid,
                         const std::function<bool()>& final_scene_ready) {
    while (!result_) advance(scene_ready, waypoint_valid, edge_valid, final_scene_ready);
    return *result_;
}

std::optional<bool> PathValidation::advance(
        const std::function<bool()>& scene_ready, const std::function<bool(int)>& waypoint_valid,
        const std::function<bool(int)>& edge_valid, const std::function<bool()>& final_scene_ready) {
    if (result_) return result_;
    if (!scene_ready()) return result_ = false;
    if (waypoint_ < waypoint_count_) {
        if (!waypoint_valid(waypoint_++)) return result_ = false;
    } else {
        if (!edge_valid(edge_++)) return result_ = false;
    }
    if (waypoint_ == waypoint_count_ && edge_ == waypoint_count_ - 1) result_ = final_scene_ready();
    return result_;
}
}
