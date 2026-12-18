#pragma once

#include <functional>
#include <optional>
#include <string_view>
#include <utility>

namespace planning {
std::string_view validatePlannerMode(std::string_view mode);

std::pair<std::optional<std::string_view>, std::string_view> selectPlanner(
    std::optional<std::string_view> mode, std::string_view rrt_override);

bool canSwitchToDijkstra(std::optional<std::string_view> planner_mode,
                         std::optional<std::string_view> graph_algorithm,
                         bool using_dijkstra);

struct GraphTimeoutFallback {
    std::string_view planner;
    std::string_view reason;
    double budget_s;
    bool accept_late_result = false;
};

std::optional<GraphTimeoutFallback> graphTimeoutFallback(
    std::optional<std::string_view> graph_algorithm, bool using_dijkstra,
    bool dijkstra_available, bool rrt_available, bool fallback_on_timeout,
    const std::function<double(std::string_view)>& budget);
}
