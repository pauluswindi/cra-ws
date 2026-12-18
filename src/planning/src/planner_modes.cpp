#include "planning/planner_modes.hh"

#include <stdexcept>

namespace planning {
std::string_view validatePlannerMode(std::string_view mode) {
    if (mode == "gng") return "gng";
    if (mode == "rrt") return "rrt";
    if (mode == "combined") return "combined";
    throw std::invalid_argument("planning.planner_mode must be gng, rrt or combined");
}

std::pair<std::optional<std::string_view>, std::string_view> selectPlanner(
    std::optional<std::string_view> mode, std::string_view rrt_override
) {
    if (!rrt_override.empty()) {
        if (rrt_override == "fallback") {
            return {mode == "rrt" ? "rrt" : "combined", "fallback"};
        }
        if (rrt_override == "off") return {"gng", "off"};
        if (rrt_override == "shadow") return {"gng", "shadow"};
        throw std::invalid_argument("Invalid diagnostic rrt_mode override");
    }
    if (!mode) return {std::nullopt, ""};
    return {mode, mode == "gng" ? "off" : "fallback"};
}

bool canSwitchToDijkstra(std::optional<std::string_view> planner_mode,
                         std::optional<std::string_view> graph_algorithm,
                         bool using_dijkstra) {
    return planner_mode != "rrt" && graph_algorithm == "combined" && !using_dijkstra;
}

std::optional<GraphTimeoutFallback> graphTimeoutFallback(
    std::optional<std::string_view> graph_algorithm, bool using_dijkstra,
    bool dijkstra_available, bool rrt_available, bool fallback_on_timeout,
    const std::function<double(std::string_view)>& budget
) {
    if (dijkstra_available) {
        return GraphTimeoutFallback{"dijkstra", "ASTAR_BUDGET_EXHAUSTED", budget("primary_budget_s")};
    }
    if (!rrt_available || !fallback_on_timeout) return std::nullopt;
    if (graph_algorithm == "astar") {
        return GraphTimeoutFallback{"rrt", "ASTAR_BUDGET_EXHAUSTED", budget("fallback_after_s"), true};
    }
    if (using_dijkstra) {
        return GraphTimeoutFallback{"rrt", "DIJKSTRA_BUDGET_EXHAUSTED", budget("dijkstra_budget_s")};
    }
    return std::nullopt;
}
}
