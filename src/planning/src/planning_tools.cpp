#include "planning/runtime.hh"

#include <algorithm>
#include <filesystem>
#include <iostream>
#include <limits>
#include <map>
#include <set>
#include <stdexcept>

namespace planning {
namespace {
void filterReport(const RoadmapData& data, CollisionContext& scene) {
    std::vector<bool> valid;
    std::size_t nodes = 0, edges = 0;
    for (const auto& q : data.joints) {
        const bool clear = scene.state(q).issue == StateIssue::None;
        valid.push_back(clear);
        nodes += clear;
    }
    for (const auto& edge : data.edges)
        if (valid.at(edge[0]) && valid.at(edge[1]) &&
            scene.edge(data.joints[edge[0]], data.joints[edge[1]]).status ==
                EdgeCheck::Status::Clear)
            ++edges;
    std::cout << "Valid nodes: " << nodes << '/' << data.joints.size() << "\nValid edges: " << edges
              << '/' << data.edges.size() << '\n';
}
bool validPath(const JointPath& path, CollisionContext& scene) {
    if (path.empty())
        return false;
    PathValidation validation(path.size());
    return validation.run(
        [&] { return scene.ready(); },
        [&](int i) { return scene.state(path[i]).issue == StateIssue::None; },
        [&](int i) { return scene.edge(path[i], path[i + 1]).status == EdgeCheck::Status::Clear; },
        [&] { return scene.ready(); });
}
} // namespace
int runTool(int argc, char** argv) {
    std::map<std::string, std::string> args;
    std::set<std::string> flags;
    for (int i = 1; i < argc; ++i) {
        const std::string key = argv[i];
        if (key == "--help" || key == "-h") {
            std::cout << "--graph FILE --model XML --config YAML [--graph-only] [--start-index N] "
                         "[--goal-index N] [--current-waypoint N] [--obstacle NAME] [--robot-geom "
                         "NAME] [--show-filter-stats]\n";
            return 0;
        }
        if (key == "--graph-only" || key == "--show-filter-stats") {
            flags.insert(key);
            continue;
        }
        const std::set<std::string> options{"--graph",       "--model",      "--config",
                                            "--start-index", "--goal-index", "--current-waypoint",
                                            "--obstacle",    "--robot-geom"};
        if (!options.count(key))
            throw std::invalid_argument("Unknown option: " + key);
        if (i + 1 >= argc)
            throw std::invalid_argument("Missing option value: " + key);
        args[key] = argv[++i];
    }
    for (const auto* key : {"--graph", "--model", "--config"})
        if (!args.count(key))
            throw std::invalid_argument(std::string("Missing ") + key);
    const auto options = loadRuntimeOptions(args.at("--config"));
    const auto data = loadRoadmap(args.at("--graph"), false);
    CollisionContext scene(args.at("--model"), loadJointNames(args.at("--config")),
                           options.collision, {{{1., 0., 0.}, {0., 0., -1.}, {0., 1., 0.}}});
    scene.observeHuman(
        {{"EMPTY", "OFFLINE_STATIC_SCENE", std::numeric_limits<double>::infinity()}, {}}, false);
    if (std::filesystem::path(argv[0]).filename() == "collision_filter") {
        filterReport(data, scene);
        return 0;
    }
    const int from = args.count("--start-index") ? std::stoi(args.at("--start-index")) : 0;
    const int to = args.count("--goal-index") ? std::stoi(args.at("--goal-index")) : 100;
    if (from < 0 || to < 0 || static_cast<std::size_t>(from) >= data.joints.size() ||
        static_cast<std::size_t>(to) >= data.joints.size())
        throw std::invalid_argument("Invalid graph index");
    const auto graph = std::make_shared<JointGraph>(data.joints, data.edges, data.costs_rad);
    PathPlannerSettings settings;
    settings.max_joint_delta_rad = options.max_joint_delta_rad;
    const auto search = [&](const JointState& start) {
        PathPlanner planner(graph, std::make_shared<RoadmapCollisionCache>(), scene.clone(), start,
                            data.joints[to], settings);
        while (!planner.advance()) {
        }
        return planner.path();
    };
    if (flags.count("--show-filter-stats"))
        filterReport(data, scene);
    const auto initial = search(data.joints[from]);
    if (!initial) {
        std::cout << "No collision-free path found\n";
        return 0;
    }
    std::cout << "Path found | " << initial->size() << " waypoints, " << jointPathLength(*initial)
              << " rad\n";
    if (flags.count("--graph-only"))
        return 0;
    const int cursor =
        args.count("--current-waypoint") ? std::stoi(args.at("--current-waypoint")) : 0;
    if (cursor < 0 || static_cast<std::size_t>(cursor) >= initial->size())
        throw std::invalid_argument("Invalid current waypoint");
    const auto blocked = std::min(
        initial->size() - 1, std::max(static_cast<std::size_t>(cursor + 1), initial->size() / 2));
    const auto position = scene.geometryWorldPosition(
        (*initial)[blocked], args.count("--robot-geom") ? args.at("--robot-geom") : "link3_visual");
    scene.setObstacle(args.count("--obstacle") ? args.at("--obstacle") : "obstacle_1", position,
                      {1., 0., 0., 0.}, Point3{.2, .05, .09});
    if (flags.count("--show-filter-stats"))
        filterReport(data, scene);
    JointPath remaining(initial->begin() + cursor, initial->end());
    if (scene.state(remaining.front()).issue != StateIssue::None) {
        std::cout << "CURRENT_STATE_UNSAFE\nNo executable path available\n";
        return 0;
    }
    const auto path = validPath(remaining, scene) ? std::optional<JointPath>(remaining)
                                                  : search(remaining.front());
    std::cout << (path ? "Path validation: " +
                             std::string(validPath(*path, scene) ? "PASSED" : "FAILED")
                       : "No executable path available")
              << "\nNo motion command was sent\n";
    return 0;
}
} // namespace planning
int main(int argc, char** argv) {
    try {
        return planning::runTool(argc, argv);
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 2;
    }
}
