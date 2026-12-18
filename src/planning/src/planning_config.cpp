#include "planning/planner_modes.hh"
#include "planning/runtime.hh"

#include <yaml-cpp/yaml.h>

#include <cmath>
#include <filesystem>
#include <set>
#include <stdexcept>

namespace planning {
namespace {
void mergeYamlMaps(YAML::Node dst, const YAML::Node& src) {
    for (const auto& kv : src) {
        const auto key = kv.first.as<std::string>();
        if (key == "includes")
            continue;
        if (dst[key] && dst[key].IsMap() && kv.second.IsMap())
            mergeYamlMaps(dst[key], kv.second);
        else
            dst[key] = kv.second;
    }
}
YAML::Node section(const YAML::Node& node, const char* key) {
    const auto value = node[key];
    if (!value)
        return YAML::Node(YAML::NodeType::Map);
    if (!value.IsMap())
        throw std::invalid_argument(std::string(key) + " must be a mapping");
    return value;
}
template <class T> T get(const YAML::Node& node, const char* key, T fallback) {
    return node && node[key] ? node[key].as<T>() : fallback;
}
void positive(double value, const char* name) {
    if (!std::isfinite(value) || value <= 0.)
        throw std::invalid_argument(std::string(name) + " must be positive and finite");
}
void range(double value, double low, double high, const char* name) {
    if (!std::isfinite(value) || value < low || value > high)
        throw std::invalid_argument(std::string("Invalid ") + name);
}
} // namespace
YAML::Node loadConfigYaml(const std::string& path) {
    const auto root = YAML::LoadFile(path);
    if (!root || !root.IsMap())
        throw std::invalid_argument("Invalid YAML root mapping: " + path);
    const auto includes = root["includes"];
    if (!includes)
        return root;
    if (!includes.IsSequence())
        throw std::invalid_argument("YAML 'includes' must be a sequence");
    YAML::Node merged(YAML::NodeType::Map);
    const auto base = std::filesystem::path(path).parent_path();
    for (const auto& entry : includes) {
        const auto inc_path = base / entry.as<std::string>();
        if (!std::filesystem::is_regular_file(inc_path))
            throw std::invalid_argument("Included YAML not found: " + inc_path.string());
        const auto inc = YAML::LoadFile(inc_path.string());
        if (!inc || !inc.IsMap())
            throw std::invalid_argument("Included YAML must be a map: " + inc_path.string());
        mergeYamlMaps(merged, inc);
    }
    mergeYamlMaps(merged, root);
    return merged;
}
std::vector<std::string> loadJointNames(const std::string& path) {
    const auto joints = loadConfigYaml(path)["robot"]["joints"].as<std::vector<std::string>>();
    if (joints.size() != 5)
        throw std::invalid_argument("Expected five robot joints");
    return joints;
}
RuntimeOptions loadRuntimeOptions(const std::string& path, const std::string& override) {
    const auto root = loadConfigYaml(path), robot = root["robot"], planning = root["planning"];
    if (!planning || !robot)
        throw std::invalid_argument("Missing robot or planning YAML section");
    RuntimeOptions options;
    options.simulation = robot["mode"].as<std::string>() == "simulation";
    options.base_frame = robot["frames"]["base"].as<std::string>();
    options.tool_frame = robot["frames"]["end_effector"].as<std::string>();
    const auto rrt = planning["rrt"] ? section(planning, "rrt") : section(planning, "rrt_shadow");
    std::string mode = get(planning, "planner_mode", std::string{});
    if (!mode.empty())
        validatePlannerMode(mode);
    const auto selected = selectPlanner(
        mode.empty() ? std::nullopt : std::optional<std::string_view>(mode), override);
    options.rrt_mode =
        !selected.second.empty()
            ? std::string(selected.second)
            : get(rrt, "mode",
                  get(rrt, "enabled", false) ? std::string("shadow") : std::string("off"));
    options.planner_mode = selected.first                   ? std::string(*selected.first)
                           : options.rrt_mode == "fallback" ? "combined"
                                                            : "gng";
    if (options.rrt_mode != "off" && options.rrt_mode != "shadow" && options.rrt_mode != "fallback")
        throw std::invalid_argument("Invalid RRT mode");
    if (options.rrt_mode == "fallback" && !options.simulation)
        throw std::invalid_argument("RRT fallback is simulation-only");
    const auto human = section(planning, "human_avoidance");
    options.human_enabled = get(human, "enabled", false);
    options.camera_optional = get(human, "simulation_only_ignore_unknown", true);
    options.human_timeout_s = get(human, "data_timeout", .5);
    options.future_tolerance_s = get(human, "future_tolerance", .1);
    options.collision.static_margin_m = get(planning, "obstacle_safety_margin", .005);
    options.collision.human_margin_m = get(human, "safety_margin", .1);
    options.planning_human_margin_m =
        get(human, "planning_margin", options.collision.human_margin_m);
    options.collision.human_revision_deadband_m = get(human, "revision_deadband", 0.);
    const int cache_capacity =
        get(section(planning, "collision_checks"), "human_report_cache_size", 256);
    if (cache_capacity < 0)
        throw std::invalid_argument("Collision cache capacity must be nonnegative");
    options.collision.state_cache_capacity = static_cast<std::size_t>(cache_capacity);
    positive(options.human_timeout_s, "human timeout");
    range(options.future_tolerance_s, 0., 1e6, "human future tolerance");
    range(options.collision.human_margin_m, 0., 1e6, "human margin");
    range(options.planning_human_margin_m, options.collision.human_margin_m, 1e6,
          "planning human margin");
    range(options.collision.human_revision_deadband_m, 0., 1e6, "human revision deadband");
    range(options.collision.static_margin_m, 0., 1e6, "static margin");
    const auto astar = section(planning, "astar");
    options.graph_mode = get(astar, "mode", std::string("blocking"));
    options.graph_algorithm = get(astar, "algorithm", std::string("astar"));
    if (options.graph_mode != "blocking" && options.graph_mode != "incremental")
        throw std::invalid_argument("Invalid graph mode");
    if (options.graph_algorithm != "astar" && options.graph_algorithm != "dijkstra" &&
        options.graph_algorithm != "combined")
        throw std::invalid_argument("Invalid graph algorithm");
    if (options.graph_algorithm != "astar" && options.graph_mode != "incremental")
        throw std::invalid_argument("Dijkstra modes require incremental search");
    options.primary_budget_s = get(astar, "primary_budget_s", 10.);
    options.dijkstra_budget_s = get(astar, "dijkstra_budget_s", 10.);
    options.fallback_after_s = get(astar, "fallback_after_s", 10.);
    options.fallback_on_timeout = get(astar, "fallback_on_timeout", false);
    options.slice_budget_ms = get(astar, "slice_budget_ms", 10.);
    options.slice_period_ms = get(astar, "slice_period_ms", 10.);
    options.max_operations = get(astar, "max_operations_per_slice", 2048);
    positive(options.primary_budget_s, "primary budget");
    positive(options.dijkstra_budget_s, "Dijkstra budget");
    positive(options.fallback_after_s, "fallback delay");
    range(options.slice_budget_ms, .1, 100., "slice budget");
    range(options.slice_period_ms, 1., 100., "slice period");
    range(options.max_operations, 1, 10000, "slice operations");
    options.max_goal_candidates = get(planning["joint_graph"], "max_candidates", 4);
    options.max_joint_delta_rad = get(planning["joint_graph"], "max_joint_delta", .6);
    options.max_segment_delta_rad = root["motion"]["joint"]["max_segment_delta"].as<double>();
    options.joint_tolerance_rad = root["motion"]["joint"]["tolerance"].as<double>();
    positive(options.max_joint_delta_rad, "joint connector delta");
    positive(options.max_segment_delta_rad, "segment delta");
    positive(options.joint_tolerance_rad, "joint tolerance");
    if (options.max_goal_candidates < 1)
        throw std::invalid_argument("Invalid goal candidate count");
    const auto goals = section(planning, "goal_selection"), ik = section(goals, "ik_fallback"),
               inverse = section(section(root, "kinematics"), "inverse");
    options.goals.retain_valid_goal = get(goals, "retain_valid_goal", false);
    options.goals.clearance_candidates = get(goals, "clearance_candidates", 1);
    options.goals.preferred_clearance_m = get(goals, "preferred_clearance", .07);
    options.goals.ik_enabled = options.simulation && get(ik, "enabled", false);
    options.goals.max_seeds = get(ik, "max_seeds", 6);
    options.goals.max_iterations = get(ik, "max_iterations", 80);
    options.goals.time_budget_ms = get(ik, "time_budget_ms", 100.);
    options.goals.retry_interval_s = get(ik, "retry_interval", 1.);
    options.goals.position_tolerance_m = get(ik, "position_tolerance", .001);
    options.goals.damping = get(inverse, "damping", .01);
    options.goals.step_size = get(inverse, "step_size", .5);
    options.goals.max_joint_step_rad = get(inverse, "max_joint_step", .1);
    options.goals.body_name = options.tool_frame;
    range(options.goals.clearance_candidates, 1, 16, "clearance candidates");
    range(options.goals.preferred_clearance_m, 0., 1., "preferred clearance");
    range(options.goals.max_seeds, 1, 32, "IK seeds");
    range(options.goals.max_iterations, 1, 500, "IK iterations");
    range(options.goals.time_budget_ms, .1, 500., "IK budget");
    range(options.goals.retry_interval_s, .1, 60., "IK retry");
    range(options.goals.position_tolerance_m, .00001, .01, "IK tolerance");
    positive(options.goals.damping, "IK damping");
    positive(options.goals.step_size, "IK step");
    positive(options.goals.max_joint_step_rad, "IK joint step");
    options.rrt.fallback_budget_s = get(rrt, "fallback_budget", 1.5);
    options.rrt.search_budget_s = get(rrt, "search_budget", .5);
    options.rrt.validation_budget_s =
        options.rrt_mode == "fallback"
            ? get(rrt, "worker_validation_budget", get(rrt, "validation_budget", .5))
            : get(rrt, "validation_budget", .5);
    options.rrt.retry_interval_s = get(rrt, "retry_interval", 3.);
    options.manager_validation_budget_s = get(rrt, "manager_validation_budget", .5);
    options.shadow_selection_budget_s = get(rrt, "selection_budget", 2.);
    options.preference_search_budget_s = get(rrt, "preference_search_budget", .8);
    options.preferred_clearance_m = get(rrt, "preferred_clearance", .07);
    options.worker.step_size_rad = get(rrt, "step_size", .15);
    options.worker.backward_first = get(rrt, "backward_first", false);
    options.worker.direct_connection = get(rrt, "direct_connection", true);
    const auto variant = get(rrt, "variant", std::string("ext_con"));
    if (variant == "ext_con") {
        options.worker.max_extend_steps = 1;
        options.worker.max_connect_steps = 0;
    } else if (variant == "ext_ext") {
        options.worker.max_extend_steps = 1;
        options.worker.max_connect_steps = 1;
    } else if (variant == "con_con") {
        options.worker.max_extend_steps = 0;
        options.worker.max_connect_steps = 0;
    } else {
        throw std::invalid_argument("Invalid RRT variant: use ext_ext, ext_con, or con_con");
    }
    options.visualize_rrt = get(rrt, "visualization_enabled", true);
    const auto visual = section(rrt, "visualization");
    const auto visual_mode = get(visual, "mode", std::string("playback"));
    options.worker.live_progress = visual_mode == "live";
    if (visual_mode != "live" && visual_mode != "playback")
        throw std::invalid_argument("Invalid RRT visualization mode");
    const auto playback = get(visual, "playback_duration_s", 2.);
    const auto history = get(visual, "history_duration_s", 3.);
    positive(playback, "RRT playback duration");
    range(playback, 0., 30., "RRT playback duration");
    positive(history, "RRT history duration");
    range(history, 0., 60., "RRT history duration");
    get(visual, "show_rejected", false);
    options.playback_duration_s = playback;
    options.delay_motion_for_playback =
        options.simulation && !options.worker.live_progress &&
        get(visual, "delay_motion_for_playback", false);
    const std::set<std::string> visual_keys{"mode",
                                            "publish_rate_hz",
                                            "playback_duration_s",
                                            "delay_motion_for_playback",
                                            "show_rejected",
                                            "max_nodes_per_tree",
                                            "max_events",
                                            "history_duration_s"};
    for (const auto& item : visual)
        if (!visual_keys.count(item.first.as<std::string>()))
            throw std::invalid_argument("Unknown RRT visualization key");
    options.worker.max_visible_nodes = get(visual, "max_nodes_per_tree", 256);
    options.worker.max_visible_events = get(visual, "max_events", 512);
    options.worker.publish_rate_hz = get(visual, "publish_rate_hz", 10.);
    for (double budget : {options.rrt.fallback_budget_s, options.rrt.search_budget_s,
                          options.rrt.validation_budget_s, options.rrt.retry_interval_s,
                          options.manager_validation_budget_s, options.shadow_selection_budget_s,
                          options.preference_search_budget_s, options.worker.step_size_rad})
        positive(budget, "RRT budget or step");
    if (options.rrt_mode != "off" &&
        options.preferred_clearance_m < options.collision.human_margin_m)
        throw std::invalid_argument("Preference cannot reduce human margin");
    range(options.worker.max_visible_nodes, 2, 1024, "visible nodes");
    range(options.worker.max_visible_events, 2, 4096, "visible events");
    range(options.worker.publish_rate_hz, .001, 20., "visual publish rate");
    const auto progress = section(planning, "execution_progress");
    options.segment_progress = get(progress, "enabled", true);
    options.progress_corridor_rad = get(progress, "corridor_tolerance", .04);
    options.progress_confirmations = get(progress, "confirmation_samples", 2);
    options.progress_handoff = get(progress, "handoff_fraction", .9);
    options.max_feedback_step_rad = get(progress, "max_feedback_step", .05);
    OrderedSegmentProgress({JointState{}, JointState{}}, options.progress_corridor_rad,
                           options.progress_confirmations, options.progress_handoff,
                           options.max_feedback_step_rad, 1);
    return options;
}
} // namespace planning
