#include "planning/runtime.hh"

#include <geometry_msgs/msg/pose_array.hpp>
#include <msgs/msg/human_capsule_array.hpp>
#include <nlohmann/json.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <trajectory_msgs/msg/joint_trajectory.hpp>
#include <trajectory_msgs/msg/joint_trajectory_point.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <map>
#include <set>
#include <stdexcept>

namespace planning {
YAML::Node loadConfigYaml(const std::string& path);
namespace {
using Json = nlohmann::json;
using Trajectory = trajectory_msgs::msg::JointTrajectory;
using String = std_msgs::msg::String;
double jsonTime(double time) { return std::isfinite(time) ? time : time < 0. ? -1e300 : 1e300; }
String stringMessage(const std::string& value) {
    String message;
    message.data = value;
    return message;
}
Json eventJson(const RrtTraceEvent& event) {
    Json row{{"event", event.event}, {"iteration", event.iteration}, {"parent", event.parent}};
    if (event.tree >= 0)
        row["tree"] = event.tree == 0 ? "start" : "goal";
    if (event.node >= 0)
        row["node"] = event.node;
    if (!event.reason.empty())
        row["reason"] = event.reason;
    if (!event.check.empty())
        row["check"] = event.check;
    if (!event.sample_kind.empty())
        row["sample_kind"] = event.sample_kind;
    return row;
}
} // namespace

class PlanningNode : public rclcpp::Node {
public:
    PlanningNode() : Node("planning_node") {
        const auto graph = declare_parameter<std::string>("graph_path", "");
        const auto model = declare_parameter<std::string>("model_path", "");
        const auto config = declare_parameter<std::string>("config_path", "");
        declare_parameter<std::string>("workspace_path", "");
        declare_parameter<int>("goal_index", 100);
        declare_parameter<bool>("publish_workspace_graph_mask", true);
        auto options = loadRuntimeOptions(config, declare_parameter<std::string>("rrt_mode", ""));
        options.execute = declare_parameter<bool>("execute_path", true);
        const bool fallback_camera =
            declare_parameter<bool>("simulation_only_ignore_unknown", true);
        const auto yaml = loadConfigYaml(config);
        if (!yaml["planning"]["human_avoidance"]["simulation_only_ignore_unknown"])
            options.camera_optional = fallback_camera;
        options.feedback_timeout_s = declare_parameter<double>("feedback_timeout", 1.);
        options.obstacle_timeout_s = declare_parameter<double>("obstacle_timeout", 1.);
        options.goal_tolerance_m = declare_parameter<double>("goal_tolerance", .12);
        options.target_clearance_m = declare_parameter<double>("target_clearance", .04);
        profile_ = declare_parameter<bool>("profile_planning", true);
        const auto rrt_config =
            yaml["planning"]["rrt"] ? yaml["planning"]["rrt"] : yaml["planning"]["rrt_shadow"];
        const auto visual = rrt_config ? rrt_config["visualization"] : YAML::Node();
        live_ = visual && visual["mode"] && visual["mode"].as<std::string>() == "live";
        joints_ = loadJointNames(config);
        options_ = options;
        runtime_ = std::make_unique<PlanningRuntime>(model, graph, joints_, options);
        monitor_ = std::make_unique<HumanCapsuleMonitor>(
            options.base_frame, options.human_timeout_s, options.future_tolerance_s);
        const auto durable = rclcpp::QoS(1).reliable().transient_local();
        status_pub_ = create_publisher<String>("/planning/status", durable);
        preview_pub_ = create_publisher<Trajectory>("/planning/joint_path_preview", durable);
        motion_pub_ = create_publisher<Trajectory>("/motion/joint_path", 10);
        stop_pub_ = create_publisher<std_msgs::msg::Bool>("/motion/stop_requested", 10);
        telemetry_pub_ = create_publisher<String>("/planning/runtime", durable);
        trace_pub_ = create_publisher<String>("/planning/rrt/trace", rclcpp::QoS(1).reliable());
        rrt_pub_ = create_publisher<String>("/planning/rrt/events", 10);
        shadow_pub_ = create_publisher<String>("/planning/rrt_shadow", 10);
        joint_sub_ = create_subscription<sensor_msgs::msg::JointState>(
            "/joint_states", 10, [this](sensor_msgs::msg::JointState::ConstSharedPtr message) {
                receiveJoints(*message);
            });
        obstacle_sub_ = create_subscription<geometry_msgs::msg::PoseArray>(
            "/simulation/obstacle_poses", 10,
            [this](geometry_msgs::msg::PoseArray::ConstSharedPtr message) {
                receiveObstacles(*message);
            });
        target_sub_ = create_subscription<visualization_msgs::msg::Marker>(
            "/simulation/target_marker", 10,
            [this](visualization_msgs::msg::Marker::ConstSharedPtr message) {
                if (message->action != visualization_msgs::msg::Marker::ADD ||
                    message->header.frame_id != options_.base_frame)
                    return;
                try {
                    runtime_->updateTarget({message->pose.position.x, message->pose.position.y,
                                            message->pose.position.z});
                } catch (const std::exception& error) {
                    runtime_->rejectTargetInput();
                    setStatus("TARGET_ERROR");
                    RCLCPP_ERROR(get_logger(), "%s", error.what());
                }
            });
        motion_sub_ = create_subscription<String>(
            "/motion/execution_status", durable,
            [this](String::ConstSharedPtr message) { runtime_->updateMotion(message->data); });
        failure_sub_ = create_subscription<String>(
            "/motion/failure_reason", durable,
            [this](String::ConstSharedPtr message) { runtime_->updateFailure(message->data); });
        human_sub_ = create_subscription<msgs::msg::HumanCapsuleArray>(
            "/vision/human/geometry", rclcpp::QoS(1).reliable(),
            [this](msgs::msg::HumanCapsuleArray::ConstSharedPtr message) {
                const std::int64_t stamp =
                    static_cast<std::int64_t>(message->header.stamp.sec) * 1000000000LL +
                    message->header.stamp.nanosec;
                const bool accepted = monitor_->update(
                    message->valid, message->header.frame_id, stamp,
                    get_clock()->now().nanoseconds(),
                    [&] {
                        std::vector<HumanCapsule> capsules;
                        for (const auto& row : message->capsules)
                            capsules.push_back({row.body_id,
                                                row.segment_id,
                                                {row.start.x, row.start.y, row.start.z},
                                                {row.end.x, row.end.y, row.end.z},
                                                row.radius});
                        return capsules;
                    },
                    monotonicSeconds);
                if (!accepted)
                    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                                         "Human geometry rejected: %s",
                                         monitor_->latest().reason.c_str());
            });
        visualization_sub_ = create_subscription<std_msgs::msg::Bool>(
            "/planning/rrt/visualization_requested", durable,
            [this](std_msgs::msg::Bool::ConstSharedPtr message) {
                visual_interested_ = message->data;
            });
        cycle_timer_ = create_wall_timer(std::chrono::milliseconds(200), [this] { cycle(); });
        if (options.graph_mode == "incremental") {
            graph_timer_ = create_wall_timer(
                std::chrono::duration<double, std::milli>(options.slice_period_ms),
                [this] { runtime_->advanceGraph(); });
        }
        if (options.simulation && options.rrt_mode != "off") {
            rrt_timer_ = create_wall_timer(std::chrono::milliseconds(50), [this] { observeRrt(); });
        }
        setStatus("WAITING_FOR_FEEDBACK");
        RCLCPP_INFO(get_logger(),
                    "Planning runtime C++ initialized; planner_mode=%s astar_mode=%s rrt_mode=%s "
                    "execute_path=%s human_data_timeout=%.3fs human_safety_margin=%.3fm "
                    "simulation_only_ignore_unknown=%s",
                    options.planner_mode.c_str(), options.graph_mode.c_str(),
                    options.rrt_mode.c_str(), options.execute ? "true" : "false",
                    options.human_timeout_s, options.collision.human_margin_m,
                    options.simulation && options.camera_optional ? "true" : "false");
    }

private:
    void setStatus(const std::string& status) {
        if (status == status_)
            return;
        status_ = status;
        status_pub_->publish(stringMessage(status));
        RCLCPP_INFO(get_logger(), "Planning status: %s", status.c_str());
    }
    Trajectory trajectory(const std::optional<JointPath>& path) {
        Trajectory message;
        message.header.stamp = get_clock()->now();
        message.joint_names = joints_;
        if (path)
            for (const auto& q : *path) {
                for (double angle : q)
                    if (!std::isfinite(angle))
                        throw std::invalid_argument("Nonfinite trajectory");
                trajectory_msgs::msg::JointTrajectoryPoint point;
                point.positions.assign(q.begin(), q.end());
                message.points.push_back(point);
            }
        return message;
    }
    void receiveJoints(const sensor_msgs::msg::JointState& message) {
        if (message.name.size() != message.position.size() ||
            std::set<std::string>(message.name.begin(), message.name.end()).size() !=
                message.name.size())
            return;
        if (!message.velocity.empty() && message.velocity.size() != message.name.size())
            return;
        JointState q{}, velocity{};
        for (std::size_t j = 0; j < joints_.size(); ++j) {
            const auto found = std::find(message.name.begin(), message.name.end(), joints_[j]);
            if (found == message.name.end())
                return;
            const auto index = static_cast<std::size_t>(found - message.name.begin());
            q[j] = message.position[index];
            if (!message.velocity.empty())
                velocity[j] = message.velocity[index];
        }
        runtime_->updateJoints(q, message.velocity.empty() ? std::nullopt
                                                           : std::optional<JointState>(velocity));
    }
    void receiveObstacles(const geometry_msgs::msg::PoseArray& message) {
        const auto names = runtime_->collision().obstacleNames();
        if (message.header.frame_id != "mujoco_world" || names.size() != message.poses.size()) {
            runtime_->rejectObstacleInput();
            setStatus("OBSTACLE_ERROR");
            return;
        }
        try {
            std::vector<ObstacleUpdate> updates;
            for (std::size_t i = 0; i < names.size(); ++i) {
                const auto& p = message.poses[i];
                const bool removed = std::abs(p.position.x - 100.) <= 1e-5 &&
                                     std::abs(p.position.y - 100.) <= 1e-5 &&
                                     std::abs(p.position.z - 100.) <= 1e-5;
                updates.push_back(
                    {names[i],
                     {p.position.x, p.position.y, p.position.z},
                     {p.orientation.w, p.orientation.x, p.orientation.y, p.orientation.z},
                     removed});
            }
            runtime_->updateObstacles(updates);
        } catch (const std::exception& error) {
            runtime_->rejectObstacleInput();
            setStatus("OBSTACLE_ERROR");
            RCLCPP_ERROR(get_logger(), "%s", error.what());
        }
    }
    void cycle() {
        const double began = monotonicSeconds();
        runtime_->updateHuman(monitor_->snapshot(get_clock()->now().nanoseconds(), began));
        const auto human_key =
            runtime_->human().observation.status + "/" + runtime_->human().observation.reason;
        if (human_key != human_key_) {
            human_key_ = human_key;
            RCLCPP_INFO(get_logger(), "Human Vision: %s (%s), humans=%zu, capsules=%zu",
                        runtime_->human().observation.status.c_str(),
                        runtime_->human().observation.reason.c_str(),
                        runtime_->human().humanCount(), runtime_->human().capsules.size());
        }
        const auto decision = runtime_->step();
        setStatus(decision.status);
        if (decision.action == "STOP" || decision.action == "RELEASE") {
            std_msgs::msg::Bool stop;
            stop.data = decision.action == "STOP";
            stop_pub_->publish(stop);
        } else if (decision.action == "EXECUTE") {
            try {
                if (!decision.path || decision.path->size() < 2)
                    throw std::invalid_argument("Execution decision has no movement path");
                motion_pub_->publish(trajectory(decision.path));
                RCLCPP_INFO(get_logger(), "%s: %zu waypoints sent; source=%s",
                            decision.status.c_str(), decision.path->size(),
                            runtime_->runtimeState().path_source.value_or("").c_str());
            } catch (const std::exception& error) {
                std_msgs::msg::Bool stop;
                stop.data = true;
                stop_pub_->publish(stop);
                RCLCPP_ERROR(get_logger(), "Trajectory rejected: %s", error.what());
            }
        }
        const auto preview =
            runtime_->playbackHoldActive() ? std::optional<JointPath>{} : runtime_->path();
        if (preview != displayed_) {
            displayed_ = preview;
            preview_pub_->publish(trajectory(displayed_));
        }
        publishTelemetry(decision, began);
        if (!runtime_->lastError().empty())
            RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000, "%s",
                                  runtime_->lastError().c_str());
    }
    void publishTelemetry(const PlanningDecision& decision, double began) {
        const auto& state = runtime_->runtimeState();
        const auto& failure = runtime_->pathRejection();
        const auto& goal = runtime_->goalReport();
        const auto& clearance = runtime_->humanReport();
        Json payload{
            {"status", decision.status},
            {"action", decision.action},
            {"planner_mode", options_.planner_mode},
            {"rrt_mode", options_.rrt_mode},
            {"planner_source", state.path_source.value_or("")},
            {"target_generation", state.target_generation},
            {"revision", runtime_->collision().revision()},
            {"human_status", state.human_status},
            {"human_reason", state.human_reason},
            {"human_timeout_ms", options_.human_timeout_s * 1000.},
            {"obstacles_ready", runtime_->obstaclesReady()},
            {"rrt_human_ready", runtime_->rrtHumanReady()},
            {"rrt_result", state.rrt_last_reason},
            {"rrt_admission_reason", state.rrt_block_reason.value_or("")},
            {"path_validation", state.human_path_validation_reason},
            {"path_failure_id", failure.id},
            {"commanded_path_id", runtime_->executionId()},
            {"next_waypoint", runtime_->nextWaypoint()},
            {"progress_reason", runtime_->progressReason()},
            {"cycle_work_ms", (monotonicSeconds() - began) * 1000.},
            {"astar_mode", options_.graph_mode},
            {"goal_selection",
             {{"reason", goal.reason},
              {"source", goal.source},
              {"checked", goal.checked},
              {"rejected", goal.rejected},
              {"ik_attempts", goal.ik_attempts}}},
            {"astar_search",
             {{"algorithm", runtime_->graphAlgorithm()}, {"reason", runtime_->graphReason()}}},
            {"capsules", Json::array()}};
        payload["current_state_report"] = {{"status", clearance.status},
                                           {"reason", clearance.reason},
                                           {"robot_geom", clearance.robot_geom}};
        if (clearance.clearance_m)
            payload["current_state_report"]["clearance"] = *clearance.clearance_m;
        payload["retreat_reason"] = runtime_->retreatReason();
        if (const auto& search = runtime_->retreatSearch())
            payload["retreat_search"] = {{"reason", search->reason},
                                         {"steps", search->steps},
                                         {"endpoint_checks", search->endpoint_checks},
                                         {"transition_checks", search->transition_checks},
                                         {"screened_candidates", search->screened_candidates}};
        auto clearance_key = state.human_status + "/" + clearance.status + "/" + clearance.reason +
                             "/" + (clearance.status == "FAR" ? "" : clearance.robot_geom);
        if (decision.status == "HUMAN_RETREAT_BLOCKED")
            clearance_key += "/" + runtime_->retreatReason();
        if (clearance_key != clearance_key_) {
            clearance_key_ = clearance_key;
            const auto gap =
                clearance.clearance_m ? std::to_string(*clearance.clearance_m) : "None";
            RCLCPP_INFO(get_logger(),
                        "Human collision: detection=%s, revision=%lld, status=%s, reason=%s, "
                        "retreat_reason=%s, clearance=%s, geometry_model=OBB_CAPSULE, "
                        "robot_geom=%s, safety_margin=%.3f",
                        state.human_status.c_str(),
                        static_cast<long long>(runtime_->collision().revision()),
                        clearance.status.c_str(), clearance.reason.c_str(),
                        runtime_->retreatReason().c_str(), gap.c_str(),
                        clearance.robot_geom.c_str(), options_.collision.human_margin_m);
        }
        const auto& graph_stats = runtime_->graphStatistics();
        payload["astar_search"]["search_failure"] = runtime_->graphReason();
        payload["astar_search"]["elapsed_ms"] = runtime_->graphElapsedMs();
        payload["astar_search"]["slices"] = graph_stats.slices;
        payload["astar_search"]["operations_total"] = graph_stats.operations_total;
        payload["astar_search"]["work_ms"] = graph_stats.work_ms;
        payload["astar_search"]["max_slice_ms"] = graph_stats.max_slice_ms;
        payload["rrt_trigger"] = runtime_->rrtTrigger();
        payload["goal_selection"]["window_candidates"] = goal.window_candidates;
        payload["goal_selection"]["valid_graph"] = goal.valid_graph;
        payload["goal_selection"]["valid_ik"] = goal.valid_ik;
        payload["stages"] = Json::array();
        if (monitor_->stamp())
            payload["capture_age_start_ms"] =
                (get_clock()->now().nanoseconds() - *monitor_->stamp()) / 1e6;
        for (const auto& capsule : runtime_->human().capsules)
            payload["capsules"].push_back({capsule.start, capsule.end, capsule.radius});
        telemetry_pub_->publish(stringMessage(payload.dump()));
        const auto key =
            decision.status + "/" + decision.action + "/" + state.rrt_block_reason.value_or("");
        if (profile_ && (key != profile_key_ || monotonicSeconds() - profile_at_ >= 5. ||
                         decision.action != "NONE")) {
            profile_key_ = key;
            profile_at_ = monotonicSeconds();
            RCLCPP_INFO(get_logger(), "Planning profile: %s", payload.dump().c_str());
        }
        if (failure.id != failure_id_) {
            failure_id_ = failure.id;
            Json report{{"id", failure.id},
                        {"stage", failure.stage},
                        {"check", failure.check},
                        {"reason", failure.reason},
                        {"revision", failure.revision}};
            if (failure.waypoint)
                report["point_index"] = *failure.waypoint;
            if (failure.edge)
                report["edge_index"] = *failure.edge;
            if (failure.clearance_m)
                report["clearance"] = *failure.clearance_m;
            report["safety_margin"] = options_.collision.human_margin_m;
            report["path_source"] = state.path_source.value_or("");
            report["motion"] = state.motion_status.value_or("");
            Json detail{{"reason", failure.reason}};
            if (failure.clearance_m)
                detail["human"] = {{"clearance", *failure.clearance_m},
                                   {"safety_margin", options_.collision.human_margin_m}};
            if (failure.robot_geom && detail.contains("human"))
                detail["human"]["robot_geom"] = *failure.robot_geom;
            report["failure"] = {{"check", failure.check},
                                 {"failure", detail},
                                 {"path_points", failure.path_points}};
            if (failure.waypoint)
                report["failure"]["point_index"] = *failure.waypoint;
            if (failure.edge)
                report["failure"]["edge_index"] = *failure.edge;
            RCLCPP_INFO(get_logger(), "Path validation failure: %s", report.dump().c_str());
        }
    }
    Json traceHeader() {
        return {{"session_id", runtime_->rrtSessionId()},
                {"target_generation", runtime_->rrtGeneration()},
                {"scene_revision", runtime_->rrtRevision()},
                {"expires_at", jsonTime(runtime_->rrtExpiry())},
                {"human_data_kind", runtime_->rrtHumanKind()},
                {"projection_s", 0.},
                {"projection", "FK joint-tree projection"},
                {"trees", {{"start", Json::array()}, {"goal", Json::array()}}},
                {"events", Json::array()},
                {"rejected", Json::array()},
                {"path", Json::array()}};
    }
    void observeRrt() {
        try {
            observeRrtImpl();
        } catch (const std::exception& error) {
            RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000, "RRT visualization: %s",
                                  error.what());
        }
    }
    void observeRrtImpl() {
        runtime_->setVisualizationRequested(visual_interested_ &&
                                            trace_pub_->get_subscription_count() > 0);
        const auto event = runtime_->tickRrt();
        if (event) {
            Json report{{"event", event->event},
                        {"reason", event->reason},
                        {"disposition", event->disposition},
                        {"attempt", runtime_->rrtSessionId()},
                        {"mode", options_.rrt_mode},
                        {"observation_only", options_.rrt_mode == "shadow"}};
            if (event->reason == "WORKER_ERROR")
                report["error"] = runtime_->lastError();
            if (event->points)
                report["points"] = *event->points;
            if (event->budget_s)
                report["budget_s"] = *event->budget_s;
            if (event->retry)
                report["retry"] = *event->retry;
            if (!event->validation_reason.empty())
                report["validation_reason"] = event->validation_reason;
            rrt_pub_->publish(stringMessage(report.dump()));
            shadow_pub_->publish(stringMessage(report.dump()));
            RCLCPP_INFO(get_logger(), "RRT %s: %s", options_.rrt_mode.c_str(),
                        report.dump().c_str());
        }
        if (!options_.visualize_rrt || !visual_interested_ ||
            trace_pub_->get_subscription_count() == 0) {
            runtime_->takeVisualResult();
            return;
        }
        if (live_)
            if (const auto packet = runtime_->takeProgress()) {
                auto data = traceHeader();
                data["reason"] = "SEARCHING";
                data["live_partial"] = true;
                data["joint_space"] = true;
                data["attempt"] = runtime_->rrtSessionId();
                for (int side = 0; side < 2; ++side)
                    for (const auto& node : packet->trees[side])
                        data["trees"][side == 0 ? "start" : "goal"].push_back(
                            {{"q", node.joints},
                             {"parent", node.parent},
                             {"active", node.active},
                             {"verified", node.verified},
                             {"event_index", node.event_index}});
                for (const auto& record : packet->events) {
                    auto row = eventJson(record);
                    if (record.joints)
                        row["q"] = *record.joints;
                    if (record.parent_joints)
                        row["parent_q"] = *record.parent_joints;
                    if (record.event == "EXTEND_REJECTED") {
                        row["event_index"] = data["events"].size();
                        data["rejected"].push_back(row);
                    }
                    data["events"].push_back(row);
                }
                data["dropped_nodes"] = packet->omitted_nodes;
                data["dropped_events"] = packet->omitted_events;
                trace_pub_->publish(stringMessage(data.dump()));
            }
        if (const auto result = runtime_->takeVisualResult()) {
            if (!result->visualization_error.empty()) {
                RCLCPP_ERROR(get_logger(), "RRT projection failed: %s",
                             result->visualization_error.c_str());
                return;
            }
            auto data = traceHeader();
            data["session_id"] = runtime_->visualSession();
            data["target_generation"] = runtime_->visualGeneration();
            data["scene_revision"] = result->scene_revision;
            data["expires_at"] = jsonTime(runtime_->visualExpiry());
            data["human_data_kind"] = runtime_->visualHumanKind();
            data["reason"] = result->reason;
            data["live_partial"] = false;
            data["path"] = result->projected_path;
            for (int side = 0; side < 2; ++side)
                for (const auto& node : result->trees[side])
                    data["trees"][side == 0 ? "start" : "goal"].push_back(
                        {{"xyz", node.xyz},
                         {"parent", node.parent},
                         {"active", node.active},
                         {"verified", node.verified},
                         {"event_index", node.event_index}});
            for (const auto& projected : result->events) {
                auto row = eventJson(projected.record);
                if (projected.xyz)
                    row["xyz"] = *projected.xyz;
                if (projected.parent_xyz)
                    row["parent_xyz"] = *projected.parent_xyz;
                if (projected.record.event == "EXTEND_REJECTED") {
                    row["event_index"] = data["events"].size();
                    data["rejected"].push_back(row);
                }
                data["events"].push_back(row);
            }
            if (result->reason != "SEARCH_PAUSED")
                data["events"].push_back(
                    {{"event", result->reason == "NONE" ? "PATH_FOUND" : "SEARCH_FAILED"},
                     {"reason", result->reason}});
            data["dropped_nodes"] = result->omitted_nodes;
            data["dropped_events"] = result->omitted_events;
            trace_pub_->publish(stringMessage(data.dump()));
            if (options_.delay_motion_for_playback && result->reason == "NONE")
                runtime_->startPlaybackHold(options_.playback_duration_s,
                                            runtime_->visualGeneration());
        }
    }
    RuntimeOptions options_;
    std::vector<std::string> joints_;
    std::unique_ptr<PlanningRuntime> runtime_;
    std::unique_ptr<HumanCapsuleMonitor> monitor_;
    std::optional<JointPath> displayed_;
    bool profile_ = true, live_ = true, visual_interested_ = false;
    std::string status_, human_key_, profile_key_, clearance_key_;
    double profile_at_ = 0.;
    std::int64_t failure_id_ = 0;
    rclcpp::Publisher<String>::SharedPtr status_pub_, telemetry_pub_, trace_pub_, rrt_pub_,
        shadow_pub_;
    rclcpp::Publisher<Trajectory>::SharedPtr preview_pub_, motion_pub_;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr stop_pub_;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_sub_;
    rclcpp::Subscription<geometry_msgs::msg::PoseArray>::SharedPtr obstacle_sub_;
    rclcpp::Subscription<visualization_msgs::msg::Marker>::SharedPtr target_sub_;
    rclcpp::Subscription<String>::SharedPtr motion_sub_, failure_sub_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr visualization_sub_;
    rclcpp::Subscription<msgs::msg::HumanCapsuleArray>::SharedPtr human_sub_;
    rclcpp::TimerBase::SharedPtr cycle_timer_, graph_timer_, rrt_timer_;
};
} // namespace planning

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    try {
        rclcpp::spin(std::make_shared<planning::PlanningNode>());
    } catch (const std::exception& error) {
        RCLCPP_FATAL(rclcpp::get_logger("planning_node"), "%s", error.what());
        rclcpp::shutdown();
        return 1;
    }
    rclcpp::shutdown();
    return 0;
}
