#pragma once

#include "planning/collision/collision_context.hh"
#include "planning/rrt/rrt_session.hh"
#include "planning/rrt/rrt_trace.hh"
#include "planning/rrt/clearance_preference.hh"

#include <atomic>
#include <future>
#include <random>
#include <mutex>
#include <limits>

namespace planning {

struct RrtWorkerRequest {
    JointState start;
    JointState goal;
    std::uint64_t seed = 0;
    double deadline_s = 0.0;
    double step_size_rad = .15;
    int max_iterations = 1000;
    int max_nodes = 3000;
    bool validation_only = false;
    JointPath candidate;
    double max_segment_delta_rad = .1;
    bool persistent = false;
    bool repair = false;
    std::int64_t attempt = 0;
    std::int64_t target_generation = 0;
    bool backward_first = false;
    bool direct_connection = true;
    int max_extend_steps = 1;   // 1 = standard EXTEND; 0 = greedy CONNECT on active tree (RRT-ConCon)
    int max_connect_steps = 0;  // 0 = unlimited greedy CONNECT; >= 1 caps CONNECT steps per iteration
    bool visualize = false;
    bool live_progress = true;
    int max_visible_nodes = 256;
    int max_visible_events = 512;
    double publish_rate_hz = 10.;
    std::string projection_body = "end_effector";
    bool use_preference = false;
    double selection_budget_s = 2.;
    double total_deadline_s = 0.;
    ClearancePreferenceSettings preference;
};

struct RrtVisibleNode {
    Point3 xyz;
    int parent;
    bool active;
    bool verified;
    std::size_t event_index;
};

struct RrtProjectedEvent {
    RrtTraceEvent record;
    std::optional<Point3> xyz;
    std::optional<Point3> parent_xyz;
};

struct RrtProgressNode {
    JointState joints;
    int parent;
    bool active;
    bool verified;
    std::size_t event_index;
};

struct RrtWorkerProgress {
    std::array<std::vector<RrtProgressNode>, 2> trees;
    std::vector<RrtTraceEvent> events;
    int omitted_nodes = 0;
    int omitted_events = 0;
};

struct RrtWorkerResult {
    JointPath path;
    std::string reason;
    std::int64_t scene_revision;
    std::optional<std::size_t> rejected_waypoint;
    std::optional<std::size_t> rejected_edge;
    int slices = 0;
    int active_nodes = 0;
    std::array<std::vector<RrtVisibleNode>, 2> trees;
    std::vector<Point3> projected_path;
    int omitted_nodes = 0;
    std::string visualization_error;
    std::vector<RrtProjectedEvent> events;
    int omitted_events = 0;
    std::optional<ClearanceSelection> preference;
};

// One native thread owns the snapshot until its search has stopped.
class RrtWorker {
public:
    ~RrtWorker();
    void submit(std::unique_ptr<CollisionContext> scene, RrtWorkerRequest request);
    void cancel();
    bool running() const;
    std::optional<RrtWorkerResult> poll();
    std::optional<RrtWorkerProgress> progress();

private:
    RrtWorkerResult search(CollisionContext& scene, const RrtWorkerRequest& request,
                           const std::function<bool()>& stop_requested = {});
    void improveClearance(CollisionContext& scene, const RrtWorkerRequest& request,
                          RrtWorkerResult& result);
    void projectResult(CollisionContext& scene, const RrtWorkerRequest& request, RrtWorkerResult& result);
    std::atomic<bool> cancelled_{false};
    std::future<RrtWorkerResult> result_;
    RrtSessionStore sessions_;
    std::shared_ptr<RrtSession> session_;
    std::mt19937_64 random_;
    int node_count_ = 0;
    RrtTrace trace_;
    void publishProgress(const RrtWorkerRequest& request, std::int64_t revision);
    std::mutex progress_mutex_;
    std::optional<RrtWorkerProgress> progress_;
    double last_progress_s_ = -std::numeric_limits<double>::infinity();
};

}  // namespace planning
