#include "planning/rrt/rrt_fallback.hh"
#include "planning/rrt/rrt_worker.hh"

#include <pybind11/numpy.h>
#include <pybind11/stl.h>

#include <algorithm>
#include <limits>
#include <string>

namespace py = pybind11;
using namespace pybind11::literals;

namespace {

// Python job payloads are read on the ROS thread. The background worker only
// receives owned C++ values and never enters the interpreter.
class NativeRrtWorker {
public:
    NativeRrtWorker(std::string model, std::vector<std::string> joints, py::dict options,
                    planning::Rotation3 conversion)
        : model_path_(std::move(model)), joints_(std::move(joints)), options_(std::move(options)),
          conversion_(conversion) {}

    NativeRrtWorker& submit(py::dict job) {
        job_ = std::move(job);
        began_s_ = now("perf_counter");
        outcome_.reset();
        const auto scene = job_["scene"].cast<py::dict>();
        planning::CollisionSettings settings;
        settings.static_margin_m = options_.attr("get")("safety_margin", .005).cast<double>();
        settings.human_margin_m = options_.attr("get")("human_safety_margin", .1).cast<double>();
        settings.max_joint_step_rad = job_["sample_step"].cast<double>();
        settings.state_cache_capacity =
            options_.attr("get")("human_report_cache_size", 256).cast<std::size_t>();
        auto context = std::make_unique<planning::CollisionContext>(model_path_, joints_, settings,
                                                                    conversion_);
        const auto timeout = options_.attr("get")("human_data_timeout", .5).cast<double>();
        const auto optional = [&](const char* key) {
            return scene.attr("get")(key).cast<std::optional<double>>();
        };
        const double expiry =
            planning::rrtSceneExpiry(optional("human_valid_until"), optional("human_received_at"),
                                     optional("human_expires_at"), timeout);
        const auto kind = scene.attr("get")("human_data_kind", "OBSERVED").cast<std::string>();
        planning::HumanSnapshot snapshot{{kind, "", expiry}, {}};
        using Row =
            std::tuple<std::pair<std::int64_t, int>, planning::Point3, planning::Point3, double>;
        for (const auto& [id, start, end, radius] :
             scene["human_capsules"].cast<std::vector<Row>>()) {
            snapshot.capsules.push_back({id.first, id.second, start, end, radius});
        }
        context->restore(scene["obstacles"].cast<planning::ObstacleSnapshot>(), snapshot,
                         scene["human_obstacles_enabled"].cast<bool>(),
                         scene["revision"].cast<std::int64_t>());
        planning::RrtWorkerRequest request;
        request.start = job_["start"].cast<planning::JointState>();
        request.validation_only = job_["kind"].cast<std::string>() == "validate";
        if (request.validation_only) {
            request.candidate = job_["path"].cast<planning::JointPath>();
            request.max_segment_delta_rad = job_["max_segment_delta"].cast<double>();
        } else {
            request.goal = job_["goal"].cast<planning::JointState>();
            request.seed = job_["seed"].cast<std::uint64_t>();
            request.step_size_rad = job_.attr("get")("step_size", .15).cast<double>();
            request.persistent = job_.attr("get")("persistent", false).cast<bool>();
            request.repair = job_.attr("get")("repair", false).cast<bool>();
            request.attempt = job_.attr("get")("visual_attempt", 0).cast<std::int64_t>();
            request.target_generation =
                job_.attr("get")("visual_generation", 0).cast<std::int64_t>();
            request.backward_first = job_.attr("get")("backward_first", false).cast<bool>();
            request.visualize = job_.attr("get")("visualize", false).cast<bool>();
            request.use_preference = job_.attr("get")("use_preference", true).cast<bool>();
            request.selection_budget_s = job_.attr("get")("selection_budget", 2.).cast<double>();
            request.preference.preferred_clearance_m =
                job_.attr("get")("preferred_clearance", .07).cast<double>();
            request.preference.search_budget_s =
                job_.attr("get")("preference_search_budget", .8).cast<double>();
            request.preference.sample_step_rad = std::min(.01, settings.max_joint_step_rad);
            const auto visual =
                job_.attr("get")("visualization_settings", py::dict()).cast<py::dict>();
            request.live_progress =
                visual.attr("get")("mode", "playback").cast<std::string>() == "live";
            request.max_visible_nodes = visual.attr("get")("max_nodes_per_tree", 256).cast<int>();
            request.max_visible_events = visual.attr("get")("max_events", 512).cast<int>();
            request.publish_rate_hz = visual.attr("get")("publish_rate_hz", 10.).cast<double>();
            const auto bodies =
                job_.attr("get")("projection_bodies", py::make_tuple("base_link", "end_effector"))
                    .cast<std::pair<std::string, std::string>>();
            request.projection_body = bodies.second;
        }
        const double request_deadline =
            job_.attr("get")("request_deadline", std::numeric_limits<double>::infinity())
                .cast<double>();
        request.total_deadline_s =
            std::min(request_deadline, now("monotonic") + job_["total_budget"].cast<double>());
        double budget = job_["total_budget"].cast<double>();
        if (!request.validation_only)
            budget = std::min(budget, job_["search_budget"].cast<double>());
        request.deadline_s =
            std::min(job_.attr("get")("request_deadline", std::numeric_limits<double>::infinity())
                         .cast<double>(),
                     now("monotonic") + budget);
        worker_.submit(std::move(context), std::move(request));
        return *this;
    }

    bool done() {
        if (!outcome_)
            outcome_ = worker_.poll();
        return outcome_.has_value();
    }

    py::dict result() {
        if (!done())
            throw std::runtime_error("Native RRT job has not finished");
        const auto& result = *outcome_;
        const bool validation = job_["kind"].cast<std::string>() == "validate";
        py::dict report("kind"_a = job_["kind"], "reason"_a = result.reason,
                        "scene_revision"_a = result.scene_revision, "path"_a = py::none(),
                        "worker_pid"_a = py::module_::import("os").attr("getpid")(),
                        "elapsed_s"_a = now("perf_counter") - began_s_);
        if (result.preference) {
            const auto& selection = *result.preference;
            py::dict preference("reason"_a = selection.reason, "selection"_a = selection.selection,
                                "candidate_reason"_a = selection.candidate_reason,
                                "clearance_samples"_a = selection.clearance_samples,
                                "effective_preference_m"_a = selection.effective_preference_m,
                                "environment_revision"_a = result.scene_revision);
            const auto add_score = [&](const char* name,
                                       const std::optional<planning::ClearanceScore>& score) {
                if (score)
                    preference[name] = py::dict("min_clearance_m"_a = score->minimum_m,
                                                "start_clearance_m"_a = score->start_m,
                                                "goal_clearance_m"_a = score->goal_m,
                                                "length_rad"_a = score->length_rad);
            };
            add_score("baseline_score", selection.baseline_score);
            add_score("candidate_score", selection.candidate_score);
            add_score("selected_score", selection.selected_score);
            report["preference"] = std::move(preference);
        }
        if (!validation) {
            report["search"] = py::dict("reason"_a = result.reason, "slices"_a = result.slices,
                                        "active_nodes"_a = result.active_nodes);
            if (job_.attr("get")("visualize", false).cast<bool>() &&
                result.visualization_error.empty()) {
                py::dict trees;
                py::list events;
                py::list rejected;
                for (int side = 0; side < 2; ++side) {
                    py::list nodes;
                    const char* name = side == 0 ? "start" : "goal";
                    for (const auto& node : result.trees[side]) {
                        nodes.append(py::dict(
                            "xyz"_a = node.xyz, "parent"_a = node.parent, "active"_a = node.active,
                            "verified"_a = node.verified, "event_index"_a = node.event_index));
                    }
                    trees[name] = std::move(nodes);
                }
                for (const auto& projected : result.events) {
                    const auto& event = projected.record;
                    py::dict row("event"_a = event.event, "iteration"_a = event.iteration);
                    if (event.tree >= 0)
                        row["tree"] = event.tree == 0 ? "start" : "goal";
                    if (event.node >= 0)
                        row["node"] = event.node;
                    row["parent"] = event.parent;
                    if (projected.xyz)
                        row["xyz"] = py::cast(*projected.xyz);
                    if (projected.parent_xyz)
                        row["parent_xyz"] = py::cast(*projected.parent_xyz);
                    if (!event.reason.empty())
                        row["reason"] = event.reason;
                    if (!event.check.empty())
                        row["check"] = event.check;
                    if (!event.sample_kind.empty())
                        row["sample_kind"] = event.sample_kind;
                    if (event.event == "EXTEND_REJECTED") {
                        row["event_index"] = events.size();
                        rejected.append(row);
                    }
                    events.append(std::move(row));
                }
                if (result.reason != "SEARCH_PAUSED") {
                    events.append(py::dict(
                        "event"_a = (result.reason == "NONE" ? "PATH_FOUND" : "SEARCH_FAILED"),
                        "reason"_a = result.reason));
                }
                const auto scene = job_["scene"].cast<py::dict>();
                const auto timeout = options_.attr("get")("human_data_timeout", .5).cast<double>();
                const auto expiry = planning::rrtSceneExpiry(
                    scene.attr("get")("human_valid_until").cast<std::optional<double>>(),
                    scene.attr("get")("human_received_at").cast<std::optional<double>>(),
                    scene.attr("get")("human_expires_at").cast<std::optional<double>>(), timeout);
                report["visualization"] = py::dict(
                    "trees"_a = trees, "events"_a = events, "rejected"_a = rejected,
                    "path"_a = result.projected_path, "dropped_events"_a = result.omitted_events,
                    "dropped_nodes"_a = result.omitted_nodes,
                    "session_id"_a = job_.attr("get")("visual_attempt"),
                    "scene_revision"_a = result.scene_revision, "expires_at"_a = expiry,
                    "human_data_kind"_a = scene.attr("get")("human_data_kind", "OBSERVED"),
                    "reason"_a = result.reason, "search_elapsed_s"_a = report["elapsed_s"],
                    "projection_s"_a = 0., "projection"_a = "FK joint-tree projection",
                    "visual_label"_a = "RRT native search trace");
            } else if (!result.visualization_error.empty()) {
                report["visualization_error"] = result.visualization_error;
            }
        }
        if (result.reason == "NONE") {
            report["points"] = result.path.size();
            if (!validation || job_.attr("get")("return_prepared", false).cast<bool>()) {
                py::array_t<double> path(
                    {static_cast<py::ssize_t>(result.path.size()), py::ssize_t{5}});
                auto rows = path.mutable_unchecked<2>();
                for (std::size_t i = 0; i < result.path.size(); ++i) {
                    for (int joint = 0; joint < 5; ++joint)
                        rows(i, joint) = result.path[i][joint];
                }
                report[validation ? "prepared_path" : "path"] = std::move(path);
            }
        } else {
            report["failure"] =
                py::dict("reason"_a = result.reason, "point_index"_a = result.rejected_waypoint,
                         "edge_index"_a = result.rejected_edge);
        }
        return report;
    }

    void cancel() { worker_.cancel(); }

    py::object progress() {
        const auto packet = worker_.progress();
        if (!packet)
            return py::none();
        py::dict trees;
        py::list events;
        py::list rejected;
        for (int side = 0; side < 2; ++side) {
            py::list nodes;
            for (const auto& node : packet->trees[side]) {
                nodes.append(py::dict("q"_a = node.joints, "parent"_a = node.parent,
                                      "active"_a = node.active, "verified"_a = node.verified,
                                      "event_index"_a = node.event_index));
            }
            trees[side == 0 ? "start" : "goal"] = std::move(nodes);
        }
        for (const auto& event : packet->events) {
            py::dict row("event"_a = event.event, "iteration"_a = event.iteration);
            if (event.tree >= 0)
                row["tree"] = event.tree == 0 ? "start" : "goal";
            if (event.joints)
                row["q"] = py::cast(*event.joints);
            if (event.parent_joints)
                row["parent_q"] = py::cast(*event.parent_joints);
            if (!event.reason.empty())
                row["reason"] = event.reason;
            if (!event.check.empty())
                row["check"] = event.check;
            if (!event.sample_kind.empty())
                row["sample_kind"] = event.sample_kind;
            if (event.event == "EXTEND_REJECTED") {
                row["event_index"] = events.size();
                rejected.append(row);
            }
            events.append(row);
        }
        const auto scene = job_["scene"].cast<py::dict>();
        const double expiry = planning::rrtSceneExpiry(
            scene.attr("get")("human_valid_until").cast<std::optional<double>>(),
            scene.attr("get")("human_received_at").cast<std::optional<double>>(),
            scene.attr("get")("human_expires_at").cast<std::optional<double>>(),
            options_.attr("get")("human_data_timeout", .5).cast<double>());
        return py::dict(
            "trees"_a = trees, "events"_a = events, "rejected"_a = rejected, "path"_a = py::list(),
            "attempt"_a = job_["visual_attempt"], "session_id"_a = job_["visual_attempt"],
            "target_generation"_a = job_["visual_generation"],
            "scene_revision"_a = scene["revision"], "expires_at"_a = expiry,
            "human_data_kind"_a = scene.attr("get")("human_data_kind", "OBSERVED"),
            "reason"_a = "SEARCHING", "live_partial"_a = true,
            "dropped_events"_a = packet->omitted_events, "dropped_nodes"_a = packet->omitted_nodes);
    }

private:
    static double now(const char* clock) {
        return py::module_::import("time").attr(clock)().cast<double>();
    }

    std::string model_path_;
    std::vector<std::string> joints_;
    py::dict options_;
    planning::Rotation3 conversion_;
    py::dict job_;
    double began_s_ = 0.;
    planning::RrtWorker worker_;
    std::optional<planning::RrtWorkerResult> outcome_;
};

} // namespace

void bindRrtWorker(py::module_& module) {
    py::class_<NativeRrtWorker>(module, "NativeRrtWorker")
        .def(py::init<std::string, std::vector<std::string>, py::dict, planning::Rotation3>())
        .def("submit", &NativeRrtWorker::submit, py::return_value_policy::reference_internal)
        .def("done", &NativeRrtWorker::done)
        .def("result", &NativeRrtWorker::result)
        .def("progress", &NativeRrtWorker::progress)
        .def("cancel", &NativeRrtWorker::cancel);
}
