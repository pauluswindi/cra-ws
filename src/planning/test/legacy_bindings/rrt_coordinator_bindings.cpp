#include "planning/rrt/rrt_coordinator.hh"

#include <pybind11/numpy.h>
#include <pybind11/stl.h>

namespace py = pybind11;
using namespace pybind11::literals;

namespace {

py::array_t<double> pathArray(const planning::JointPath& path) {
    py::array_t<double> array({static_cast<py::ssize_t>(path.size()), py::ssize_t{5}});
    auto values = array.mutable_unchecked<2>();
    for (std::size_t i = 0; i < path.size(); ++i) {
        for (int j = 0; j < 5; ++j) values(i, j) = path[i][j];
    }
    return array;
}

planning::JointPath readPath(const py::object& value) {
    using Array = py::array_t<double, py::array::c_style | py::array::forcecast>;
    const auto array = Array::ensure(value);
    if (!array || array.ndim() != 2 || array.shape(1) != 5) return {};
    planning::JointPath path(array.shape(0));
    const auto rows = array.unchecked<2>();
    for (py::ssize_t i = 0; i < rows.shape(0); ++i) {
        for (int j = 0; j < 5; ++j) path[i][j] = rows(i, j);
    }
    return path;
}

planning::RrtAttempt readAttempt(const py::object& attempt) {
    return {attempt["sequence"].cast<std::int64_t>(), attempt["target_generation"].cast<std::int64_t>(),
        attempt["start"].cast<planning::JointState>(), attempt["goal"].cast<planning::JointState>(),
        attempt["deadline"].cast<double>()};
}

std::optional<std::string> contextIssue(
    const py::object& manager, const py::object& attempt, const planning::JointState& start
) {
    const auto request = manager.attr("rrt_fallback_attempt");
    const bool current = manager.attr("rrt_fallback_pending").cast<bool>() && !request.is_none() &&
        request["sequence"].cast<std::int64_t>() == attempt["sequence"].cast<std::int64_t>() &&
        !manager.attr("planning_required").cast<bool>();
    const bool target_matches = !manager.attr("target_base").is_none() &&
        manager.attr("target_generation").cast<std::int64_t>() == attempt["target_generation"].cast<std::int64_t>();
    return planning::rrtInFlightContextIssue(current, target_matches,
        [&] {
            const auto flag = [&](const char* name) { return manager.attr(name).cast<bool>(); };
            const auto status = manager.attr("motion_status").cast<std::optional<std::string>>().value_or("");
            return !flag("fault") && !flag("motion_active") && manager.attr("pending_action").is_none() &&
                !flag("recovery_pending") && !flag("resume_after_fault") && !flag("safe_recovery_active") &&
                !flag("safe_position_active") && !flag("human_margin_recovery_active") &&
                planning::rrtMotionIdle(status, flag("stop_owned"));
        }, [&] { return manager.attr("feedback_ready")().cast<bool>(); },
        [&] { return manager.attr("obstacle_data_ready")().cast<bool>(); },
        [&] { return planning::rrtStartMoved(manager.attr("current_q").cast<planning::JointState>(), start); },
        [&] { return manager.attr("rrt_human_ready")().cast<bool>(); });
}

py::dict captureFallbackScene(const py::object& manager) {
    const auto checker = manager.attr("planner").attr("collision_filter");
    py::dict scene("revision"_a=checker.attr("environment_revision"),
        "obstacles"_a=checker.attr("capture_obstacles")(),
        "human_obstacles_enabled"_a=checker.attr("human_obstacles_enabled"),
        "human_status"_a=checker.attr("human_status"), "human_capsules"_a=checker.attr("human_capsules"),
        "human_received_at"_a=checker.attr("human_received_at"), "human_expires_at"_a=checker.attr("human_expires_at"));
    const auto status = manager.attr("human_status").cast<std::string>();
    const auto expiry_s = planning::rrtSceneExpiry(std::nullopt,
        scene["human_received_at"].cast<std::optional<double>>(),
        scene["human_expires_at"].cast<std::optional<double>>(), checker.attr("human_data_timeout").cast<double>());
    const auto policy = planning::selectRrtScenePolicy(status,
        status == "OBSERVED" && checker.attr("human_data_ready")().cast<bool>(),
        scene["human_obstacles_enabled"].cast<bool>(), py::len(scene["human_capsules"]) > 0,
        expiry_s, manager.attr("human_empty_until").cast<std::optional<double>>(),
        py::module_::import("time").attr("monotonic")().cast<double>(),
        [&] { return manager.attr("simulation_camera_optional")().cast<bool>(); });
    scene["human_data_kind"] = policy.kind;
    scene["human_valid_until"] = policy.expires_at_s;
    scene["human_obstacles_enabled"] = policy.human_checks_enabled;
    return scene;
}

class PythonFallbackPort : public planning::RrtFallbackPort {
public:
    PythonFallbackPort(py::object coordinator, py::object manager)
        : coordinator_(std::move(coordinator)), manager_(std::move(manager)) {}

    double now() const override { return py::module_::import("time").attr("monotonic")().cast<double>(); }
    bool hasWorker() const override { return !coordinator_.attr("future").is_none(); }
    bool workerReady() override { return coordinator_.attr("future").attr("done")().cast<bool>(); }
    planning::RrtCompletedJob takeWorkerResult() override {
        result_ = coordinator_.attr("future").attr("result")().cast<py::dict>();
        coordinator_.attr("future") = py::none();
        const auto active = attempt();
        const auto job = coordinator_.attr("job");
        const auto search = result_.attr("get")("search", py::dict());
        report_ = py::dict("event"_a = "RESULT", "mode"_a = "fallback", "observation_only"_a = false,
            "attempt"_a = active.sequence, "session_id"_a = active.sequence,
            "kind"_a = result_["kind"], "reason"_a = result_["reason"],
            "worker_pid"_a = result_.attr("get")("worker_pid"),
            "slices"_a = search.attr("get")("slices"), "active_nodes"_a = search.attr("get")("active_nodes"),
            "elapsed_s"_a = result_.attr("get")("elapsed_s"),
            "capture_to_result_s"_a = now() - job["captured_at"].cast<double>());
        if (coordinator_.attr("discard_reason").is_none()) {
            const auto visual = result_.attr("pop")("visualization", py::none());
            if (!visual.is_none()) {
                auto packet = py::dict(visual);
                packet["mode"] = "fallback";
                packet["target_generation"] = active.target_generation;
                coordinator_.attr("visualization_result") = std::move(packet);
            }
        }
        feedback_ = result_;
        return {result_["kind"].cast<std::string>(), result_["reason"].cast<std::string>(),
            readPath(result_.attr("get")("path")), readPath(result_.attr("get")("prepared_path"))};
    }
    bool requestPending() const override {
        return manager_.attr("rrt_fallback_pending").cast<bool>() && !requestObject().is_none();
    }
    planning::RrtAttempt request() const override { return readAttempt(requestObject()); }
    planning::RrtAttempt attempt() const override { return readAttempt(coordinator_.attr("attempt")); }
    void retainRequest() override { coordinator_.attr("attempt") = py::dict(requestObject()); }
    std::optional<std::string> contextIssue() override {
        const auto active = coordinator_.attr("attempt");
        return ::contextIssue(manager_, active, active["start"].cast<planning::JointState>());
    }
    std::optional<planning::RrtFeedback> takeFeedback() override {
        const auto feedback = requestObject().attr("pop")("validation_feedback", py::none());
        if (feedback.is_none()) return std::nullopt;
        feedback_ = feedback.cast<py::dict>();
        return planning::RrtFeedback{feedback_["reason"].cast<std::string>(), readPath(feedback_["candidate"])};
    }
    bool takeWaitingRetry() override { return requestObject().attr("pop")("waiting_retry", false).cast<bool>(); }
    void updateRequestDeadline(double deadline_s) override { requestObject()["deadline"] = deadline_s; }
    double captureScene() override {
        scene_ = captureFallbackScene(manager_);
        return sceneExpiry(scene_);
    }
    std::int64_t capturedRevision() const override { return scene_["revision"].cast<std::int64_t>(); }
    void setCandidate(const planning::JointPath& path) override { coordinator_.attr("candidate") = pathArray(path); }
    void clearCandidate() override { coordinator_.attr("candidate") = py::none(); }
    void markManagerRetry(double not_before_s) override { manager_.attr("rrt_retry_not_before") = not_before_s; }
    void submitSearch(planning::RrtWorkWindow window, bool repair) override {
        const auto active = coordinator_.attr("attempt");
        py::dict job("kind"_a = "search", "scene"_a = scene_, "captured_at"_a = now(),
            "start"_a = active["start"].attr("copy")(), "goal"_a = active["goal"].attr("copy")(),
            "seed"_a = active["sequence"], "search_budget"_a = window.allowance_s,
            "total_budget"_a = window.allowance_s, "sample_step"_a = coordinator_.attr("sample_step"),
            "request_deadline"_a = window.deadline_s, "use_preference"_a = false,
            "visualize"_a = coordinator_.attr("visualization_requested"),
            "projection_bodies"_a = coordinator_.attr("projection_bodies"));
        if (repair) job["repair"] = true;
        coordinator_.attr("_submit")(job);
    }
    void continueSearch(planning::RrtWorkWindow window) override {
        auto job = py::dict(coordinator_.attr("job"));
        job["scene"] = scene_;
        job["captured_at"] = now();
        job["search_budget"] = window.allowance_s;
        job["total_budget"] = window.allowance_s;
        job["request_deadline"] = window.deadline_s;
        coordinator_.attr("_submit")(job);
    }
    void submitValidation(planning::RrtWorkWindow window) override {
        const auto planner = manager_.attr("planner");
        coordinator_.attr("_submit")(py::dict(
            "kind"_a = "validate", "scene"_a = scene_, "captured_at"_a = now(),
            "start"_a = manager_.attr("current_q").attr("copy")(),
            "path"_a = coordinator_.attr("candidate").attr("copy")(),
            "max_segment_delta"_a = planner.attr("max_segment_delta"),
            "sample_step"_a = coordinator_.attr("sample_step"), "total_budget"_a = window.allowance_s,
            "request_deadline"_a = window.deadline_s, "return_prepared"_a = true));
    }
    planning::RrtCertificateContext certificateContext() const override {
        const auto job = coordinator_.attr("job");
        return {sceneExpiry(job["scene"].cast<py::dict>()), job["request_deadline"].cast<double>(),
            manager_.attr("current_q").cast<planning::JointState>(), job["start"].cast<planning::JointState>(),
            job["scene"]["revision"].cast<std::int64_t>(),
            manager_.attr("planner").attr("collision_filter").attr("environment_revision").cast<std::int64_t>()};
    }
    void deliver(const planning::JointPath& prepared, const planning::RrtCertificateContext& certificate,
                  double expiry_s) override {
        const auto active = attempt();
        coordinator_.attr("delivery") = py::dict("sequence"_a = active.sequence,
            "target_generation"_a = active.target_generation, "reason"_a = "NONE",
            "scene_revision"_a = certificate.scene_revision, "expires_at"_a = expiry_s,
            "prepared_path"_a = pathArray(prepared),
            "start"_a = coordinator_.attr("job")["start"].attr("copy")());
    }
    void reject(const std::string& reason) override {
        const auto active = attempt();
        coordinator_.attr("delivery") = py::dict("sequence"_a = active.sequence,
            "target_generation"_a = active.target_generation, "reason"_a = reason);
    }
    py::dict report(const planning::RrtFallbackEvent& event) const {
        const auto active = attempt();
        auto report = event.include_worker_report ? py::dict(report_) : py::dict(
            "mode"_a = "fallback", "observation_only"_a = false, "attempt"_a = active.sequence);
        report["event"] = event.event;
        if (!event.reason.empty()) report["reason"] = event.reason;
        if (!event.disposition.empty()) report["disposition"] = event.disposition;
        if (event.points) report["points"] = *event.points;
        if (event.retry) report["retry"] = *event.retry;
        if (event.budget_s) report["budget_s"] = *event.budget_s;
        if (event.scene_revision) report["scene_revision"] = *event.scene_revision;
        if (event.event == "VALIDATION_RETRIED" || event.event == "SESSION_REPAIR_SUBMITTED") {
            report["session_id"] = active.sequence;
        }
        if (!event.validation_reason.empty()) {
            report["validation_reason"] = event.validation_reason;
            report["validation_detail"] = py::module_::import("cra_planning_native")
                .attr("validation_detail")(feedback_.attr("get")("failure"));
        }
        return report;
    }

private:
    py::object requestObject() const { return manager_.attr("rrt_fallback_attempt"); }
    double sceneExpiry(const py::dict& scene) const {
        const auto checker = manager_.attr("planner").attr("collision_filter");
        return planning::rrtSceneExpiry(scene.attr("get")("human_valid_until").cast<std::optional<double>>(),
            scene.attr("get")("human_received_at").cast<std::optional<double>>(),
            scene.attr("get")("human_expires_at").cast<std::optional<double>>(),
            checker.attr("human_data_timeout").cast<double>());
    }
    py::object coordinator_;
    py::object manager_;
    py::dict scene_;
    py::dict result_;
    py::dict feedback_;
    py::dict report_;
};

}  // namespace

void bindRrtCoordinator(py::module_& module) {
    module.def("capture_fallback_scene", &captureFallbackScene);
    module.def("rrt_fallback_context_issue", &contextIssue);
    module.def("poll_rrt_fallback", [](py::object coordinator, py::object manager) -> py::object {
        const auto settings = coordinator.attr("settings");
        const planning::RrtCoordinatorSettings options{
            coordinator.attr("fallback_budget").cast<double>(), settings["search_budget"].cast<double>(),
            coordinator.attr("worker_validation_budget").cast<double>(), settings["retry_interval"].cast<double>()};
        auto& state = coordinator.cast<planning::RrtCoordinatorState&>();
        PythonFallbackPort runtime(std::move(coordinator), std::move(manager));
        const auto event = planning::pollRrtFallback(state, runtime, options);
        return event ? py::object(runtime.report(*event)) : py::none();
    });
}
