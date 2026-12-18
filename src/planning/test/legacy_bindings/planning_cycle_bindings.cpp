#include "planning/planning_cycle.hh"

#include <pybind11/numpy.h>
#include <pybind11/stl.h>

namespace py = pybind11;
using namespace pybind11::literals;

namespace {

py::array_t<double> pathArray(const planning::JointPath& path) {
    py::array_t<double> array({static_cast<py::ssize_t>(path.size()), py::ssize_t{5}});
    auto values = array.mutable_unchecked<2>();
    for (std::size_t i = 0; i < path.size(); ++i) {
        for (int joint = 0; joint < 5; ++joint) values(i, joint) = path[i][joint];
    }
    return array;
}

py::array_t<double> jointArray(const planning::JointState& joints) {
    return py::array_t<double>(joints.size(), joints.data());
}

std::optional<planning::ContactState> contactState(const py::object& report) {
    if (report.is_none()) return std::nullopt;
    const auto pairs = report["pairs"].cast<std::map<std::pair<int, int>, double>>();
    return planning::ContactState{report["status"].cast<std::string>(),
        {pairs.begin(), pairs.end()}, report["min_distance"].cast<double>()};
}

// This compatibility port performs transport and value conversion only. The
// sequencing policy lives in planning_cycle.cpp and can be reused by rclcpp.
class PythonCyclePort : public planning::PlanningCyclePort {
public:
    explicit PythonCyclePort(py::object manager) : manager_(std::move(manager)) {}

    double now() const override {
        return py::module_::import("time").attr("monotonic")().cast<double>();
    }

    planning::PlanningCycleState state() const override {
        const auto& runtime = nativeState();
        planning::PlanningCycleState state;
        state.pending_action = runtime.pending_action.value_or("");
        state.motion_status = runtime.motion_status.value_or("");
        state.path_source = runtime.path_source.value_or("");
        state.human_status = runtime.human_status;
        state.human_reason = runtime.human_reason;
        state.pending_since = runtime.pending_since;
        state.awaiting_failure_reason_since = runtime.awaiting_failure_reason_since;
        state.command_timeout_s = runtime.command_timeout;
        state.has_path = !field("current_path").is_none();
        state.has_target = runtime.target_base.has_value();
        state.rrt_refresh_pending = !field("rrt_refresh_attempt").is_none();
        state.path_sent = runtime.path_sent;
        state.motion_active = runtime.motion_active;
        state.stop_owned = runtime.stop_owned;
        state.execute_path = runtime.execute_path;
        state.fault = runtime.fault;
        state.human_avoidance_enabled = runtime.human_avoidance_enabled;
        state.obstacle_validation_pending = runtime.obstacle_validation_pending;
        state.human_margin_recovery_enabled = runtime.human_margin_recovery_enabled;
        state.human_margin_recovery_active = runtime.human_margin_recovery_active;
        state.safe_recovery_active = runtime.safe_recovery_active;
        state.recovery_pending = runtime.recovery_pending;
        state.recovery_blocked = runtime.recovery_blocked;
        state.resume_after_fault = runtime.resume_after_fault;
        state.rrt_fallback_enabled = runtime.rrt_fallback_enabled;
        state.rrt_fallback_pending = runtime.rrt_fallback_pending;
        state.planning_required = runtime.planning_required;
        state.simulation_only_ignore_unknown = runtime.simulation_only_ignore_unknown;
        return state;
    }

    planning::JointState measuredJoints() const override { return field("current_q").cast<planning::JointState>(); }
    planning::JointPath currentPath() const override { return field("current_path").cast<planning::JointPath>(); }
    void beginCycle() override {
        manager_.attr("last_error") = py::none();
        if (field("rrt_refresh_attempt").is_none() && !nativeState().rrt_fallback_pending) {
            nativeState().rrt_block_reason.reset();
        }
    }
    std::optional<std::string> graphContextIssue() override {
        return manager_.attr("_graph_context_reason")().cast<std::optional<std::string>>();
    }
    std::optional<std::string> refreshContextIssue(double now_s) override {
        return manager_.attr("_rrt_refresh_context_reason")(now_s).cast<std::optional<std::string>>();
    }
    void cancelGraph(const std::string& reason) override { manager_.attr("_cancel_graph_search")(reason); }
    void cancelRefresh(const std::string& reason) override { manager_.attr("_cancel_rrt_refresh")(reason); }
    void setRrtBlock(const std::string& reason) override { nativeState().rrt_block_reason = reason; }
    bool rrtHumanReady() override { return manager_.attr("rrt_human_ready")().cast<bool>(); }
    bool feedbackReady() override { return manager_.attr("feedback_ready")().cast<bool>(); }
    bool obstaclesReady() override { return manager_.attr("obstacle_data_ready")().cast<bool>(); }
    std::string waitForHuman(const std::string& reason, const std::string& status) override {
        return manager_.attr("_wait_for_human_validation")(reason, status).cast<std::string>();
    }
    std::optional<std::string> humanGuard(bool check_human) override {
        return manager_.attr(check_human ? "_human_guard" : "_validate_retained_route")()
            .cast<std::optional<std::string>>();
    }
    void waitForMarginData() override { nativeState().human_margin_waiting_for_data = true; }
    bool prepareMarginRetreat(double now_s) override { return manager_.attr("_prepare_human_margin_retreat")(now_s).cast<bool>(); }
    void classifyMotionError() override { manager_.attr("_classify_motion_error")(); }
    void setFault() override { nativeState().fault = true; }
    planning::RecoveryCertificate recoveryCertificate() override {
        return {contactState(checker().attr("recovery_contact_state")(field("current_q"))),
            contactState(field("safe_recovery_initial_state")),
            checker().attr("environment_revision").cast<std::int64_t>(),
            field("safe_recovery_revision").cast<std::optional<std::int64_t>>()};
    }
    void disableContactRecovery() override { nativeState().safe_recovery_active = false; }
    planning::RecoveryAnchor recoveryAnchor() const override {
        return {field("recovery_start_q").cast<std::optional<planning::JointState>>(),
            field("recovery_start_time").cast<std::optional<double>>(),
            field("recovery_stability_tolerance").cast<double>(), field("recovery_settle_time").cast<double>()};
    }
    void setRecoveryAnchor(const planning::JointState& joints, double now_s) override {
        manager_.attr("recovery_start_q") = jointArray(joints);
        manager_.attr("recovery_start_time") = now_s;
    }
    bool recoveryStateSafe() override {
        try {
            return checker().attr("is_state_valid")(field("current_q")).cast<bool>();
        } catch (const py::error_already_set& error) {
            manager_.attr("_record_error")("recovery state validation", error.value());
            return false;
        }
    }
    void requirePlanning() override { nativeState().planning_required = true; }
    void invalidatePath() override { manager_.attr("invalidate_path")(); }
    void clearPathFailure() override { checker().attr("last_path_validation_failure") = py::none(); }
    bool humanChecksEnabled() const override { return checker().attr("human_obstacles_enabled").cast<bool>(); }
    bool humanDataReady() override { return checker().attr("human_data_ready")().cast<bool>(); }
    bool marginEndpointValid(const planning::JointState& goal) override {
        return !checker().attr("human_margin_state")(jointArray(goal)).is_none();
    }
    bool marginTransitionValid(const planning::JointState& start, const planning::JointState& goal,
                               bool final_check) override {
        return field("profiler").attr("call")(
            final_check ? "execution_final_retreat" : "execution_prepare_retreat",
            checker().attr("is_human_margin_transition_valid"), jointArray(start), jointArray(goal)).cast<bool>();
    }
    bool contactRevisionCurrent() const override {
        const auto expected = field("safe_recovery_revision").cast<std::optional<std::int64_t>>();
        return expected && checker().attr("environment_revision").cast<std::int64_t>() == *expected;
    }
    bool contactStartValid() override {
        return !checker().attr("recovery_contact_state")(field("current_q")).is_none();
    }
    bool contactTransitionValid(const planning::JointState& start, const planning::JointState& goal) override {
        return checker().attr("is_recovery_transition_valid")(jointArray(start), jointArray(goal)).cast<bool>();
    }
    planning::JointPath preparePath(const planning::JointPath& path) override {
        return field("profiler").attr("call")("execution_prepare_path",
            field("planner").attr("prepare_execution_path"), pathArray(path)).cast<planning::JointPath>();
    }
    bool finalPathValid(const planning::JointPath& path) override {
        return field("profiler").attr("call")("execution_final_path",
            checker().attr("is_path_valid"), pathArray(path)).cast<bool>();
    }
    void recordError(const std::string& context, const std::exception& error) override {
        if (const auto* python_error = dynamic_cast<const py::error_already_set*>(&error)) {
            manager_.attr("_record_error")(context, python_error->value());
        } else {
            const char* kind = dynamic_cast<const std::invalid_argument*>(&error) ? "ValueError" : "RuntimeError";
            manager_.attr("_record_error")(context, py::module_::import("builtins").attr(kind)(error.what()));
        }
    }
    bool hasPathFailure() const override { return !checker().attr("last_path_validation_failure").is_none(); }
    void capturePathFailure(const std::string& stage, const planning::JointPath& path) override {
        manager_.attr("_capture_path_failure")(stage, pathArray(path), "prepared_execution_path",
            checker().attr("last_path_validation_failure"));
    }
    void setHumanPathReason(const std::string& reason) override { nativeState().human_path_validation_reason = reason; }
    void disableMarginRecovery() override {
        nativeState().human_margin_recovery_active = false;
        manager_.attr("human_margin_previous_q") = py::none();
    }
    void discardPreparedPath() override {
        manager_.attr("current_path") = py::none();
        nativeState().planning_required = false;
        disableContactRecovery();
    }
    void rememberHumanBlock() override { manager_.attr("_remember_human_block")(); }
    void rememberExecutionPath(const planning::JointPath& path) override { manager_.attr("last_execution_path") = pathArray(path); }
    planning::PlanningDecision decision(const std::optional<std::string>& status) override {
        return manager_.attr("_decision")("status"_a = status).cast<planning::PlanningDecision>();
    }
    planning::PlanningDecision send(const std::string& action, const std::string& status,
                                    const std::optional<planning::JointPath>& path) override {
        const py::object array = path ? py::object(pathArray(*path)) : py::none();
        return manager_.attr("_send")(action, status, array).cast<planning::PlanningDecision>();
    }
    planning::PlanningDecision recover(double now_s) override {
        return manager_.attr("_recovery_step")(now_s).cast<planning::PlanningDecision>();
    }
    planning::PlanningDecision waitForRefresh() override { return delegate("_rrt_refresh_wait"); }
    planning::PlanningDecision pollRefresh() override { return delegate("_poll_rrt_refresh"); }
    planning::PlanningDecision pollFallback() override { return delegate("_poll_rrt_fallback"); }
    planning::PlanningDecision planRequestedRoute() override { return delegate("_plan_requested_route"); }

private:
    planning::PlanningRuntimeState& nativeState() const {
        return manager_.cast<planning::PlanningRuntimeState&>();
    }
    py::object field(const char* name) const { return manager_.attr(name); }
    py::object checker() const { return field("planner").attr("collision_filter"); }
    planning::PlanningDecision delegate(const char* method) { return manager_.attr(method)().cast<planning::PlanningDecision>(); }
    py::object manager_;
};

}  // namespace

void bindPlanningCycle(py::module_& module) {
    using Decision = planning::PlanningDecision;
    py::class_<Decision>(module, "PlanningDecision")
        .def(py::init([](std::string action, std::string status, std::optional<planning::JointPath> path) {
            return Decision{std::move(action), std::move(status), std::move(path)};
        }), "action"_a = "NONE", "status"_a = "IDLE", "path"_a = py::none())
        .def_readwrite("action", &Decision::action)
        .def_readwrite("status", &Decision::status)
        .def_property("path", [](const Decision& decision) -> py::object {
            return decision.path ? py::object(pathArray(*decision.path)) : py::none();
        }, [](Decision& decision, const py::object& path) {
            decision.path = path.cast<std::optional<planning::JointPath>>();
        });
    module.def("run_planning_cycle", [](py::object manager) {
        PythonCyclePort runtime(std::move(manager));
        return planning::runPlanningCycle(runtime);
    });
    module.def("dispatch_planning_path", [](py::object manager) {
        PythonCyclePort runtime(std::move(manager));
        return planning::dispatchReadyPath(runtime);
    });
}
