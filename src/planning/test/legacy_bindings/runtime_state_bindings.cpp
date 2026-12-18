#include "planning/planning_manager.hh"

#include <pybind11/functional.h>
#include <pybind11/numpy.h>
#include <pybind11/stl.h>

namespace py = pybind11;

void bindRuntimeState(py::module_& module) {
    using Motion = planning::MotionExecutionState;
    py::class_<Motion>(module, "MotionExecutionState")
        .def(py::init<>())
        .def("record_motion_command", &Motion::recordCommand)
        .def("receive_motion_status", &Motion::receiveStatus)
        .def("motion_stop_required", &Motion::stopRequired)
        .def_readwrite("motion_status", &Motion::motion_status)
        .def_readwrite("pending_action", &Motion::pending_action)
        .def_readwrite("pending_since", &Motion::pending_since)
        .def_readwrite("motion_active", &Motion::motion_active)
        .def_readwrite("stop_owned", &Motion::stop_owned)
        .def_readwrite("path_sent", &Motion::path_sent);
    using Change = planning::TargetChange;
    py::enum_<Change>(module, "TargetChange")
        .value("UNCHANGED", Change::Unchanged)
        .value("CHANGED", Change::Changed)
        .value("RESUME_AFTER_FAULT", Change::ResumeAfterFault);
    using Runtime = planning::PlanningRuntimeState;
    py::class_<Runtime, Motion>(module, "PlanningRuntimeState")
        .def(py::init<>())
        .def("set_planning_target", &Runtime::setTarget)
        .def_property("target_base", [](const Runtime& state) -> py::object {
            if (!state.target_base) return py::none();
            return py::array_t<double>(state.target_base->size(), state.target_base->data());
        }, [](Runtime& state, std::optional<Runtime::Target> target) {
            state.target_base = std::move(target);
        })
        .def_readwrite("target_generation", &Runtime::target_generation)
        .def_readwrite("fault", &Runtime::fault)
        .def_readwrite("recovery_pending", &Runtime::recovery_pending)
        .def_readwrite("recovery_attempted", &Runtime::recovery_attempted)
        .def_readwrite("resume_after_fault", &Runtime::resume_after_fault)
        .def_readwrite("awaiting_failure_reason_since", &Runtime::awaiting_failure_reason_since)
        .def_readwrite("command_timeout", &Runtime::command_timeout)
        .def_readwrite("feedback_timeout", &Runtime::feedback_timeout)
        .def_readwrite("obstacle_timeout", &Runtime::obstacle_timeout)
        .def_readwrite("recovery_settle_time", &Runtime::recovery_settle_time)
        .def_readwrite("recovery_stability_tolerance", &Runtime::recovery_stability_tolerance)
        .def_readwrite("execute_path", &Runtime::execute_path)
        .def_readwrite("simulation_only_ignore_unknown", &Runtime::simulation_only_ignore_unknown)
        .def_readwrite("human_status", &Runtime::human_status)
        .def_readwrite("human_reason", &Runtime::human_reason)
        .def_readwrite("human_empty_until", &Runtime::human_empty_until)
        .def_readwrite("human_avoidance_enabled", &Runtime::human_avoidance_enabled)
        .def_readwrite("human_observed_since_empty", &Runtime::human_observed_since_empty)
        .def_readwrite("human_validation_pending", &Runtime::human_validation_pending)
        .def_readwrite("obstacle_validation_pending", &Runtime::obstacle_validation_pending)
        .def_readwrite("human_paused_execution", &Runtime::human_paused_execution)
        .def_readwrite("human_replan_blocked", &Runtime::human_replan_blocked)
        .def_readwrite("human_margin_recovery_enabled", &Runtime::human_margin_recovery_enabled)
        .def_readwrite("human_margin_recovery_active", &Runtime::human_margin_recovery_active)
        .def_readwrite("human_margin_waiting_for_data", &Runtime::human_margin_waiting_for_data)
        .def_readwrite("human_path_validation_reason", &Runtime::human_path_validation_reason)
        .def_readwrite("safe_recovery_active", &Runtime::safe_recovery_active)
        .def_readwrite("safe_recovery_attempted", &Runtime::safe_recovery_attempted)
        .def_readwrite("safe_position_active", &Runtime::safe_position_active)
        .def_readwrite("recovery_blocked", &Runtime::recovery_blocked)
        .def_readwrite("planning_required", &Runtime::planning_required)
        .def_readwrite("rrt_fallback_enabled", &Runtime::rrt_fallback_enabled)
        .def_readwrite("rrt_fallback_pending", &Runtime::rrt_fallback_pending)
        .def_readwrite("rrt_session_repair_enabled", &Runtime::rrt_session_repair_enabled)
        .def_readwrite("rrt_path_rejected", &Runtime::rrt_path_rejected)
        .def_readwrite("safe_recovery_revision", &Runtime::safe_recovery_revision)
        .def_readwrite("path_source", &Runtime::path_source)
        .def_readwrite("rrt_block_reason", &Runtime::rrt_block_reason)
        .def_readwrite("rrt_last_reason", &Runtime::rrt_last_reason)
        .def_readwrite("rrt_retry_not_before", &Runtime::rrt_retry_not_before)
        .def_readwrite("feedback_time", &Runtime::feedback_time)
        .def_readwrite("obstacle_time", &Runtime::obstacle_time)
        .def_readwrite("obstacles_ready", &Runtime::obstacles_ready)
        .def_readwrite("status", &Runtime::status)
        .def_readwrite("failure_reason", &Runtime::failure_reason)
        .def("runtime_feedback_ready", &Runtime::feedbackReady)
        .def("runtime_obstacles_ready", &Runtime::obstaclesReady)
        .def("runtime_camera_optional", &Runtime::simulationCameraOptional)
        .def("runtime_empty_scene_fresh", &Runtime::freshEmptyHumanScene)
        .def("runtime_rrt_human_ready", &Runtime::rrtHumanReady);
}
