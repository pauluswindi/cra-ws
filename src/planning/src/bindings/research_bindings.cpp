#include "planning/runtime.hh"

#include <pybind11/numpy.h>
#include <pybind11/stl.h>

#include <memory>
#include <utility>

namespace py = pybind11;
using namespace pybind11::literals;
namespace {
py::object pathArray(const std::optional<planning::JointPath>& path) {
    if (!path)
        return py::none();
    py::array_t<double> array({static_cast<py::ssize_t>(path->size()), py::ssize_t{5}});
    auto rows = array.mutable_unchecked<2>();
    for (std::size_t i = 0; i < path->size(); ++i)
        for (int j = 0; j < 5; ++j)
            rows(i, j) = (*path)[i][j];
    return array;
}
} // namespace
// Research harnesses call the same runtime as the ROS executable. This is not
// a replacement Python implementation of the algorithms or manager policy.
void bindResearch(py::module_& module) {
    using Capsule = planning::HumanCapsule;
    py::class_<Capsule>(module, "HumanCapsule")
        .def(py::init([](std::int64_t body, int segment, planning::Point3 start,
                         planning::Point3 end,
                         double radius) { return Capsule{body, segment, start, end, radius}; }),
             "body_id"_a, "segment_id"_a, "start"_a, "end"_a, "radius"_a)
        .def_readonly("body_id", &Capsule::body_id)
        .def_readonly("segment_id", &Capsule::segment_id)
        .def_readonly("start", &Capsule::start)
        .def_readonly("end", &Capsule::end)
        .def_readonly("radius", &Capsule::radius);
    using Snapshot = planning::HumanSnapshot;
    py::class_<Snapshot>(module, "HumanSnapshot")
        .def(py::init([](std::string status, std::string reason, std::optional<double> expires_at,
                         std::vector<Capsule> capsules) {
                 return Snapshot{{std::move(status), std::move(reason), expires_at},
                                 std::move(capsules)};
             }),
             "status"_a, "reason"_a, "expires_at"_a, "capsules"_a)
        .def_property_readonly("status", [](const Snapshot& s) { return s.observation.status; })
        .def_property_readonly("reason", [](const Snapshot& s) { return s.observation.reason; })
        .def_property_readonly("expires_at",
                               [](const Snapshot& s) { return s.observation.expires_at; })
        .def_readonly("capsules", &Snapshot::capsules)
        .def_property_readonly("capsule_count", [](const Snapshot& s) { return s.capsules.size(); })
        .def_property_readonly("human_count", &Snapshot::humanCount);
    using Decision = planning::PlanningDecision;
    py::class_<Decision>(module, "PlanningDecision")
        .def_readonly("action", &Decision::action)
        .def_readonly("status", &Decision::status)
        .def_property_readonly("path",
                               [](const Decision& decision) { return pathArray(decision.path); });
    using Motion = planning::MotionExecutionState;
    py::class_<Motion>(module, "MotionExecutionState")
        .def_readonly("motion_status", &Motion::motion_status)
        .def_readonly("pending_action", &Motion::pending_action)
        .def_readonly("pending_since", &Motion::pending_since)
        .def_readonly("motion_active", &Motion::motion_active)
        .def_readonly("stop_owned", &Motion::stop_owned)
        .def_readonly("path_sent", &Motion::path_sent);
    using State = planning::PlanningRuntimeState;
    py::class_<State, Motion>(module, "PlanningRuntimeState")
        .def_readonly("target_base", &State::target_base)
        .def_readonly("target_generation", &State::target_generation)
        .def_readonly("fault", &State::fault)
        .def_readonly("recovery_pending", &State::recovery_pending)
        .def_readonly("human_status", &State::human_status)
        .def_readonly("human_reason", &State::human_reason)
        .def_readonly("human_path_validation_reason", &State::human_path_validation_reason)
        .def_readonly("human_validation_pending", &State::human_validation_pending)
        .def_readonly("obstacle_validation_pending", &State::obstacle_validation_pending)
        .def_readonly("human_paused_execution", &State::human_paused_execution)
        .def_readonly("human_replan_blocked", &State::human_replan_blocked)
        .def_readonly("human_margin_recovery_active", &State::human_margin_recovery_active)
        .def_readonly("safe_recovery_active", &State::safe_recovery_active)
        .def_readonly("recovery_blocked", &State::recovery_blocked)
        .def_readonly("planning_required", &State::planning_required)
        .def_readonly("rrt_fallback_pending", &State::rrt_fallback_pending)
        .def_readonly("path_source", &State::path_source)
        .def_readonly("rrt_block_reason", &State::rrt_block_reason)
        .def_readonly("rrt_last_reason", &State::rrt_last_reason)
        .def_readonly("status", &State::status)
        .def_readonly("failure_reason", &State::failure_reason);
    using Update = planning::ObstacleUpdate;
    py::class_<Update>(module, "ObstacleUpdate")
        .def(py::init<std::string, planning::Point3, std::array<double, 4>, bool>(), "name"_a,
             "position"_a, "quaternion"_a, "removed"_a = false)
        .def_readwrite("name", &Update::name)
        .def_readwrite("position", &Update::position)
        .def_readwrite("quaternion", &Update::quaternion)
        .def_readwrite("removed", &Update::removed);
    using Event = planning::RrtFallbackEvent;
    py::class_<Event>(module, "RrtFallbackEvent")
        .def_readonly("event", &Event::event)
        .def_readonly("reason", &Event::reason)
        .def_readonly("disposition", &Event::disposition)
        .def_readonly("validation_reason", &Event::validation_reason)
        .def_readonly("points", &Event::points)
        .def_readonly("retry", &Event::retry)
        .def_readonly("budget_s", &Event::budget_s);
    using Runtime = planning::PlanningRuntime;
    py::class_<Runtime>(module, "NativePlanningRuntime")
        .def(py::init([](const std::string& model, const std::string& graph,
                         const std::string& config, const std::string& override) {
                 return std::make_unique<Runtime>(model, graph, planning::loadJointNames(config),
                                                  planning::loadRuntimeOptions(config, override));
             }),
             "model_path"_a, "graph_path"_a, "config_path"_a, "rrt_mode"_a = "")
        .def("step", &Runtime::step)
        .def("advance_graph", &Runtime::advanceGraph)
        .def("tick_rrt", &Runtime::tickRrt)
        .def("update_joints", &Runtime::updateJoints, "joints"_a, "velocity"_a = py::none())
        .def("update_target", &Runtime::updateTarget)
        .def("update_obstacles", &Runtime::updateObstacles)
        .def("update_human", &Runtime::updateHuman)
        .def("update_motion_status", &Runtime::updateMotion)
        .def("update_failure_reason", &Runtime::updateFailure)
        .def_property_readonly("state", &Runtime::runtimeState,
                               py::return_value_policy::reference_internal)
        .def_property_readonly("path",
                               [](const Runtime& runtime) { return pathArray(runtime.path()); })
        .def_property_readonly("graph_reason", &Runtime::graphReason)
        .def_property_readonly("last_error", &Runtime::lastError)
        .def_property_readonly("next_waypoint", &Runtime::nextWaypoint)
        .def_property_readonly("progress_reason", &Runtime::progressReason);
}
