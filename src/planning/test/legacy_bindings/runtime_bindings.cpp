#include "planning/runtime.hh"

#include <pybind11/numpy.h>
#include <pybind11/stl.h>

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
void bindNativeRuntime(py::module_& module) {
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
