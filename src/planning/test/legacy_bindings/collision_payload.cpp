#include "collision_payload.hh"
#include "planning/rrt/rrt_fallback.hh"

#include <limits>
#include <pybind11/stl.h>

namespace py = pybind11;

namespace planning::python {

// The compatibility adapter reads the checker once. All route expansion,
// intermediate retries and final certification then run against owned C++ data.
std::unique_ptr<planning::CollisionContext> captureContext(const py::object& checker) {
    const bool enabled = checker.attr("human_obstacles_enabled").cast<bool>();
    const double timeout_s = checker.attr("human_data_timeout").cast<double>();
    const auto received = checker.attr("human_received_at").cast<std::optional<double>>();
    const auto expires = checker.attr("human_expires_at").cast<std::optional<double>>();
    const double deadline_s =
        enabled ? planning::rrtSceneExpiry(std::nullopt, received, expires, timeout_s)
                : std::numeric_limits<double>::infinity();
    planning::HumanSnapshot human{
        {enabled ? checker.attr("human_status").cast<std::string>() : "EMPTY", "", deadline_s}, {}};
    if (enabled) {
        using Row =
            std::tuple<std::pair<std::int64_t, int>, planning::Point3, planning::Point3, double>;
        for (const auto& [id, start, end, radius] :
             checker.attr("human_capsules").cast<std::vector<Row>>()) {
            human.capsules.push_back({id.first, id.second, start, end, radius});
        }
    }
    const auto* model = reinterpret_cast<const mjModel*>(
        checker.attr("model").attr("_address").cast<std::uintptr_t>());
    const auto* data = reinterpret_cast<const mjData*>(
        checker.attr("data").attr("_address").cast<std::uintptr_t>());
    if (!model || !data)
        throw std::invalid_argument("Missing native collision model/data");
    const auto conversion = py::module_::import("simulation.frame_transform")
                                .attr("FrameTransform")
                                .attr("ROBOT_FROM_MUJOCO_BASE")
                                .cast<planning::Rotation3>();
    return planning::CollisionContext::copyOf(
        *model, *data, checker.attr("joint_names").cast<std::vector<std::string>>(),
        {checker.attr("safety_margin").cast<double>(),
         checker.attr("human_safety_margin").cast<double>(),
         checker.attr("max_joint_step").cast<double>(),
         checker.attr("human_report_cache_size").cast<std::size_t>()},
        conversion, human, enabled, checker.attr("environment_revision").cast<std::int64_t>());
}

} // namespace planning::python

void bindCollisionScenes(py::module_& module) {
    module.def("contact_retreat_for_scene", [](py::object checker,
                                               const planning::JointState& start, int max_steps,
                                               double max_segment_delta) {
        return planning::python::captureContext(checker)->contactRetreat(start, max_steps,
                                                                         max_segment_delta);
    });
    module.def("margin_retreat_for_scene",
               [](py::object checker, const planning::JointState& start, int max_steps,
                  double max_segment_delta, double max_joint_delta) {
                   return planning::python::captureContext(checker)->marginRetreat(
                       start, max_steps, max_segment_delta, max_joint_delta);
               });
}
