#include "planning/rrt/clearance_preference.hh"

#include <pybind11/functional.h>
#include <pybind11/numpy.h>
#include <pybind11/stl.h>

namespace py = pybind11;
using namespace pybind11::literals;

// Callback support is used by synthetic test checkers. Production RRT calls
// selectClearancePath directly with its owned native CollisionContext.
void bindClearanceSelection(py::module_& module) {
    module.def("select_clearance_path",
        [](const planning::JointPath& baseline, double preferred_m, double ratio,
           double step_rad, double search_budget_s, double margin_m,
           const std::function<std::string()>& interruption,
           const std::function<double()>& remaining_seconds, py::function edge_valid,
           py::function sample_clearance, py::function search_candidate) {
            const auto array = [](const planning::JointState& q) {
                return py::array_t<double>(q.size(), q.data());
            };
            const auto result = planning::selectClearancePath(
                baseline, {preferred_m, ratio, step_rad, search_budget_s}, margin_m,
                interruption, remaining_seconds,
                [&](const auto& a, const auto& b) {
                    return edge_valid(array(a), array(b)).template cast<bool>();
                },
                [&](const auto& q) {
                    return sample_clearance(array(q)).template cast<std::optional<double>>();
                },
                [&](double clearance_m, double budget_s) {
                    const auto candidate = search_candidate(clearance_m, budget_s).cast<py::tuple>();
                    return planning::ClearanceCandidate{
                        candidate[0].is_none() ? planning::JointPath{} : candidate[0].cast<planning::JointPath>(),
                        candidate[1].cast<std::string>()};
                });
            py::dict report("reason"_a = result.reason, "selection"_a = result.selection,
                "candidate_reason"_a = result.candidate_reason,
                "clearance_samples"_a = result.clearance_samples,
                "effective_preference_m"_a = result.effective_preference_m,
                "path"_a = result.path.empty() ? py::none() : py::cast(result.path));
            const auto score = [&](const char* key, const std::optional<planning::ClearanceScore>& value) {
                if (value) report[key] = py::dict("min_clearance_m"_a = value->minimum_m,
                    "start_clearance_m"_a = value->start_m, "goal_clearance_m"_a = value->goal_m,
                    "length_rad"_a = value->length_rad);
            };
            score("baseline_score", result.baseline_score);
            score("candidate_score", result.candidate_score);
            score("selected_score", result.selected_score);
            return report;
        });
}
