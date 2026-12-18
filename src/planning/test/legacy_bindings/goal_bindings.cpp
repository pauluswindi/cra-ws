#include "collision_payload.hh"
#include "planning/path/goal_search.hh"

#include <pybind11/eigen.h>
#include <pybind11/numpy.h>
#include <pybind11/stl.h>

namespace py = pybind11;
using namespace pybind11::literals;

namespace {

py::array_t<double> jointArray(const planning::JointState& joints) {
    return py::array_t<double>(joints.size(), joints.data());
}

class GoalIterator {
public:
    GoalIterator(std::shared_ptr<planning::GoalDataset> dataset, py::object state,
                 py::object checker, const Eigen::Vector3d& target, double tolerance,
                 double clearance, py::dict options, std::optional<planning::JointState> seed,
                 bool require_human, std::optional<double> empty_until, const std::string& body)
        : state_(std::move(state)), checker_(std::move(checker)) {
        planning::GoalSearchSettings settings;
        settings.retain_valid_goal = options["retain_valid_goal"].cast<bool>();
        settings.ik_enabled = options["ik_enabled"].cast<bool>();
        settings.clearance_candidates = options["clearance_candidates"].cast<int>();
        settings.preferred_clearance_m = options["preferred_clearance"].cast<double>();
        settings.max_seeds = options["max_seeds"].cast<int>();
        settings.max_iterations = options["max_iterations"].cast<int>();
        settings.time_budget_ms = options["time_budget_ms"].cast<double>();
        settings.retry_interval_s = options["retry_interval"].cast<double>();
        settings.position_tolerance_m = options["position_tolerance"].cast<double>();
        settings.damping = options["damping"].cast<double>();
        settings.step_size = options["step_size"].cast<double>();
        settings.max_joint_step_rad = options["max_joint_step"].cast<double>();
        settings.require_human = require_human;
        settings.observation_has_capsules = py::len(checker_.attr("human_capsules")) > 0;
        settings.empty_until_s = empty_until;
        settings.body_name = body;
        auto scene = planning::python::captureContext(checker_);
        revision_ = scene->revision();
        request_ = std::make_unique<planning::GoalSearch>(std::move(dataset),
            state_.cast<planning::GoalSelectionState&>(), std::move(scene), target,
            tolerance, clearance, settings, seed);
        report_ = request_->report();
    }

    py::object next() {
        if (!request_) throw py::stop_iteration();
        if (checker_.attr("environment_revision").cast<std::int64_t>() != revision_) {
            close();
            report_.reason = "ENVIRONMENT_CHANGED";
            throw py::stop_iteration();
        }
        const auto goal = request_->advance();
        report_ = request_->report();
        if (goal) return jointArray(*goal);
        if (request_->done()) {
            close();
            throw py::stop_iteration();
        }
        return py::none();
    }

    void close() {
        if (!request_) return;
        request_->close();
        report_ = request_->report();
        request_.reset();
    }

    py::dict report() const {
        py::list examples;
        for (const auto& item : report_.examples) {
            py::object contact = py::none();
            if (item.contact) contact = py::dict(
                "geom1"_a = checker_.attr("model").attr("geom")(item.contact->geom1).attr("name"),
                "geom2"_a = checker_.attr("model").attr("geom")(item.contact->geom2).attr("name"),
                "distance"_a = item.contact->distance,
                "safety_margin"_a = checker_.attr("safety_margin"));
            examples.append(py::dict("source"_a = item.source, "reason"_a = item.reason,
                "robot_geom"_a = item.robot_geom, "clearance_m"_a = item.clearance_m,
                "contact"_a = contact));
        }
        return py::dict("reason"_a = report_.reason,
            "graph_outcome"_a = report_.graph_outcome.empty() ? py::none() : py::cast(report_.graph_outcome),
            "source"_a = report_.source.empty() ? py::none() : py::cast(report_.source),
            "window_candidates"_a = report_.window_candidates, "checked"_a = report_.checked,
            "valid_graph"_a = report_.valid_graph, "valid_ik"_a = report_.valid_ik,
            "valid_retained"_a = report_.valid_retained, "rejected"_a = report_.rejected,
            "examples"_a = examples, "ik_attempts"_a = report_.ik_attempts,
            "ik_cache_hits"_a = report_.ik_cache_hits, "ik_elapsed_ms"_a = report_.ik_elapsed_ms);
    }

private:
    py::object state_;
    py::object checker_;
    std::unique_ptr<planning::GoalSearch> request_;
    planning::GoalSearchReport report_;
    std::int64_t revision_ = 0;
};

}  // namespace

void bindGoalSearch(py::module_& module) {
    py::class_<planning::GoalDataset, std::shared_ptr<planning::GoalDataset>>(module, "GoalDataset")
        .def(py::init([](planning::SeedConfigurations joints, planning::GoalPositions positions) {
            return std::make_shared<planning::GoalDataset>(
                planning::GoalDataset{std::move(joints), std::move(positions)});
        }));
    py::class_<GoalIterator, std::shared_ptr<GoalIterator>>(module, "GoalSearchIterator")
        .def(py::init<std::shared_ptr<planning::GoalDataset>, py::object, py::object,
                      const Eigen::Vector3d&, double, double, py::dict,
                      std::optional<planning::JointState>, bool, std::optional<double>, const std::string&>())
        .def("__iter__", [](GoalIterator& it) -> GoalIterator& { return it; },
             py::return_value_policy::reference_internal)
        .def("__next__", &GoalIterator::next)
        .def("close", &GoalIterator::close)
        .def_property_readonly("report", &GoalIterator::report);
}
