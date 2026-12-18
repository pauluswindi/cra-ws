#include "planning/path/path_validation.hh"

#include <pybind11/numpy.h>
#include <pybind11/stl.h>

#include <cmath>
#include <cstdint>
#include <functional>
#include <set>
#include <string>

namespace py = pybind11;
using namespace pybind11::literals;

namespace {

using Array = py::array_t<double, py::array::c_style | py::array::forcecast>;

[[noreturn]] void finish(bool valid) {
    PyErr_SetObject(PyExc_StopIteration, py::make_tuple(valid).ptr());
    throw py::error_already_set();
}

class ValidationIterator {
public:
    ValidationIterator(py::object path, py::object checker, py::object ready)
        : input_(std::move(path)), checker_(std::move(checker)), ready_(std::move(ready)) {}

    ValidationIterator& iter() { return *this; }
    void close() { closed_ = true; }

    py::object next() {
        if (closed_) throw py::stop_iteration();
        if (!initialized_) {
            initialized_ = true;
            checker_.attr("last_path_validation_failure") = py::none();
            if (!humanReady()) end(false);
            path_ = Array::ensure(input_);
            if (!path_ || path_.ndim() != 2 || path_.shape(1) != 5 || path_.shape(0) == 0) end(false);
            if (!ready_.is_none()) {
                for (py::ssize_t i = 0; i < path_.size(); ++i) {
                    if (!std::isfinite(path_.data()[i])) end(false);
                }
            }
            revision_ = checker_.attr("environment_revision").cast<std::int64_t>();
            validation_.emplace(static_cast<int>(path_.shape(0)));
            return py::none();
        }
        const auto row = [&](int index) {
            return Array(5, path_.data(index, 0));
        };
        const auto same_scene = [&] {
            return checker_.attr("environment_revision").cast<std::int64_t>() == revision_;
        };
        const auto result = validation_->advance(
            [&] { return ready_.is_none() || (humanReady() && same_scene()); },
            [&](int index) {
                if (checker_.attr("is_state_valid")(row(index)).cast<bool>()) return true;
                return checker_.attr("record_path_validation_failure")(
                    path_, revision_, "WAYPOINT", checker_.attr("last_state_validation_failure"),
                    "point_index"_a = index).cast<bool>();
            },
            [&](int index) {
                if (checker_.attr("is_edge_valid")(row(index), row(index + 1)).cast<bool>()) return true;
                return checker_.attr("record_path_validation_failure")(
                    path_, revision_, "EDGE_SAMPLE", checker_.attr("last_edge_validation_failure"),
                    "edge_index"_a = index).cast<bool>();
            },
            [&] { return same_scene() && humanReady(); });
        if (result) {
            end(*result);
        }
        return py::none();
    }

private:
    [[noreturn]] void end(bool valid) {
        closed_ = true;
        finish(valid);
    }
    bool humanReady() const { return ready_.is_none() || ready_().cast<bool>(); }
    py::object input_;
    py::object checker_;
    py::object ready_;
    Array path_;
    std::optional<planning::PathValidation> validation_;
    std::int64_t revision_ = 0;
    bool initialized_ = false;
    bool closed_ = false;
};

py::dict validationDetail(py::object failure) {
    py::dict result;
    static const std::set<std::string> fields{
        "reason", "check", "point_index", "edge_index", "robot_geom", "body_id",
        "segment_id", "geometry_model", "revision_before", "revision_after"};
    std::function<void(py::handle, int)> visit = [&](py::handle item, int depth) {
        if (depth > 5 || !py::isinstance<py::dict>(item)) return;
        for (const auto& entry : py::reinterpret_borrow<py::dict>(item)) {
            const bool field = py::isinstance<py::str>(entry.first) &&
                               fields.count(py::cast<std::string>(entry.first));
            const auto value = entry.second;
            if (field && (value.is_none() || py::isinstance<py::str>(value) ||
                          py::isinstance<py::int_>(value) || py::isinstance<py::float_>(value))) {
                result[entry.first] = value;
            } else if (py::isinstance<py::dict>(value)) {
                visit(value, depth + 1);
            }
        }
    };
    visit(failure, 0);
    return result;
}

}  // namespace

void bindPathValidation(py::module_& module) {
    py::class_<ValidationIterator>(module, "PathValidationIterator")
        .def("__iter__", &ValidationIterator::iter, py::return_value_policy::reference_internal)
        .def("__next__", &ValidationIterator::next)
        .def("close", &ValidationIterator::close);
    module.def("is_path_valid_steps", [](py::object path, py::object checker, py::object ready) {
        return std::make_unique<ValidationIterator>(std::move(path), std::move(checker), std::move(ready));
    }, "path"_a, "checker"_a, "human_data_ready"_a = py::none());
    module.def("human_data_ready", [](py::object checker) {
        return !checker.attr("human_obstacles_enabled").cast<bool>() ||
               checker.attr("human_data_ready")().cast<bool>();
    });
    module.def("validation_detail", &validationDetail);
    module.def("complete", [](py::object steps) -> py::object {
        while (true) {
            try {
                steps.attr("__next__")();
            } catch (const py::error_already_set& error) {
                if (!error.matches(PyExc_StopIteration)) throw;
                return error.value().attr("value");
            }
        }
    });
}
