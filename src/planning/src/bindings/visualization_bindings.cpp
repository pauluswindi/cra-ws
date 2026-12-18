#include "planning/collision/human_geometry.hh"
#include "planning/path/goal_selection.hh"

#include <pybind11/eigen.h>
#include <pybind11/numpy.h>
#include <pybind11/stl.h>

#include <algorithm>
#include <cstdint>
#include <stdexcept>

namespace py = pybind11;
namespace {
using planning::Point3;
using Array = py::array_t<double, py::array::c_style | py::array::forcecast>;
template <typename Model> Model& mujocoHandle(const py::object& object) {
    return *reinterpret_cast<Model*>(object.attr("_address").cast<std::uintptr_t>());
}
py::object segmentBoxDistances(const Array& starts, const Array& ends, const Array& halves) {
    // NumPy handles broadcasting at the boundary. The kernel only sees Nx3 arrays.
    const auto inputs = py::module_::import("numpy")
                            .attr("broadcast_arrays")(starts, ends, halves)
                            .cast<py::sequence>();
    const auto shape_source = inputs[0].cast<py::array>();
    const auto dimensions = shape_source.ndim();
    if (dimensions < 1 || shape_source.shape(dimensions - 1) != 3) {
        throw std::invalid_argument("Expected 3D segment and box coordinates");
    }
    const auto flatten = [&](int index) {
        return Array::ensure(inputs[index].attr("reshape")(-1, 3));
    };
    const auto a = flatten(0);
    const auto b = flatten(1);
    const auto h = flatten(2);
    py::array_t<double> distances(a.shape(0));
    auto out = distances.mutable_unchecked<1>();
    for (py::ssize_t i = 0; i < a.shape(0); ++i) {
        const auto point_at = [i](const Array& input) {
            const double* point = input.data(i, 0);
            return Point3{point[0], point[1], point[2]};
        };
        out(i) = planning::segmentBoxDistance(point_at(a), point_at(b), point_at(h));
    }
    const auto* shape = shape_source.shape();
    const std::vector<py::ssize_t> output_shape(shape, shape + dimensions - 1);
    return distances.attr("reshape")(output_shape).attr("__getitem__")(py::tuple());
}

} // namespace

void bindVisualization(py::module_& module) {
    using Kinematics = planning::PositionKinematics;
    module.def("project_configuration", [](const py::object& model, const py::object& data,
                                           const std::array<int, 5>& addresses, int base_id,
                                           int body_id, const Array& joints,
                                           const Eigen::Matrix3d& conversion) {
        if (joints.ndim() != 1 || joints.shape(0) != 5) {
            throw std::invalid_argument("Invalid joint configuration");
        }
        planning::JointState q;
        std::copy_n(joints.data(), q.size(), q.begin());
        return planning::projectJointConfiguration(
            *reinterpret_cast<const mjModel*>(model.attr("_address").cast<std::uintptr_t>()),
            *reinterpret_cast<mjData*>(data.attr("_address").cast<std::uintptr_t>()), addresses,
            Kinematics{base_id, body_id, conversion, {}}, q);
    });
    module.def("geometry_local_box", [](const py::object& model, int geom_id) {
        const auto box = planning::geometryLocalBox(mujocoHandle<const mjModel>(model), geom_id);
        py::array_t<double> center(3), half_extents(3);
        std::copy(box.center.begin(), box.center.end(), center.mutable_data());
        std::copy(box.half_extents.begin(), box.half_extents.end(), half_extents.mutable_data());
        return py::make_tuple(center, half_extents);
    });
    module.def("segment_box_distances", &segmentBoxDistances);
}
