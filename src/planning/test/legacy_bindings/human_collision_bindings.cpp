#include "planning/collision/human_capsule_monitor.hh"
#include "planning/collision/human_geometry.hh"

#include <pybind11/numpy.h>
#include <pybind11/stl.h>

#include <algorithm>
#include <cstdint>
#include <limits>
#include <string_view>

namespace py = pybind11;
using namespace pybind11::literals;

namespace {

using planning::Point3;
using Array = py::array_t<double, py::array::c_style | py::array::forcecast>;
using CapsuleId = std::pair<std::int64_t, int>;
using CapsuleRow = std::tuple<CapsuleId, Point3, Point3, double>;
using LocalBoxes = std::vector<std::pair<int, planning::LocalBox>>;

template <typename Model>
Model& mujocoHandle(const py::object& object) {
    return *reinterpret_cast<Model*>(object.attr("_address").cast<std::uintptr_t>());
}

bool invalidInput(const py::error_already_set& error) {
    return error.matches(PyExc_TypeError) || error.matches(PyExc_ValueError) ||
           error.matches(PyExc_OverflowError) || error.matches(PyExc_IndexError) ||
           error.matches(PyExc_AttributeError);
}

std::optional<Point3> asPoint(const py::handle& input) {
    const auto array = Array::ensure(input);
    if (!array || array.ndim() != 1 || array.shape(0) != 3) return std::nullopt;
    Point3 point;
    std::copy_n(array.data(), point.size(), point.begin());
    return point;
}

std::optional<LocalBoxes> readBoxes(const std::vector<int>& geom_ids, const py::dict& dimensions) {
    LocalBoxes boxes;
    boxes.reserve(geom_ids.size());
    for (int id : geom_ids) {
        const py::int_ key(id);
        if (!dimensions.contains(key)) return std::nullopt;
        const auto [raw_center, raw_half] = dimensions[key].cast<std::pair<py::object, py::object>>();
        const auto center = asPoint(raw_center);
        const auto half = asPoint(raw_half);
        if (!center || !half) return std::nullopt;
        boxes.push_back({id, {*center, *half}});
    }
    return boxes;
}

py::tuple pointTuple(const Point3& point) {
    return py::make_tuple(point[0], point[1], point[2]);
}

double monotonicNow() {
    return py::module_::import("time").attr("monotonic")().cast<double>();
}

std::int64_t captureStamp(const py::object& stamp) {
    constexpr std::int64_t kNanosecondsPerSecond = 1'000'000'000;
    const auto seconds = py::int_(stamp.attr("sec")).cast<std::int64_t>();
    const auto nanos = py::int_(stamp.attr("nanosec")).cast<std::int64_t>();
    if (seconds < 0 || nanos < 0 || nanos >= kNanosecondsPerSecond ||
        seconds > (std::numeric_limits<std::int64_t>::max() - nanos) / kNanosecondsPerSecond) {
        return 0;
    }
    return seconds * kNanosecondsPerSecond + nanos;
}

bool updateMonitor(planning::HumanCapsuleMonitor& monitor, const py::object& message,
                   const py::object& now_ros_ns) {
    try {
        const bool valid = message.attr("valid").cast<bool>();
        const auto header = valid ? message.attr("header").cast<py::object>() : py::none();
        const auto frame = valid ? header.attr("frame_id").cast<std::string>() : std::string{};
        const auto stamp = valid ? captureStamp(header.attr("stamp")) : 0;
        const auto read_capsules = [&] {
            const auto read_point = [](const py::object& point) {
                return Point3{py::float_(point.attr("x")), py::float_(point.attr("y")),
                              py::float_(point.attr("z"))};
            };
            std::vector<planning::HumanCapsule> capsules;
            for (const auto item : message.attr("capsules")) {
                capsules.push_back({
                    py::int_(item.attr("body_id")).cast<std::int64_t>(),
                    py::int_(item.attr("segment_id")).cast<int>(),
                    read_point(item.attr("start")), read_point(item.attr("end")),
                    py::float_(item.attr("radius")).cast<double>(),
                });
            }
            return capsules;
        };
        return monitor.update(valid, frame, stamp, py::int_(now_ros_ns).cast<std::int64_t>(),
                              read_capsules, monotonicNow);
    } catch (const py::cast_error&) {
        return monitor.reject("INVALID_GEOMETRY");
    } catch (const py::error_already_set& error) {
        if (!invalidInput(error)) throw;
        return monitor.reject("INVALID_GEOMETRY");
    }
}

py::tuple parseHumanSnapshot(const py::object& snapshot) {
    const auto unknown = [] { return py::make_tuple("UNKNOWN", py::tuple()); };
    const auto status = py::getattr(snapshot, "status", py::none());
    if (!py::isinstance<py::str>(status) || status.cast<std::string_view>() != "OBSERVED") {
        return unknown();
    }
    try {
        std::vector<planning::HumanCapsule> capsules;
        if (py::isinstance<planning::HumanSnapshot>(snapshot)) {
            capsules = snapshot.cast<const planning::HumanSnapshot&>().capsules;
        } else {
            for (const auto item : snapshot.attr("capsules")) {
                const auto start = asPoint(item.attr("start"));
                const auto end = asPoint(item.attr("end"));
                if (!start || !end) return unknown();
                capsules.push_back({
                    py::int_(item.attr("body_id")).cast<std::int64_t>(),
                    py::int_(item.attr("segment_id")).cast<int>(),
                    *start, *end, py::float_(item.attr("radius")).cast<double>(),
                });
            }
        }
        const auto canonical = planning::canonicalCapsules(std::move(capsules));
        if (!canonical) return unknown();
        py::tuple rows(canonical->size());
        for (std::size_t i = 0; i < canonical->size(); ++i) {
            const auto& capsule = (*canonical)[i];
            rows[i] = py::make_tuple(py::make_tuple(capsule.body_id, capsule.segment_id),
                                     pointTuple(capsule.start), pointTuple(capsule.end), capsule.radius);
        }
        return py::make_tuple("OBSERVED", rows);
    } catch (const py::cast_error&) {
        return unknown();
    } catch (const py::error_already_set& error) {
        if (!invalidInput(error)) throw;
        return unknown();
    }
}

py::object segmentBoxDistances(const Array& starts, const Array& ends, const Array& halves) {
    // NumPy handles broadcasting at the boundary. The kernel only sees Nx3 arrays.
    const auto inputs = py::module_::import("numpy").attr("broadcast_arrays")(starts, ends, halves)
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

py::dict collisionReport(
    const py::object& model_object, const py::object& data_object, int base_id,
    const std::vector<int>& geom_ids, const py::dict& dimensions, const py::object& capsule_rows,
    double margin_m, bool include_pairs, const planning::Rotation3& robot_from_mujoco
) {
    const auto invalid = [] {
        return py::dict("status"_a = "UNKNOWN", "clearance"_a = py::none(),
                        "reason"_a = "INVALID_ROBOT_BOX");
    };
    try {
        const auto boxes = readBoxes(geom_ids, dimensions);
        if (!boxes) return invalid();
        const auto rows = capsule_rows.cast<std::vector<CapsuleRow>>();
        std::vector<planning::CapsuleSegment> capsules;
        capsules.reserve(rows.size());
        for (const auto& [id, start, end, radius] : rows) {
            capsules.push_back({start, end, radius});
        }
        const auto& model = mujocoHandle<const mjModel>(model_object);
        const auto& data = mujocoHandle<const mjData>(data_object);
        const auto match = planning::robotHumanClearance(
            model, data, base_id, *boxes, capsules, robot_from_mujoco, include_pairs);
        if (!match) return invalid();

        const auto& nearest = match->nearest;
        const auto& [id, start, end, radius] = rows[nearest.capsule];
        const char* name = mj_id2name(&model, mjOBJ_GEOM, match->geom_id);
        const py::object geom_name = name ? py::cast(name) : py::none();
        py::dict report(
            "status"_a = (nearest.clearance_m <= margin_m ? "NEAR" : "FAR"),
            "clearance"_a = nearest.clearance_m, "robot_geom"_a = geom_name,
            "body_id"_a = id.first, "segment_id"_a = id.second, "safety_margin"_a = margin_m,
            "human_radius"_a = radius, "geometry_model"_a = "OBB_CAPSULE",
            "box_clearance"_a = nearest.clearance_m, "center_distance"_a = nearest.center_distance_m,
            "robot_radius"_a = model.geom_rbound[match->geom_id]);
        if (include_pairs) {
            py::dict pairs;
            for (std::size_t i = 0; i < nearest.pair_clearances_m.size(); ++i) {
                const auto& segment = std::get<0>(rows[i % rows.size()]);
                pairs[py::make_tuple(i / rows.size(), segment.first, segment.second)] =
                    nearest.pair_clearances_m[i];
            }
            report["pairs"] = std::move(pairs);
        }
        return report;
    } catch (const py::cast_error&) {
        return invalid();
    } catch (const py::error_already_set& error) {
        if (!invalidInput(error)) throw;
        return invalid();
    }
}

}  // namespace

void bindHumanCollision(py::module_& module) {
    using Capsule = planning::HumanCapsule;
    py::class_<Capsule>(module, "HumanCapsule")
        .def_readonly("body_id", &Capsule::body_id)
        .def_readonly("segment_id", &Capsule::segment_id)
        .def_property_readonly("start", [](const Capsule& capsule) { return pointTuple(capsule.start); })
        .def_property_readonly("end", [](const Capsule& capsule) { return pointTuple(capsule.end); })
        .def_readonly("radius", &Capsule::radius);
    using Snapshot = planning::HumanSnapshot;
    py::class_<Snapshot>(module, "HumanSnapshot")
        .def_property_readonly("status", [](const Snapshot& snapshot) { return snapshot.observation.status; })
        .def_property_readonly("reason", [](const Snapshot& snapshot) { return snapshot.observation.reason; })
        .def_property_readonly("expires_at", [](const Snapshot& snapshot) { return snapshot.observation.expires_at; })
        .def_property_readonly("capsules", [](const Snapshot& snapshot) { return py::tuple(py::cast(snapshot.capsules)); })
        .def_property_readonly("capsule_count", [](const Snapshot& snapshot) { return snapshot.capsules.size(); })
        .def_property_readonly("human_count", &Snapshot::humanCount);
    using Monitor = planning::HumanCapsuleMonitor;
    py::class_<Monitor>(module, "HumanCapsuleMonitor")
        .def(py::init<std::string, double, double>(), "frame_id"_a = "base_link",
             "data_timeout"_a = .5, "future_tolerance"_a = .1)
        .def("update", &updateMonitor)
        .def("snapshot", [](const Monitor& monitor, std::int64_t now_ros_ns) {
            return monitor.snapshot(now_ros_ns, monotonicNow());
        })
        .def_property_readonly("reason", [](const Monitor& monitor) { return monitor.latest().reason; })
        .def_property_readonly("status", [](const Monitor& monitor) { return monitor.latest().status; })
        .def_property_readonly("stamp_ns", &Monitor::stamp);
    module.def("parse_human_snapshot", &parseHumanSnapshot);
    module.def("segment_box_distances", &segmentBoxDistances);
    module.def("geometry_local_box", [](const py::object& model, int geom_id) {
        const auto box = planning::geometryLocalBox(mujocoHandle<const mjModel>(model), geom_id);
        return py::make_tuple(Array(box.center.size(), box.center.data()),
                              Array(box.half_extents.size(), box.half_extents.data()));
    });
    module.def("robot_geometry_key",
        [](std::uintptr_t model_address, std::uintptr_t data_address, int base_id,
           const std::vector<int>& geom_ids, const py::dict& dimensions) -> py::object {
            try {
                const auto boxes = readBoxes(geom_ids, dimensions);
                if (!boxes) return py::none();
                const auto& model = *reinterpret_cast<const mjModel*>(model_address);
                const auto& data = *reinterpret_cast<const mjData*>(data_address);
                const auto key = planning::robotGeometryKey(model, data, base_id, *boxes);
                if (key) return py::bytes(*key);
            } catch (const py::cast_error&) {
                return py::none();
            }
            return py::none();
        });
    module.def("robot_human_collision", &collisionReport,
               "model"_a, "data"_a, "base_id"_a, "geom_ids"_a, "local_boxes"_a, "capsules"_a,
               "safety_margin"_a, "include_pairs"_a = false, py::kw_only(),
               "robot_from_mujoco"_a);
}
