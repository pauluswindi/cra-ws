#include "planning/graph/roadmap_route.hh"
#include "planning/path_planner.hh"
#include "collision_payload.hh"

#include <pybind11/numpy.h>
#include <pybind11/stl.h>

#include <cmath>
#include <memory>

namespace py = pybind11;
using namespace pybind11::literals;

namespace {

using Array = py::array_t<double, py::array::c_style | py::array::forcecast>;

Array jointArray(const planning::JointState& q) {
    return Array(q.size(), q.data());
}

py::object pathArray(const std::optional<planning::JointPath>& path) {
    if (!path) return py::none();
    Array result({static_cast<py::ssize_t>(path->size()), py::ssize_t{5}});
    auto rows = result.mutable_unchecked<2>();
    for (std::size_t i = 0; i < path->size(); ++i) {
        for (int j = 0; j < 5; ++j) rows(i, j) = (*path)[i][j];
    }
    return result;
}

class RoadmapPlanner;

class RouteIterator {
public:
    RouteIterator(std::shared_ptr<RoadmapPlanner> planner, const planning::JointState& start,
                  const planning::JointState& goal);
    py::object next();
    void close() { closed_ = true; route_.reset(); }
    py::object finish();

private:
    std::shared_ptr<RoadmapPlanner> planner_;
    std::unique_ptr<planning::RoadmapRoute> route_;
    bool yielded_ = false;
    bool closed_ = false;
};

class RoadmapPlanner : public std::enable_shared_from_this<RoadmapPlanner> {
public:
    RoadmapPlanner(const Array& q, py::array edges, const Array& costs, py::object checker,
                   double max_delta, int connections, int local_connections,
                   planning::GraphAlgorithm selected)
        : checker(std::move(checker)), algorithm(selected), max_joint_delta(max_delta),
          connection_count(connections), local_connection_count(local_connections) {
        if (q.ndim() != 2 || q.shape(1) != 5) {
            throw std::invalid_argument("Invalid joint graph configurations");
        }
        if (costs.ndim() != 1) throw std::invalid_argument("Invalid joint graph costs");
        if (!std::isfinite(max_delta) || max_delta <= 0 || connections < 1 || local_connections < 1) {
            throw std::invalid_argument("Invalid roadmap connection settings");
        }
        planning::JointPath joints(q.shape(0));
        const auto rows = q.unchecked<2>();
        for (py::ssize_t i = 0; i < rows.shape(0); ++i) {
            for (int j = 0; j < 5; ++j) joints[i][j] = rows(i, j);
        }
        const auto edge_rows = py::module_::import("numpy").attr("asarray")(
            edges, "dtype"_a = "int64").attr("reshape")(-1, 2);
        graph = std::make_shared<planning::JointGraph>(
            std::move(joints), edge_rows.cast<std::vector<std::array<int, 2>>>(),
            costs.cast<std::vector<double>>());
        resetCache();
    }

    void resetCache() { collision_cache = std::make_shared<planning::RoadmapCollisionCache>(); }
    std::shared_ptr<RoadmapPlanner> clone() const {
        return std::make_shared<RoadmapPlanner>(*this);
    }

    py::object checker;
    planning::GraphAlgorithm algorithm;
    double max_joint_delta;
    int connection_count;
    int local_connection_count;
    std::shared_ptr<planning::JointGraph> graph;
    std::shared_ptr<planning::RoadmapCollisionCache> collision_cache;
    bool last_used_local_connections = false;
    int last_candidate_count = 0;
};

RouteIterator::RouteIterator(
    std::shared_ptr<RoadmapPlanner> planner, const planning::JointState& start,
    const planning::JointState& goal
) : planner_(std::move(planner)) {
    // Retain the cache used by this request even when a later snapshot resets it.
    const auto cache = planner_->collision_cache;
    const auto checker = planner_->checker;
    const char* label = planner_->algorithm == planning::GraphAlgorithm::Dijkstra ? "Dijkstra" : "A*";
    route_ = std::make_unique<planning::RoadmapRoute>(
        *planner_->graph, *cache, start, goal, planner_->algorithm, planner_->max_joint_delta,
        planner_->connection_count, planner_->local_connection_count,
        [checker, cache] { return checker.attr("environment_revision").cast<std::int64_t>(); },
        [checker] {
            return !py::getattr(checker, "human_obstacles_enabled", false).cast<bool>() ||
                   checker.attr("human_data_ready")().cast<bool>();
        },
        [checker](const auto& q) { return checker.attr("is_state_valid")(jointArray(q)).template cast<bool>(); },
        [checker](const auto& a, const auto& b) {
            return checker.attr("is_edge_valid")(jointArray(a), jointArray(b)).template cast<bool>();
        },
        [label](const std::string& message) {
            py::print("[" + std::string(label) + "] " + message, "flush"_a = true);
        });
    planner_->last_used_local_connections = false;
    planner_->last_candidate_count = 0;
}

py::object RouteIterator::next() {
    if (closed_) throw py::stop_iteration();
    if (!yielded_) {
        yielded_ = true;
        return py::none();
    }
    const bool done = route_->advance();
    planner_->last_candidate_count = route_->candidateCount();
    if (!done) return py::none();
    planner_->last_used_local_connections = route_->usedLocalConnections();
    const auto path = pathArray(route_->path());
    close();
    PyErr_SetObject(PyExc_StopIteration, py::make_tuple(path).ptr());
    throw py::error_already_set();
}

py::object RouteIterator::finish() {
    if (closed_) return py::none();
    while (!route_->advance()) {}
    planner_->last_candidate_count = route_->candidateCount();
    planner_->last_used_local_connections = route_->usedLocalConnections();
    const auto path = pathArray(route_->path());
    close();
    return path;
}

class ExecutionIterator {
public:
    ExecutionIterator(std::shared_ptr<RoadmapPlanner> planner,
                      const planning::JointState& start, const planning::JointState& goal)
        : planner_(std::move(planner)) {
        auto scene = planning::python::captureContext(planner_->checker);
        revision_ = scene->revision();
        planning::PathPlannerSettings settings;
        settings.algorithm = planner_->algorithm;
        settings.max_joint_delta_rad = planner_->max_joint_delta;
        settings.connection_count = planner_->connection_count;
        settings.local_connection_count = planner_->local_connection_count;
        request_ = std::make_unique<planning::PathPlanner>(
            planner_->graph, planner_->collision_cache, std::move(scene), start, goal, settings,
            [this](const std::string& line) { messages_.push_back(line); });
    }

    py::object next() {
        if (!request_) throw py::stop_iteration();
        const auto checker = planner_->checker;
        if (checker.attr("environment_revision").cast<std::int64_t>() != revision_) {
            return finish("ENVIRONMENT_CHANGED", std::nullopt);
        }
        const bool done = request_->advance();
        const char* label = planner_->algorithm == planning::GraphAlgorithm::Dijkstra ? "Dijkstra" : "A*";
        for (const auto& message : messages_) {
            py::print("[" + std::string(label) + "] " + message, "flush"_a = true);
        }
        messages_.clear();
        if (!done) return py::none();
        if (checker.attr("environment_revision").cast<std::int64_t>() != revision_) {
            return finish("ENVIRONMENT_CHANGED", std::nullopt);
        }
        planner_->last_candidate_count = request_->candidateCount();
        planner_->last_used_local_connections = request_->usedLocalConnections();
        return finish(request_->reason(), request_->path());
    }

    void close() { request_.reset(); }

private:
    py::object finish(const std::string& reason, const std::optional<planning::JointPath>& path) {
        const auto outcome = py::make_tuple(pathArray(path), reason);
        close();
        PyErr_SetObject(PyExc_StopIteration, py::make_tuple(outcome).ptr());
        throw py::error_already_set();
    }

    std::shared_ptr<RoadmapPlanner> planner_;
    std::vector<std::string> messages_;
    std::unique_ptr<planning::PathPlanner> request_;
    std::int64_t revision_ = 0;
};


}  // namespace

void bindRoadmapPlanner(py::module_& module) {
    py::class_<ExecutionIterator, std::shared_ptr<ExecutionIterator>>(module, "ExecutionRouteIterator")
        .def("__iter__", [](ExecutionIterator& it) -> ExecutionIterator& { return it; },
             py::return_value_policy::reference_internal)
        .def("__next__", &ExecutionIterator::next)
        .def("close", &ExecutionIterator::close);
    py::class_<RouteIterator, std::shared_ptr<RouteIterator>>(module, "RouteIterator")
        .def("__iter__", [](RouteIterator& it) -> RouteIterator& { return it; },
             py::return_value_policy::reference_internal)
        .def("__next__", &RouteIterator::next)
        .def("close", &RouteIterator::close);
    py::class_<RoadmapPlanner, std::shared_ptr<RoadmapPlanner>>(module, "RoadmapPlanner")
        .def(py::init<const Array&, py::array, const Array&, py::object, double, int, int,
                      planning::GraphAlgorithm>(),
             "joint_q"_a, "joint_edges"_a, "joint_costs"_a, "collision_filter"_a,
             "max_joint_delta"_a = .6, "connection_count"_a = 32, "local_connection_count"_a = 12,
             py::kw_only(), "algorithm"_a = planning::GraphAlgorithm::AStar)
        .def("__copy__", &RoadmapPlanner::clone)
        .def("reset_collision_cache", &RoadmapPlanner::resetCache)
        .def_property_readonly("revision", [](const RoadmapPlanner& planner) {
            return planner.collision_cache->revision();
        })
        .def("plan_steps", [](std::shared_ptr<RoadmapPlanner> planner,
                              const planning::JointState& start, const planning::JointState& goal) {
            return std::make_shared<RouteIterator>(std::move(planner), start, goal);
        })
        .def("plan", [](std::shared_ptr<RoadmapPlanner> planner,
                        const planning::JointState& start, const planning::JointState& goal) {
            return RouteIterator(std::move(planner), start, goal).finish();
        })
        .def("execution_steps", [](std::shared_ptr<RoadmapPlanner> planner,
                                   const planning::JointState& start, const planning::JointState& goal) {
            return std::make_shared<ExecutionIterator>(std::move(planner), start, goal);
        })
        .def_readwrite("checker", &RoadmapPlanner::checker)
        .def_readwrite("algorithm", &RoadmapPlanner::algorithm)
        .def_readwrite("max_joint_delta", &RoadmapPlanner::max_joint_delta)
        .def_readwrite("connection_count", &RoadmapPlanner::connection_count)
        .def_readwrite("local_connection_count", &RoadmapPlanner::local_connection_count)
        .def_readonly("graph", &RoadmapPlanner::graph)
        .def_readonly("collision_cache", &RoadmapPlanner::collision_cache)
        .def_readonly("last_candidate_count", &RoadmapPlanner::last_candidate_count)
        .def_readonly("last_used_local_connections", &RoadmapPlanner::last_used_local_connections);
}
