#include "planning/collision/human_geometry.hh"
#include "planning/collision/collision_filter.hh"
#include "planning/collision/collision_context.hh"
#include "planning/collision/human_capsule_monitor.hh"
#include "planning/collision/obstacle_scene.hh"
#include "planning/path/path_validation.hh"
#include "planning/path/execution_progress.hh"
#include "planning/path/recovery_paths.hh"
#include "planning/rrt/clearance_preference.hh"
#include "planning/rrt/rrt_connect.hh"
#include "planning/rrt/rrt_fallback.hh"
#include "planning/rrt/rrt_session.hh"
#include "planning/rrt/rrt_worker.hh"

#include "planning/graph/roadmap_search.hh"
#include "planning/graph/roadmap_data.hh"
#include "planning/graph/roadmap_route.hh"
#include "planning/graph/roadmap_collision.hh"
#include "planning/graph/joint_graph.hh"
#include "planning/graph/graph_search.hh"
#include "planning/planner_modes.hh"
#include "planning/planning_manager.hh"

#include "planning/path/goal_selection.hh"

#include <pybind11/eigen.h>
#include <pybind11/functional.h>
#include <pybind11/stl.h>
#include <pybind11/numpy.h>
#include <pybind11/pybind11.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <tuple>

namespace py = pybind11;

void bindHumanCollision(py::module_& module);
void bindRrtWorker(py::module_& module);
void bindNativeRuntime(py::module_& module);
void bindRuntimeState(py::module_& module);
void bindRrtCoordinator(py::module_& module);
void bindPlanningCycle(py::module_& module);
void bindGoalSearch(py::module_& module);
void bindCollisionScenes(py::module_& module);
void bindClearanceSelection(py::module_& module);
void bindRoadmapPlanner(py::module_& module);
void bindPathValidation(py::module_& module);
using namespace pybind11::literals;
using Array = py::array_t<double, py::array::c_style | py::array::forcecast>;

namespace {
std::optional<std::string_view> configuredPlanner(const py::dict& settings) {
    if (!settings.contains("planner_mode")) return std::nullopt;
    const py::object mode = settings["planner_mode"];
    if (!py::isinstance<py::str>(mode)) {
        throw std::invalid_argument("planning.planner_mode must be gng, rrt or combined");
    }
    return planning::validatePlannerMode(mode.cast<std::string>());
}

py::array_t<double> jointArray(const planning::JointState& q) {
    return py::array_t<double>(q.size(), q.data());
}

planning::RrtTree::StateCheck bindStateCheck(py::function check) {
    return [check = std::move(check)](const planning::JointState& q) {
        return check(jointArray(q)).cast<bool>();
    };
}

planning::RrtTree::EdgeCheck bindEdgeCheck(py::function check) {
    return [check = std::move(check)](const planning::JointState& from, const planning::JointState& to) {
        return check(jointArray(from), jointArray(to)).cast<bool>();
    };
}

planning::JointPath readJointPath(const Array& array) {
    if (array.ndim() != 2 || array.shape(1) != 5) throw std::invalid_argument("Invalid execution path");
    const auto input = array.unchecked<2>();
    planning::JointPath path(input.shape(0));
    for (py::ssize_t i = 0; i < input.shape(0); ++i) {
        for (int j = 0; j < 5; ++j) path[i][j] = input(i,j);
    }
    return path;
}

template <typename Value, std::size_t Columns>
py::array_t<Value> matrixArray(const std::vector<std::array<Value, Columns>>& rows) {
    py::array_t<Value> result(
        {static_cast<py::ssize_t>(rows.size()), static_cast<py::ssize_t>(Columns)});
    auto out = result.template mutable_unchecked<2>();
    for (py::ssize_t i = 0; i < out.shape(0); ++i) {
        for (std::size_t j = 0; j < Columns; ++j) out(i, j) = rows[i][j];
    }
    return result;
}

py::array_t<double> jointPathArray(const planning::JointPath& path) {
    return matrixArray(path);
}

py::array_t<double> interpolate(const Array& array, double max_segment_delta) {
    return jointPathArray(planning::interpolateExecutionPath(readJointPath(array), max_segment_delta));
}
}

PYBIND11_MODULE(cra_planning_native, module) {
    using Settings = planning::CollisionSettings;
    py::class_<Settings>(module, "CollisionSettings")
        .def(py::init<>())
        .def_readwrite("static_margin_m", &Settings::static_margin_m)
        .def_readwrite("human_margin_m", &Settings::human_margin_m)
        .def_readwrite("max_joint_step_rad", &Settings::max_joint_step_rad)
        .def_readwrite("state_cache_capacity", &Settings::state_cache_capacity);
    using Context = planning::CollisionContext;
    py::class_<Context>(module, "CollisionContext")
        .def(py::init<const std::string&, const std::vector<std::string>&, Settings, planning::Rotation3>())
        .def("observe_human", &Context::observeHuman)
        .def("set_obstacle", &Context::setObstacle)
        .def("remove_obstacle", &Context::removeObstacle)
        .def("ready", &Context::ready)
        .def("restore", [](Context& context, const planning::ObstacleSnapshot& obstacles,
                            const std::string& kind, double expiry, bool enabled,
                            std::int64_t revision, const py::sequence& capsules) {
            planning::HumanSnapshot snapshot{{kind, "", expiry}, {}};
            for (const auto& row : capsules) {
                const auto [id, start, end, radius] = row.cast<std::tuple<
                    std::pair<std::int64_t, int>, planning::Point3, planning::Point3, double>>();
                snapshot.capsules.push_back({id.first, id.second, start, end, radius});
            }
            context.restore(obstacles, snapshot, enabled, revision);
        })
        .def_property_readonly("revision", &Context::revision);
    using PreferenceSettings = planning::ClearancePreferenceSettings;
    py::class_<PreferenceSettings>(module, "ClearancePreferenceSettings")
        .def(py::init<>())
        .def_readwrite("preferred_clearance_m", &PreferenceSettings::preferred_clearance_m)
        .def_readwrite("max_length_ratio", &PreferenceSettings::max_length_ratio)
        .def_readwrite("sample_step_rad", &PreferenceSettings::sample_step_rad)
        .def_readwrite("search_budget_s", &PreferenceSettings::search_budget_s);
    using WorkerRequest = planning::RrtWorkerRequest;
    py::class_<WorkerRequest>(module, "RrtWorkerRequest")
        .def(py::init<>())
        .def_readwrite("start", &WorkerRequest::start)
        .def_readwrite("goal", &WorkerRequest::goal)
        .def_readwrite("seed", &WorkerRequest::seed)
        .def_readwrite("deadline_s", &WorkerRequest::deadline_s)
        .def_readwrite("step_size_rad", &WorkerRequest::step_size_rad)
        .def_readwrite("max_iterations", &WorkerRequest::max_iterations)
        .def_readwrite("max_nodes", &WorkerRequest::max_nodes)
        .def_readwrite("validation_only", &WorkerRequest::validation_only)
        .def_readwrite("candidate", &WorkerRequest::candidate)
        .def_readwrite("max_segment_delta_rad", &WorkerRequest::max_segment_delta_rad)
        .def_readwrite("persistent", &WorkerRequest::persistent)
        .def_readwrite("repair", &WorkerRequest::repair)
        .def_readwrite("attempt", &WorkerRequest::attempt)
        .def_readwrite("target_generation", &WorkerRequest::target_generation)
        .def_readwrite("backward_first", &WorkerRequest::backward_first)
        .def_readwrite("projection_body", &WorkerRequest::projection_body)
        .def_readwrite("use_preference", &WorkerRequest::use_preference)
        .def_readwrite("selection_budget_s", &WorkerRequest::selection_budget_s)
        .def_readwrite("total_deadline_s", &WorkerRequest::total_deadline_s)
        .def_readwrite("preference", &WorkerRequest::preference);
    using WorkerResult = planning::RrtWorkerResult;
    py::class_<WorkerResult>(module, "RrtWorkerResult")
        .def_readonly("path", &WorkerResult::path)
        .def_readonly("reason", &WorkerResult::reason)
        .def_readonly("scene_revision", &WorkerResult::scene_revision)
        .def_readonly("rejected_waypoint", &WorkerResult::rejected_waypoint)
        .def_readonly("rejected_edge", &WorkerResult::rejected_edge);
    using Worker = planning::RrtWorker;
    py::class_<Worker>(module, "RrtWorker")
        .def(py::init<>())
        .def("submit", [](Worker& worker, const Context& scene, WorkerRequest request) {
            worker.submit(scene.clone(), request);
        })
        .def("cancel", &Worker::cancel)
        .def("running", &Worker::running)
        .def("poll", &Worker::poll);
    module.def("monotonic_seconds", &planning::monotonicSeconds);
    module.def("load_roadmap", [](const std::string& path, bool require_tool_positions) {
        const auto roadmap = planning::loadRoadmap(path, require_tool_positions);
        return py::make_tuple(jointPathArray(roadmap.joints), matrixArray(roadmap.edges),
                              py::array_t<double>(roadmap.costs_rad.size(), roadmap.costs_rad.data()),
                              matrixArray(roadmap.tool_positions_m));
    }, "path"_a, "require_tool_positions"_a = true);
    using GoalState = planning::GoalSelectionState;
    py::class_<GoalState>(module, "GoalSelectionState")
        .def(py::init<>())
        .def("clone", [](const GoalState& state) { return state; })
        .def("begin", &GoalState::begin)
        .def("remember", &GoalState::remember)
        .def("cache_ik_goal", &GoalState::cacheIkGoal)
        .def("begin_ik", &GoalState::beginIk)
        .def("retry_due", &GoalState::retryDue)
        .def("seed_index", &GoalState::seedIndex)
        .def("finish_ik", &GoalState::finishIk)
        .def_readonly("last_goal", &GoalState::last_goal)
        .def_readonly("last_source", &GoalState::last_source)
        .def_readwrite("cached_ik", &GoalState::cached_ik);
    module.def("position_ik_targets", &planning::positionIkTargets);
    module.def("classify_graph_goal_rejections", &planning::classifyGraphGoalRejections);
    using Kinematics = planning::PositionKinematics;
    module.def("project_configuration",
        [](const py::object& model, const py::object& data, const std::array<int, 5>& addresses,
           int base_id, int body_id, const Array& joints, const Eigen::Matrix3d& conversion) {
            if (joints.ndim() != 1 || joints.shape(0) != 5) {
                throw std::invalid_argument("Invalid joint configuration");
            }
            planning::JointState q;
            std::copy_n(joints.data(), q.size(), q.begin());
            return planning::projectJointConfiguration(
                *reinterpret_cast<const mjModel*>(model.attr("_address").cast<std::uintptr_t>()),
                *reinterpret_cast<mjData*>(data.attr("_address").cast<std::uintptr_t>()),
                addresses, Kinematics{base_id, body_id, conversion, {}}, q);
        });
    py::class_<Kinematics>(module, "PositionKinematics")
        .def(py::init([](int base_id, int body_id, const Eigen::Matrix3d& conversion,
                         const std::array<int, 5>& joint_ids) {
            return Kinematics{base_id, body_id, conversion, joint_ids};
        }))
        .def("position", [](const Kinematics& frames, std::uintptr_t model, std::uintptr_t data) {
            return planning::goalPosition(*reinterpret_cast<const mjModel*>(model),
                                           *reinterpret_cast<const mjData*>(data), frames);
        })
        .def("position_and_jacobian", [](const Kinematics& frames, std::uintptr_t model, std::uintptr_t data) {
            return planning::goalPositionAndJacobian(*reinterpret_cast<const mjModel*>(model),
                                                      *reinterpret_cast<const mjData*>(data), frames);
        });
    using IkSearch = planning::PositionIkSearch;
    using IkJoints = planning::GoalJoints;
    py::class_<IkSearch>(module, "PositionIkSearch")
        .def(py::init<const IkJoints&, const Eigen::Vector3d&, const IkJoints&, const IkJoints&,
                      int, double, double, double, double>())
        .def("has_next", &IkSearch::hasNext)
        .def("advance", [](IkSearch& search, std::uintptr_t model, std::uintptr_t data,
                           const Kinematics& frames, const std::array<int, 5>& addresses,
                           const planning::JointState& lower, const planning::JointState& upper,
                           const std::array<bool, 5>& limited) {
            return search.advance(*reinterpret_cast<const mjModel*>(model),
                                  *reinterpret_cast<mjData*>(data), frames,
                                  addresses, lower, upper, limited);
        });
    module.def("select_goal_window", &planning::selectGoalWindow);
    module.def("rank_graph_goals", &planning::rankGraphGoals);
    module.def("position_ik_seeds", &planning::positionIkSeeds);
    using ClearanceChoice = planning::ClearanceChoice;
    py::enum_<ClearanceChoice>(module, "ClearanceChoice")
        .value("RETAIN_BASELINE", ClearanceChoice::RetainBaseline)
        .value("SELECT_CANDIDATE", ClearanceChoice::SelectCandidate)
        .value("LENGTH_CAP_EXCEEDED", ClearanceChoice::LengthCapExceeded);
    module.def("effective_clearance_preference", &planning::effectiveClearancePreference);
    module.def("compare_clearance", &planning::compareClearance);
    module.def("score_path_clearance",
        [](const planning::JointPath& path, double sample_step_rad,
           const std::function<bool()>& alive, py::function edge_valid,
           py::function sample_clearance) -> py::object {
            const auto as_array = [](const planning::JointState& joints) {
                return py::array_t<double>(joints.size(), joints.data());
            };
            const auto result = planning::scorePathClearance(
                path, sample_step_rad, alive,
                [&](const auto& start, const auto& goal) {
                    return edge_valid(as_array(start), as_array(goal)).template cast<bool>();
                },
                [&](const auto& point) {
                    return sample_clearance(as_array(point)).template cast<std::optional<double>>();
                });
            if (!result) return py::none();
            return py::dict("min_clearance_m"_a = result->minimum_m,
                            "start_clearance_m"_a = result->start_m,
                            "goal_clearance_m"_a = result->goal_m,
                            "length_rad"_a = result->length_rad);
        });
    py::class_<planning::PathValidation>(module, "PathValidation")
        .def(py::init<int>())
        .def("advance", &planning::PathValidation::advance);
    if (mj_version() != mjVERSION_HEADER)
        throw std::runtime_error("Planning was built against a different MuJoCo SDK version");
    using Arm = planning::ArmModelInfo;
    py::class_<Arm>(module, "ArmModelInfo")
        .def_readonly("joint_ids", &Arm::joint_ids)
        .def_readonly("qpos_addresses", &Arm::qpos_addresses)
        .def_readonly("lower", &Arm::lower)
        .def_readonly("upper", &Arm::upper)
        .def_readonly("limited", &Arm::limited)
        .def_readonly("base_id", &Arm::base_id)
        .def_readonly("robot_geoms", &Arm::robot_geoms);
    module.def("describe_arm_model", [](std::uintptr_t model, const std::vector<std::string>& names) {
        return planning::describeArmModel(*reinterpret_cast<const mjModel*>(model), names);
    });
    module.def("human_observation_fresh", &planning::humanObservationFresh);
    module.def("certify_robot_state",
        [](std::uintptr_t model_address, std::uintptr_t data_address, py::object joints,
           const std::array<int, 5>& addresses, const planning::JointState& lower,
           const planning::JointState& upper, const std::array<bool, 5>& limited,
           const std::vector<int>& robot_geoms, double margin_m, bool human_enabled,
           const std::function<bool()>& human_ready, py::function human_report) {
            const auto& model = *reinterpret_cast<const mjModel*>(model_address);
            auto& data = *reinterpret_cast<mjData*>(data_address);
            py::object report = py::none();
            using HumanStatus = planning::HumanClearance::Status;
            const auto result = planning::certifyRobotState(
                data, robot_geoms, margin_m, human_enabled, human_ready,
                [&] {
                    auto array = Array::ensure(joints);
                    if (!array || array.ndim() != 1 || array.shape(0) != 5) return false;
                    planning::JointState q;
                    std::copy_n(array.data(), q.size(), q.begin());
                    return planning::setJointConfiguration(model, data, q, addresses, lower, upper, limited);
                },
                [&] {
                    report = human_report();
                    const auto status = report["status"].cast<std::string_view>();
                    const auto clearance = report.attr("get")("clearance").cast<std::optional<double>>();
                    return planning::HumanClearance{
                        status == "FAR" ? HumanStatus::Far : status == "NEAR" ? HumanStatus::Near : HumanStatus::Unknown,
                        clearance};
                });
            using Issue = planning::StateIssue;
            const auto clearance = result.human_clearance_m;
            switch (result.issue) {
                case Issue::None:
                    return py::make_tuple(py::none(), clearance, py::none());
                case Issue::HumanDataUnknown:
                    return py::make_tuple("HUMAN_DATA_UNKNOWN", clearance, py::none());
                case Issue::InvalidJoints:
                    return py::make_tuple("INVALID_JOINTS", clearance, py::none());
                case Issue::HumanNear:
                    return py::make_tuple("HUMAN_COLLISION", clearance, py::dict("human"_a = report));
                case Issue::HumanGeometryUnknown:
                    return py::make_tuple("HUMAN_GEOMETRY_UNKNOWN", clearance, py::dict("human"_a = report));
                case Issue::Contact:
                    const auto& contact = *result.contact;
                    const auto geom_name = [&](int geom) -> py::object {
                        const auto* name = mj_id2name(&model, mjOBJ_GEOM, geom);
                        return name ? py::cast(name) : py::none();
                    };
                    return py::make_tuple("MUJOCO_CONTACT", clearance,
                        py::dict("contact"_a = py::dict("geom1"_a = geom_name(contact.geom1),
                                                      "geom2"_a = geom_name(contact.geom2),
                                                      "distance"_a = contact.distance,
                                                      "safety_margin"_a = margin_m)));
            }
            throw std::logic_error("Invalid robot state certificate");
        });
    module.def("initialize_collision_margins",
        [](std::uintptr_t model, std::uintptr_t data, double margin_m) {
            planning::initializeCollisionMargins(*reinterpret_cast<mjModel*>(model),
                                                 *reinterpret_cast<mjData*>(data), margin_m);
        });
    module.def("set_joint_configuration",
        [](std::uintptr_t model, std::uintptr_t data, const planning::JointState& joints,
           const std::array<int, 5>& addresses, const planning::JointState& lower,
           const planning::JointState& upper, const std::array<bool, 5>& limited) {
            return planning::setJointConfiguration(*reinterpret_cast<const mjModel*>(model),
                *reinterpret_cast<mjData*>(data), joints, addresses, lower, upper, limited);
        });
    using Scene = planning::ObstacleScene;
    py::class_<Scene>(module, "ObstacleScene")
        .def(py::init([](std::uintptr_t model) {
            return Scene(*reinterpret_cast<const mjModel*>(model));
        }))
        .def_property_readonly("obstacles", [](const Scene& scene) {
            py::dict obstacles;
            for (const auto& [name, geometry] : scene.obstacles()) {
                py::dict entry;
                entry["mocap_id"] = geometry.mocap_id;
                entry["geom_ids"] = py::cast(geometry.geom_ids);
                entry["masks"] = py::cast(geometry.masks);
                obstacles[py::str(name)] = std::move(entry);
            }
            return obstacles;
        })
        .def("set_pose", [](const Scene& scene, std::uintptr_t model, std::uintptr_t data,
                            const std::string& name, const planning::Point3& position,
                            const std::array<double, 4>& quaternion,
                            const std::optional<planning::Point3>& dimensions) {
            scene.setPose(*reinterpret_cast<mjModel*>(model), *reinterpret_cast<mjData*>(data),
                          name, position, quaternion, dimensions);
        })
        .def("remove", [](const Scene& scene, std::uintptr_t model, std::uintptr_t data,
                          const std::string& name) {
            scene.remove(*reinterpret_cast<mjModel*>(model), *reinterpret_cast<mjData*>(data), name);
        });
    using Snapshot = planning::ObstacleSnapshot;
    py::class_<Snapshot>(module, "ObstacleSnapshot")
        .def(py::init<>())
        .def_readonly("mocap_pos", &Snapshot::mocap_pos)
        .def_readonly("mocap_quat", &Snapshot::mocap_quat)
        .def_readonly("geom_size", &Snapshot::geom_size)
        .def_readonly("geom_contype", &Snapshot::geom_contype)
        .def_readonly("geom_conaffinity", &Snapshot::geom_conaffinity)
        .def(py::pickle(
            [](const Snapshot& snapshot) {
                return py::make_tuple(snapshot.mocap_pos, snapshot.mocap_quat, snapshot.geom_size,
                                      snapshot.geom_contype, snapshot.geom_conaffinity);
            },
            [](py::tuple fields) {
                if (fields.size() != 5) {
                    throw std::invalid_argument("Invalid MuJoCo obstacle snapshot");
                }
                return Snapshot{
                    fields[0].cast<std::vector<double>>(), fields[1].cast<std::vector<double>>(),
                    fields[2].cast<std::vector<double>>(), fields[3].cast<std::vector<int>>(),
                    fields[4].cast<std::vector<int>>(),
                };
            }));
    module.def("capture_obstacle_snapshot", [](std::uintptr_t model, std::uintptr_t data) {
        return planning::captureObstacleSnapshot(*reinterpret_cast<const mjModel*>(model),
                                                  *reinterpret_cast<const mjData*>(data));
    });
    module.def("restore_obstacle_snapshot",
        [](const Snapshot& snapshot, std::uintptr_t model, std::uintptr_t data) {
            planning::restoreObstacleSnapshot(snapshot, *reinterpret_cast<mjModel*>(model),
                                              *reinterpret_cast<mjData*>(data));
        });
    module.def("copy_obstacle_state",
        [](std::uintptr_t source_model, std::uintptr_t source_data,
           std::uintptr_t target_model, std::uintptr_t target_data) {
            planning::copyObstacleState(*reinterpret_cast<const mjModel*>(source_model),
                                        *reinterpret_cast<const mjData*>(source_data),
                                        *reinterpret_cast<mjModel*>(target_model),
                                        *reinterpret_cast<mjData*>(target_data));
        });
    using Contact = planning::RobotContact;
    py::class_<Contact>(module, "RobotContact")
        .def_readonly("geom1", &Contact::geom1)
        .def_readonly("geom2", &Contact::geom2)
        .def_readonly("distance", &Contact::distance)
        .def_readonly("position", &Contact::position)
        .def_readonly("normal", &Contact::normal);
    module.def("robot_contacts",
        [](std::uintptr_t data, const std::vector<int>& robot_geoms, double margin_m, bool first_only) {
            return planning::robotContacts(*reinterpret_cast<const mjData*>(data), robot_geoms,
                                           margin_m, first_only);
        });
    using Retreat = planning::MarginRetreat;
    using Margin = planning::MarginState;
    py::class_<Margin>(module, "MarginState")
        .def(py::init<std::string, double, decltype(Margin::pairs)>());
    py::class_<Retreat>(module, "MarginRetreat")
        .def_readonly("path", &Retreat::path)
        .def_readonly("reason", &Retreat::reason)
        .def_readonly("stop_condition", &Retreat::stop_condition)
        .def_readonly("steps", &Retreat::steps)
        .def_readonly("endpoint_checks", &Retreat::endpoint_checks)
        .def_readonly("transition_checks", &Retreat::transition_checks)
        .def_readonly("screened_candidates", &Retreat::screened_candidates)
        .def_readonly("initial_clearance_m", &Retreat::initial_clearance_m)
        .def_readonly("final_clearance_m", &Retreat::final_clearance_m)
        .def_readonly("gain_m", &Retreat::gain_m)
        .def_readonly("final_transition_valid", &Retreat::final_transition_valid);
    module.def("find_margin_retreat", &planning::findMarginRetreat);
    using ContactState = planning::ContactState;
    py::class_<ContactState>(module, "ContactState")
        .def(py::init<std::string, decltype(ContactState::pairs), double>())
        .def_readonly("status", &ContactState::status)
        .def_readonly("pairs", &ContactState::pairs)
        .def_readonly("min_distance", &ContactState::min_distance);
    module.def("find_contact_retreat", &planning::findContactRetreat);
    module.def("check_margin_transition", &planning::checkMarginTransition);
    module.def("check_contact_transition", &planning::checkContactTransition);
    using Edge = planning::EdgeCheck;
    py::enum_<Edge::Status>(module, "EdgeStatus")
        .value("CLEAR", Edge::Status::Clear)
        .value("INVALID_INPUT", Edge::Status::InvalidInput)
        .value("STATE_INVALID", Edge::Status::StateInvalid)
        .value("SCENE_CHANGED", Edge::Status::SceneChanged);
    py::class_<Edge>(module, "EdgeCheck")
        .def_readonly("status", &Edge::status)
        .def_readonly("index", &Edge::sample_index)
        .def_readonly("count", &Edge::sample_count)
        .def_readonly("fraction", &Edge::fraction);
    module.def("check_edge", [](const planning::JointState& start, const planning::JointState& goal,
                                double step, py::function valid, const std::function<bool()>& current) {
        return planning::checkEdge(start, goal, step, [&](const planning::JointState& q) {
            return valid(py::array_t<double>(q.size(), q.data())).cast<bool>();
        }, current);
    });
    using Status = planning::ExtensionStatus;
    py::enum_<Status>(module, "ExtensionStatus")
        .value("TRAPPED", Status::Trapped)
        .value("ADVANCED", Status::Advanced)
        .value("REACHED", Status::Reached);
    py::class_<planning::BidirectionalSearch>(module, "BidirectionalSearch")
        .def(py::init<>())
        .def("run", &planning::BidirectionalSearch::run);
    using Gate = planning::RrtJobGate;
    auto failure_reason = [](Gate gate) -> std::optional<std::string> {
        if (gate == Gate::HumanVisionUnknown) return "HUMAN_VISION_UNKNOWN";
        if (gate == Gate::BudgetExhausted) return "TIME_BUDGET_EXHAUSTED";
        return std::nullopt;
    };
    module.def("rrt_scene_expiry", &planning::rrtSceneExpiry);
    module.def("rrt_scene_ready", &planning::rrtSceneReady);
    module.def("run_rrt_job", [failure_reason](
        std::string_view kind, double deadline, const std::function<void()>& restore,
        const std::function<bool()>& ready, const std::function<std::string(double)>& search,
        const std::function<void()>& validate, const std::function<double()>& budget,
        const std::function<double()>& elapsed, const std::function<double()>& now) {
            const auto outcome = planning::runRrtJob(
                kind, deadline, restore, ready, search, validate, budget, elapsed, now);
            return py::make_tuple(failure_reason(outcome.gate), outcome.ran_job);
        });
    module.def("assess_rrt_delivery", [](
        double now, double expiry, double job_deadline, double request_deadline,
        const planning::JointState& measured, const planning::JointState& certified_start,
        std::int64_t scene_revision, std::int64_t live_revision) {
            const auto delivery = planning::assessRrtDelivery(
                now, expiry, job_deadline, request_deadline, measured, certified_start,
                scene_revision, live_revision);
            return py::make_tuple(delivery.rejection, delivery.expires_at_s, delivery.requires_revalidation);
        });
    module.def("rrt_result_failure", [failure_reason](const std::function<bool()>& ready, bool paused,
            bool failed, double budget, double deadline, const std::function<double()>& elapsed,
            const std::function<double()>& now) {
        return failure_reason(planning::checkRrtResult(ready, paused, failed, budget, deadline, elapsed, now));
    });
    module.def("prepare_rrt_handoff",
        [](const Array& path, const planning::JointState& measured_start,
           double max_segment_delta, py::object checker) {
            const auto human_ready = [&] {
                return !checker.attr("human_obstacles_enabled").cast<bool>() ||
                       checker.attr("human_data_ready")().cast<bool>();
            };
            const auto prepared = planning::prepareRrtHandoff(
                readJointPath(path), measured_start, max_segment_delta, human_ready,
                [&](const planning::JointPath& candidate) {
                    checker.attr("last_path_validation_failure") = py::none();
                    if (!human_ready()) return false;
                    const auto revision = checker.attr("environment_revision").cast<std::int64_t>();
                    const auto same_scene = [&] {
                        return checker.attr("environment_revision").cast<std::int64_t>() == revision;
                    };
                    const auto state_valid = checker.attr("is_state_valid");
                    const auto edge_valid = checker.attr("is_edge_valid");
                    const auto record = checker.attr("record_path_validation_failure");
                    return planning::PathValidation(static_cast<int>(candidate.size())).run(
                        [&] { return human_ready() && same_scene(); },
                        [&](int index) {
                            if (state_valid(jointArray(candidate[index])).cast<bool>()) return true;
                            record(jointPathArray(candidate), revision, "WAYPOINT",
                                   checker.attr("last_state_validation_failure"), "point_index"_a = index);
                            return false;
                        },
                        [&](int index) {
                            if (edge_valid(jointArray(candidate[index]), jointArray(candidate[index + 1]))
                                    .cast<bool>()) return true;
                            record(jointPathArray(candidate), revision, "EDGE_SAMPLE",
                                   checker.attr("last_edge_validation_failure"), "edge_index"_a = index);
                            return false;
                        },
                        [&] { return same_scene() && human_ready(); });
                });
            return jointPathArray(prepared);
        });
    module.def("rrt_path_issue", &planning::rrtPathIssue);
    module.def("rrt_prepared_path_issue", &planning::rrtPreparedPathIssue);
    module.def("rrt_start_moved", &planning::rrtStartMoved);
    using RrtCoordinator = planning::RrtCoordinatorState;
    const auto window_tuple = [](const planning::RrtWorkWindow& window) {
        return py::make_tuple(window.allowance_s, window.deadline_s);
    };
    py::class_<RrtCoordinator>(module, "RrtCoordinatorState")
        .def(py::init<>())
        .def("admit_fallback", &RrtCoordinator::admitFallback)
        .def("set_request_deadline", &RrtCoordinator::setRequestDeadline)
        .def("mark_submitted", &RrtCoordinator::markSubmitted)
        .def("reject_in_flight", &RrtCoordinator::rejectInFlight)
        .def("search_window", [window_tuple](const RrtCoordinator& state, double requested,
                                             double expiry, double now) {
            return window_tuple(state.searchWindow(requested, expiry, now));
        })
        .def("validation_window", [window_tuple](const RrtCoordinator& state, double requested,
                                                 double expiry, double now) {
            return window_tuple(state.validationWindow(requested, expiry, now));
        })
        .def_readwrite("last_sequence", &RrtCoordinator::last_sequence)
        .def_readwrite("last_started", &RrtCoordinator::last_started_s)
        .def_readwrite("discard_reason", &RrtCoordinator::discard_reason)
        .def_readonly("deadline", &RrtCoordinator::deadline_s)
        .def_readwrite("retry_count", &RrtCoordinator::retry_count);
    module.def("rrt_motion_idle", &planning::rrtMotionIdle);
    module.def("rrt_candidate_context_issue", &planning::rrtCandidateContextIssue);
    module.def("rrt_revalidation_context_issue", &planning::rrtRevalidationContextIssue);
    module.def("rrt_in_flight_context_issue", &planning::rrtInFlightContextIssue);
    using Response = planning::MotionResponse;
    py::enum_<Response>(module, "MotionResponse")
        .value("IGNORE", Response::Ignore)
        .value("AWAIT_FAILURE_REASON", Response::AwaitFailureReason)
        .value("ERROR", Response::Error)
        .value("STOP_ACKNOWLEDGED", Response::StopAcknowledged)
        .value("EXTERNAL_STOP", Response::ExternalStop)
        .value("RELEASED", Response::Released)
        .value("EXECUTION_STARTED", Response::ExecutionStarted)
        .value("EXECUTION_COMPLETED", Response::ExecutionCompleted);
    using Ack = planning::CommandAck;
    py::enum_<Ack>(module, "CommandAck")
        .value("NONE", Ack::None)
        .value("WAITING_FOR_STOP", Ack::WaitingForStop)
        .value("STOP_TIMEOUT", Ack::StopTimeout)
        .value("MOTION_TIMEOUT", Ack::MotionTimeout);
    module.def("classify_motion_response", &planning::classifyMotionResponse);
    bindRuntimeState(module);
    module.def("can_recover_motion_error", &planning::canRecoverMotionError);
    module.def("command_acknowledgement", &planning::commandAcknowledgement);
    using Dispatch = planning::DispatchAction;
    py::enum_<Dispatch>(module, "DispatchAction")
        .value("WAIT_FOR_FEEDBACK", Dispatch::WaitForFeedback)
        .value("WAIT_FOR_OBSTACLES", Dispatch::WaitForObstacles)
        .value("WAIT_FOR_RRT_VISION", Dispatch::WaitForRrtVision)
        .value("RELEASE", Dispatch::Release)
        .value("EXECUTE", Dispatch::Execute);
    module.def("motion_requires_stop", &planning::motionRequiresStop);
    using SearchMotion = planning::SearchMotionContext;
    py::class_<SearchMotion>(module, "SearchMotionContext")
        .def(py::init([](const std::string& status, bool active, bool command_pending, bool owns_stop) {
            return SearchMotion{status, active, command_pending, owns_stop};
        }));
    module.def("graph_search_context_issue", &planning::graphSearchContextIssue);
    module.def("graph_retry_reason", &planning::graphRetryReason);
    module.def("same_obstacle_state",
        [](std::uintptr_t first_model, std::uintptr_t first_data,
           std::uintptr_t second_model, std::uintptr_t second_data) {
            return planning::sameObstacleState(
                *reinterpret_cast<const mjModel*>(first_model), *reinterpret_cast<const mjData*>(first_data),
                *reinterpret_cast<const mjModel*>(second_model), *reinterpret_cast<const mjData*>(second_data));
        });
    using GoalAttempt = planning::GoalAttempt;
    py::enum_<GoalAttempt>(module, "GoalAttempt")
        .value("ACCEPTED", GoalAttempt::Accepted)
        .value("DUPLICATE", GoalAttempt::Duplicate)
        .value("LIMIT", GoalAttempt::Limit);
    using GoalAttempts = planning::GraphGoalAttempts;
    py::class_<GoalAttempts>(module, "GraphGoalAttempts")
        .def(py::init<int>())
        .def("add", &GoalAttempts::add)
        .def_property_readonly("full", &GoalAttempts::full)
        .def_property_readonly("count", &GoalAttempts::count);
    module.def("rrt_admission_issue", &planning::rrtAdmissionIssue);
    module.def("ready_path_status", &planning::readyPathStatus);
    module.def("choose_dispatch_action", &planning::chooseDispatchAction);
    using ManagerAction = planning::RrtManagerAction;
    using WorkerAction = planning::RrtWorkerAction;
    py::enum_<ManagerAction>(module, "RrtManagerAction")
        .value("ACCEPT", ManagerAction::Accept)
        .value("REPAIR", ManagerAction::Repair)
        .value("REVALIDATE", ManagerAction::Revalidate)
        .value("REPLAN", ManagerAction::Replan)
        .value("FAIL", ManagerAction::Fail);
    py::enum_<WorkerAction>(module, "RrtWorkerAction")
        .value("CONTINUE_SEARCH", WorkerAction::ContinueSearch)
        .value("RETRY_VALIDATION", WorkerAction::RetryValidation)
        .value("VALIDATE_CANDIDATE", WorkerAction::ValidateCandidate)
        .value("DELIVER", WorkerAction::Deliver)
        .value("REJECT", WorkerAction::Reject);
    module.def("choose_rrt_manager_action", &planning::chooseRrtManagerAction);
    module.def("choose_rrt_worker_action", &planning::chooseRrtWorkerAction);
    module.def("rrt_feedback_needs_repair", &planning::rrtFeedbackNeedsRepair);
    using Tree = planning::RrtTree;
    py::class_<Tree>(module, "RrtTree")
        .def(py::init<const planning::JointState&, int, bool>())
        .def_readonly("from_start", &Tree::from_start)
        .def_property_readonly("size", &Tree::size)
        .def("point", [](const Tree& tree, int index) {
            const auto& point = tree.point(index);
            return py::array_t<double>(point.size(), point.data());
        })
        .def("append", &Tree::append)
        .def("root_path", &Tree::rootPath)
        .def("active", &Tree::active)
        .def("active_count", &Tree::activeCount)
        .def("certified", &Tree::certified)
        .def("certify", [](Tree& tree, int index, Tree::Revision revision,
                           py::function state_valid, py::function edge_valid,
                           const std::function<bool()>& alive, const std::function<void(int)>& prune,
                           const std::function<void(int)>& certified) {
            return tree.certify(index, revision, bindStateCheck(std::move(state_valid)),
                                bindEdgeCheck(std::move(edge_valid)), alive, prune, certified);
        })
        .def("extend", [](Tree& tree, int parent, const planning::JointState& target,
                          double step_size, bool at_capacity, Tree::Revision revision,
                          const std::function<void()>& node_limit,
                          py::function state_valid, py::function edge_valid) {
            return tree.extend(parent, target, step_size, at_capacity, revision, node_limit,
                               bindStateCheck(std::move(state_valid)), bindEdgeCheck(std::move(edge_valid)));
        })
        .def("nearest", &Tree::nearest)
        .def("nearest_valid", &Tree::nearestValid)
        .def("invalidate_certificates", &Tree::invalidateCertificates);
    using Preparation = planning::SlicePreparation;
    using Session = planning::RrtSession;
    py::enum_<Preparation>(module, "SlicePreparation")
        .value("READY", Preparation::Ready)
        .value("DIRECT", Preparation::Direct)
        .value("INTERRUPTED", Preparation::Interrupted)
        .value("START_INVALID", Preparation::StartInvalid)
        .value("GOAL_INVALID", Preparation::GoalInvalid);
    py::class_<Session, std::shared_ptr<Session>>(module, "RrtSession")
        .def(py::init<const planning::JointState&, const planning::JointState&, int>())
        .def("tree", &Session::tree, py::return_value_policy::reference_internal)
        .def("matches", &Session::matches)
        .def_property_readonly("slices", &Session::slices)
        .def("begin_slice", &Session::beginSlice)
        .def("request_repair", &Session::requestRepair)
        .def("prepare", &Session::prepare)
        .def("run", &Session::run);
    using SessionStore = planning::RrtSessionStore;
    py::class_<SessionStore>(module, "RrtSessionStore")
        .def(py::init<>())
        .def("select", &SessionStore::select)
        .def("open", &SessionStore::open);
    module.def("join_rrt_branches", &planning::joinRrtBranches);
    module.def("backward_sample", &planning::backwardSample);
    module.def("rrt_search_issue", &planning::rrtSearchIssue);
    module.def("joint_path_length", &planning::jointPathLength);
    module.def("certify_rrt_path",
        [](const planning::JointPath& path, py::function state_valid, py::function edge_valid) {
            const auto as_array = [](const planning::JointState& joints) {
                return py::array_t<double>(joints.size(), joints.data());
            };
            return planning::certifyRrtPath(
                path,
                [&](const auto& joints) {
                    return state_valid(as_array(joints)).template cast<bool>();
                },
                [&](const auto& start, const auto& goal) {
                    return edge_valid(as_array(start), as_array(goal)).template cast<bool>();
                });
        });
    module.def("advance_direct_waypoints",
        [](Array path, std::size_t next_waypoint, const planning::JointState& previous,
           const planning::JointState& current, double tolerance_rad) {
            const auto points = path.unchecked<2>();
            if (points.shape(1) != 5) {
                throw std::invalid_argument("Expected five joint angles per waypoint");
            }
            const auto result = planning::advanceDirectWaypoints(
                path.data(), points.shape(0), next_waypoint, previous, current, tolerance_rad);
            return py::make_tuple(result.next_waypoint, result.reason);
        });
    using Progress = planning::OrderedSegmentProgress;
    py::class_<Progress>(module, "OrderedSegmentProgress")
        .def(py::init([](const Array& path, double tolerance, double confirmations,
                         double handoff, double max_step, int waypoint) {
            if (!std::isfinite(confirmations) || std::trunc(confirmations) != confirmations ||
                confirmations < 2 || confirmations > std::numeric_limits<int>::max()) {
                throw std::invalid_argument("Invalid ordered segment progress configuration");
            }
            return Progress(readJointPath(path), tolerance, static_cast<int>(confirmations),
                            handoff, max_step, waypoint);
        }), "path"_a, "corridor_tolerance"_a = .04, "confirmation_samples"_a = 2,
            "handoff_fraction"_a = .9, "max_feedback_step"_a = .05, "next_waypoint"_a = 1)
        .def("synchronize", &Progress::synchronize)
        .def("observe", [](Progress& progress, const Array& previous, const Array& current) {
            if (previous.ndim() != 1 || current.ndim() != 1 ||
                previous.shape(0) != 5 || current.shape(0) != 5) {
                progress.invalidFeedback();
                return;
            }
            planning::JointState previous_joints, current_joints;
            std::copy_n(previous.data(), previous_joints.size(), previous_joints.begin());
            std::copy_n(current.data(), current_joints.size(), current_joints.begin());
            progress.observe(previous_joints, current_joints);
        })
        .def_readonly("next_waypoint", &Progress::next_waypoint)
        .def_readonly("armed", &Progress::armed)
        .def_readonly("confirmed_samples", &Progress::confirmed_samples)
        .def_readwrite("reason", &Progress::reason);
    module.def("execution_progress_report",
        [](const std::optional<planning::JointPath>& path,
           const std::optional<planning::JointState>& current, int next_waypoint, double tolerance) {
            py::dict report("ordered_next_waypoint"_a = next_waypoint,
                            "waypoint_tolerance_rad"_a = tolerance,
                            "nearest_is_progress_evidence"_a = false,
                            "commanded_path_points"_a = (path ? path->size() : 0));
            if (!path || !current) return report;

            const auto geometry = planning::describeExecutionGeometry(*path, *current, next_waypoint);
            report["current_q"] = py::cast(*current);
            if (geometry.ordered_waypoint_error_rad) {
                report["ordered_next_q"] = py::cast((*path)[next_waypoint]);
                report["ordered_next_max_error_rad"] = *geometry.ordered_waypoint_error_rad;
            }
            report["nearest_waypoint_index"] = geometry.nearest_waypoint;
            report["nearest_waypoint_l2_error_rad"] = geometry.waypoint_distance_rad;
            if (geometry.nearest_segment) {
                report["nearest_segment_index"] = geometry.nearest_segment->index;
                report["nearest_segment_fraction"] = geometry.nearest_segment->fraction;
                report["nearest_segment_l2_error_rad"] = geometry.nearest_segment->distance_rad;
            }
            return report;
        });
    module.def("configured_planner", &configuredPlanner);
    module.def("planner_selection",
        [](const py::dict& settings, std::string_view override_mode) {
            return planning::selectPlanner(configuredPlanner(settings), override_mode);
        }, "planning"_a, "rrt_override"_a = "");
    using Fallback = planning::GraphTimeoutFallback;
    py::class_<Fallback>(module, "GraphTimeoutFallback")
        .def_readonly("planner", &Fallback::planner)
        .def_readonly("reason", &Fallback::reason)
        .def_readonly("budget_s", &Fallback::budget_s)
        .def_readonly("accept_late_result", &Fallback::accept_late_result);
    module.def("can_switch_to_dijkstra", &planning::canSwitchToDijkstra);
    module.def("graph_timeout_fallback",
        [](const py::dict& settings, std::optional<std::string_view> graph_algorithm,
           bool using_dijkstra, bool dijkstra_available, bool rrt_available) {
            return planning::graphTimeoutFallback(
                graph_algorithm, using_dijkstra, dijkstra_available, rrt_available,
                settings.attr("get")("fallback_on_timeout", false).cast<bool>(),
                [&](std::string_view key) {
                    return settings[py::str(key.data(), key.size())].cast<double>();
                });
        });
    using Cache = planning::RoadmapCollisionCache;
    py::class_<Cache, std::shared_ptr<Cache>>(module, "RoadmapCollisionCache")
        .def(py::init<>())
        .def_property_readonly("revision", &Cache::revision)
        .def("begin_request", &Cache::beginRequest)
        .def("state_valid", &Cache::stateValid)
        .def("edge_valid", &Cache::edgeValid)
        .def("may_use_candidate", &Cache::mayUseCandidate)
        .def("has_rejected_edge", &Cache::hasRejectedEdge);
    using Graph = planning::JointGraph;
    py::class_<Graph, std::shared_ptr<Graph>>(module, "JointGraph")
        .def(py::init<planning::JointPath, const std::vector<std::array<int, 2>>&,
                      const std::vector<double>&>())
        .def("neighbors", &Graph::neighbors)
        .def("nearby", &Graph::nearby)
        .def("local_neighbors", &Graph::localNeighbors);
    using GraphStep = planning::GraphStep;
    py::enum_<GraphStep>(module, "GraphStep")
        .value("CONTINUE", GraphStep::Continue)
        .value("COMPLETE", GraphStep::Complete)
        .value("ERROR", GraphStep::Error);
    using Scheduler = planning::GraphSliceScheduler;
    py::class_<Scheduler>(module, "GraphSliceScheduler")
        .def(py::init<>())
        .def("advance", &Scheduler::advance)
        .def_property_readonly("last_slice_ms", [](const Scheduler& scheduler) {
            return scheduler.statistics().last_slice_ms;
        })
        .def("statistics", [](const Scheduler& scheduler) {
            const auto& stats = scheduler.statistics();
            return py::dict("slices"_a=stats.slices,
                            "last_slice_operations"_a=stats.last_slice_operations,
                            "operations_total"_a=stats.operations_total,
                            "time_budget_yields"_a=stats.time_budget_yields,
                            "operation_limit_yields"_a=stats.operation_limit_yields,
                            "last_slice_ms"_a=stats.last_slice_ms, "max_slice_ms"_a=stats.max_slice_ms,
                            "work_ms"_a=stats.work_ms, "last_yield_reason"_a=stats.last_yield_reason);
        });
    using Algorithm = planning::GraphAlgorithm;
    py::enum_<Algorithm>(module, "GraphAlgorithm")
        .value("ASTAR", Algorithm::AStar)
        .value("DIJKSTRA", Algorithm::Dijkstra);
    using Route = planning::RoadmapRoute;
    py::class_<Route>(module, "RoadmapRoute")
        .def(py::init([](const Graph& graph, Cache& cache, const planning::JointState& start,
                         const planning::JointState& goal, Algorithm algorithm, double max_delta,
                         int connections, int local_connections, std::function<Cache::Revision()> revision,
                         std::function<bool()> ready, py::function state_check, py::function edge_check,
                         Route::Log log) {
            auto as_array = [](const planning::JointState& q) {
                return py::array_t<double>(q.size(), q.data());
            };
            return std::make_unique<Route>(
                graph, cache, start, goal, algorithm, max_delta, connections, local_connections,
                std::move(revision), std::move(ready),
                [state_check, as_array](const auto& q) {
                    return state_check(as_array(q)).template cast<bool>();
                },
                [edge_check, as_array](const auto& from, const auto& to) {
                    return edge_check(as_array(from), as_array(to)).template cast<bool>();
                }, std::move(log));
        }), py::keep_alive<1, 2>(), py::keep_alive<1, 3>())
        .def("advance", &Route::advance)
        .def_property_readonly("path", &Route::path)
        .def_property_readonly("used_local_connections", &Route::usedLocalConnections)
        .def_property_readonly("candidate_count", &Route::candidateCount);
    bindHumanCollision(module);
    bindRrtWorker(module);
    bindRrtCoordinator(module);
    bindClearanceSelection(module);
    bindRoadmapPlanner(module);
    bindPlanningCycle(module);
    bindNativeRuntime(module);
    bindGoalSearch(module);
    bindCollisionScenes(module);
    bindPathValidation(module);
    module.def("prepare_execution_path",
        [](py::object path, double max_segment_delta, const std::function<bool()>& human_data_ready,
           py::function is_path_valid) {
            if (!human_data_ready()) throw std::invalid_argument("Human Vision data unavailable");
            auto array = Array::ensure(path);
            if (!array) throw std::invalid_argument("Invalid execution path");
            auto prepared = interpolate(array, max_segment_delta);
            if (!is_path_valid(prepared).cast<bool>()) {
                throw std::invalid_argument("Execution path failed collision validation");
            }
            return prepared;
        }, "path"_a, "max_segment_delta"_a, py::kw_only(),
        "human_data_ready"_a, "is_path_valid"_a);
}
