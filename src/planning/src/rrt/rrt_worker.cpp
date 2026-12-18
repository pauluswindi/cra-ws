#include "planning/rrt/rrt_worker.hh"
#include "planning/path/path_validation.hh"

#include <chrono>
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <map>

namespace planning {

RrtWorker::~RrtWorker() {
    cancel();
    if (result_.valid()) result_.wait();
}

void RrtWorker::cancel() {
    cancelled_.store(true);
}

bool RrtWorker::running() const {
    return result_.valid() &&
           result_.wait_for(std::chrono::seconds(0)) != std::future_status::ready;
}

void RrtWorker::submit(std::unique_ptr<CollisionContext> scene, RrtWorkerRequest request) {
    if (result_.valid()) throw std::logic_error("Drain the previous RRT job before submission");
    if (!scene || !std::isfinite(request.step_size_rad) || request.step_size_rad <= 0 ||
        request.max_iterations < 1 || request.max_nodes < 2 ||
        request.max_extend_steps < 0 || request.max_connect_steps < 0 ||
        !std::isfinite(request.deadline_s) ||
        request.max_visible_nodes < 2 || request.max_visible_nodes > 1024 ||
        request.max_visible_events < 2 || request.max_visible_events > 4096 ||
        !std::isfinite(request.publish_rate_hz) || request.publish_rate_hz <= 0 ||
        request.publish_rate_hz > 20.) {
        throw std::invalid_argument("Invalid native RRT request");
    }
    if (request.use_preference &&
        (!std::isfinite(request.selection_budget_s) || request.selection_budget_s <= 0. ||
         !std::isfinite(request.total_deadline_s) ||
         !std::isfinite(request.preference.preferred_clearance_m) ||
         request.preference.preferred_clearance_m < scene->humanMargin() ||
         !std::isfinite(request.preference.search_budget_s) || request.preference.search_budget_s <= 0.)) {
        throw std::invalid_argument("Invalid RRT preference budget or clearance");
    }
    const auto& arm = scene->arm();
    for (const auto& joints : request.validation_only ? JointPath{request.start}
                                                     : JointPath{request.start, request.goal}) {
        for (std::size_t joint = 0; joint < joints.size(); ++joint) {
            if (!std::isfinite(joints[joint]) || joints[joint] < arm.lower[joint] ||
                joints[joint] > arm.upper[joint]) {
                throw std::invalid_argument("RRT endpoint outside sampling bounds");
            }
        }
    }
    cancelled_.store(false);
    {
        std::lock_guard<std::mutex> lock(progress_mutex_);
        progress_.reset();
    }
    last_progress_s_ = -std::numeric_limits<double>::infinity();
    result_ = std::async(std::launch::async, [this, scene = std::move(scene), request] {
        try {
            auto result = search(*scene, request);
            if (!request.validation_only && request.use_preference && result.reason == "NONE") {
                improveClearance(*scene, request, result);
            }
            if (!request.validation_only && request.persistent &&
                result.reason == "TIME_BUDGET_EXHAUSTED") {
                result.reason = "SEARCH_PAUSED";
            }
            if (!request.validation_only && request.visualize) {
                try {
                    projectResult(*scene, request, result);
                } catch (const std::exception& error) {
                    result.visualization_error = error.what();
                }
            }
            return result;
        } catch (const std::exception&) {
            return RrtWorkerResult{{}, request.validation_only ? "VALIDATION_FAILED"
                                                              : "COLLISION_CHECK_ERROR",
                                   scene->revision()};
        }
    });
}

std::optional<RrtWorkerResult> RrtWorker::poll() {
    if (!result_.valid() || running()) return std::nullopt;
    return result_.get();
}

std::optional<RrtWorkerProgress> RrtWorker::progress() {
    std::lock_guard<std::mutex> lock(progress_mutex_);
    auto latest = std::move(progress_);
    progress_.reset();
    return latest;
}

void RrtWorker::publishProgress(const RrtWorkerRequest& request, std::int64_t revision) {
    if (!request.visualize || !request.live_progress || !session_) return;
    const double now_s = monotonicSeconds();
    if (now_s - last_progress_s_ < 1. / request.publish_rate_hz) return;
    RrtWorkerProgress packet;
    for (int side = 0; side < 2; ++side) {
        const auto& tree = session_->tree(side);
        const int count = std::min(tree.size(), request.max_visible_nodes);
        packet.omitted_nodes += tree.size() - count;
        for (int node = 0; node < count; ++node) {
            packet.trees[side].push_back({tree.point(node), tree.parent(node), tree.active(node),
                                         tree.certified(node) == revision, trace_.nodeEvent(side, node)});
        }
    }
    packet.events = trace_.events();
    packet.omitted_events = trace_.omittedEvents();
    // Replace the pending snapshot. The worker never waits for an RViz consumer.
    std::unique_lock<std::mutex> lock(progress_mutex_, std::try_to_lock);
    if (lock.owns_lock()) {
        progress_ = std::move(packet);
        last_progress_s_ = now_s;
    }
}

RrtWorkerResult RrtWorker::search(
    CollisionContext& scene, const RrtWorkerRequest& request,
    const std::function<bool()>& stop_requested
) {
    RrtWorkerResult result{{}, "SEARCHING", scene.revision()};
    std::string last_check_reason;
    int iteration = 0;
    const auto event = [&](RrtTraceEvent record) {
        trace_.record(std::move(record));
    };
    const auto alive = [&] {
        if (result.reason != "SEARCHING") return false;
        if (cancelled_.load() || (stop_requested && stop_requested())) result.reason = "CANCELLED";
        else if (!scene.ready()) result.reason = "HUMAN_VISION_UNKNOWN";
        else if (monotonicSeconds() >= request.deadline_s) result.reason = "TIME_BUDGET_EXHAUSTED";
        return result.reason == "SEARCHING";
    };
    const auto valid_state = [&](const JointState& joints) {
        if (!alive()) return false;
        const auto issue = scene.state(joints).issue;
        const bool valid = issue == StateIssue::None;
        switch (issue) {
            case StateIssue::None: last_check_reason.clear(); break;
            case StateIssue::HumanDataUnknown: last_check_reason = "HUMAN_DATA_UNKNOWN"; break;
            case StateIssue::InvalidJoints: last_check_reason = "INVALID_JOINTS"; break;
            case StateIssue::Contact: last_check_reason = "MUJOCO_CONTACT"; break;
            case StateIssue::HumanNear: last_check_reason = "HUMAN_COLLISION"; break;
            case StateIssue::HumanGeometryUnknown: last_check_reason = "HUMAN_GEOMETRY_UNKNOWN"; break;
        }
        return alive() && valid;
    };
    const auto valid_edge = [&](const JointState& start, const JointState& goal) {
        if (!alive()) return false;
        const auto certificate = checkEdge(
            start, goal, scene.maxJointStep(), valid_state,
            [&] { return scene.revision() == result.scene_revision; });
        return alive() && certificate.status == EdgeCheck::Status::Clear;
    };
    const auto reject = [&](const char* reason) {
        if (alive()) result.reason = reason;
        return result;
    };
    if (request.validation_only) {
        auto path = request.candidate;
        if (path.empty()) return reject("VALIDATION_FAILED");
        path.front() = request.start;
        path = interpolateExecutionPath(path, request.max_segment_delta_rad);
        for (std::size_t index = 0; index < path.size(); ++index) {
            if (!valid_state(path[index])) {
                result.rejected_waypoint = index;
                return reject("VALIDATION_FAILED");
            }
        }
        for (std::size_t index = 1; index < path.size(); ++index) {
            if (!valid_edge(path[index - 1], path[index])) {
                result.rejected_edge = index - 1;
                return reject("VALIDATION_FAILED");
            }
        }
        if (alive()) {
            result.path = std::move(path);
            result.reason = "NONE";
        }
        return result;
    }
    if (!request.persistent) sessions_.clear();
    if (!request.persistent || sessions_.select(request.attempt, request.target_generation) || !session_) {
        session_ = request.persistent ? sessions_.open(request.start, request.goal, request.max_nodes)
                                     : std::make_shared<RrtSession>(request.start, request.goal, request.max_nodes);
        random_.seed(request.seed);
        node_count_ = 2;
        trace_.reset(request.max_visible_events);
        event({"SEARCH_STARTED"});
        trace_.accepted(0, 0, -1, request.start, 0);
        trace_.accepted(1, 0, -1, request.goal, 0);
    } else {
        event({"SEARCH_RESUMED"});
    }
    if (!session_->matches(request.start, request.goal)) return reject("SESSION_CONTEXT_CHANGED");
    publishProgress(request, result.scene_revision);
    if (!valid_state(request.start)) return reject("START_INVALID");
    if (!valid_state(request.goal)) return reject("GOAL_INVALID");

    const auto accept = [&](JointPath path) {
        const auto failed = certifyRrtPath(path, valid_state, valid_edge);
        if (failed) return reject("PATH_INVALID");
        if (alive()) {
            result.path = std::move(path);
            result.reason = "NONE";
        }
        return result;
    };
    if (request.direct_connection && valid_edge(request.start, request.goal)) {
        event({"DIRECT_CONNECTION"});
        return accept({request.start, request.goal});
    }
    if (!alive()) return result;

    session_->beginSlice();
    session_->setMaxConnectSteps(request.max_connect_steps);
    if (request.repair) session_->requestRepair();
    const std::array<RrtTree*, 2> trees{&session_->tree(0), &session_->tree(1)};
    const auto branch_valid = [&](int side, int node) {
        return trees[side]->certify(node, result.scene_revision, valid_state, valid_edge,
                                    alive, [&](int pruned) {
                                        RrtTraceEvent record{"SUBTREE_DISABLED", side, iteration};
                                        record.node = pruned;
                                        event(std::move(record));
                                    }, [](int) {});
    };
    const auto preparation = session_->prepare(
        branch_valid, alive,
        [&] { return request.direct_connection && valid_edge(request.start, request.goal); });
    if (preparation == SlicePreparation::Direct) return accept({request.start, request.goal});
    if (preparation == SlicePreparation::StartInvalid) return reject("START_INVALID");
    if (preparation == SlicePreparation::GoalInvalid) return reject("GOAL_INVALID");
    if (preparation == SlicePreparation::Interrupted) {
        if (request.persistent && result.reason == "TIME_BUDGET_EXHAUSTED") result.reason = "SEARCH_PAUSED";
        return result;
    }
    const auto extend = [&](int tree_index, const JointState& target) {
        auto& tree = *trees[tree_index];
        if (!alive()) return std::make_pair(ExtensionStatus::Trapped, -1);
        const auto nearest = tree.nearestValid(target, alive,
                                               [&](int node) { return branch_valid(tree_index, node); });
        if (!nearest) return std::make_pair(ExtensionStatus::Trapped, -1);
        const int parent = *nearest;
        event({"NEAREST_SELECTED", tree_index, iteration, parent, -1, tree.point(parent)});
        const auto rejected = [&](const JointState& candidate, const std::string& check) {
            RrtTraceEvent record{"EXTEND_REJECTED", tree_index, iteration, -1, parent,
                                 candidate, tree.point(parent)};
            record.reason = result.reason == "SEARCHING" ? last_check_reason : result.reason;
            record.check = check;
            event(std::move(record));
        };
        const auto [status, node] = tree.extend(
            parent, target, request.step_size_rad, node_count_ >= request.max_nodes,
            result.scene_revision, [&] { result.reason = "NODE_LIMIT"; },
            [&](const JointState& candidate) {
                if (valid_state(candidate)) return true;
                rejected(candidate, "state");
                return false;
            },
            [&](const JointState& a, const JointState& b) {
                if (valid_edge(a, b)) return true;
                rejected(tree.from_start ? b : a, "edge");
                return false;
            });
        if (node && *node != parent) {
            ++node_count_;
            trace_.accepted(tree_index, *node, parent, tree.point(*node), iteration);
        }
        publishProgress(request, result.scene_revision);
        return std::make_pair(status, node.value_or(-1));
    };
    const auto grow_toward = [&](int tree_index, const JointState& target) {
        int last = -1;
        for (int steps = 0; request.max_extend_steps == 0 || steps < request.max_extend_steps; ++steps) {
            const auto [status, node] = extend(tree_index, target);
            if (node >= 0) last = node;
            if (status != ExtensionStatus::Advanced) break;
        }
        return last;
    };
    const auto connected = session_->run(
        request.max_iterations, alive,
        [&](int tree_index, int current_iteration) {
            iteration = current_iteration;
            JointState sample;
            if (request.backward_first && tree_index == 0 && iteration == 1) {
                const auto backward = backwardSample(
                    request.start, request.goal, scene.arm().lower, scene.arm().upper,
                    request.step_size_rad,
                    [&](const JointState& q) { return scene.project(q, request.projection_body); }, alive);
                if (backward) {
                    RrtTraceEvent record{"SAMPLE_GENERATED", tree_index, iteration, -1, -1, backward->first};
                    record.sample_kind = "backward";
                    event(std::move(record));
                    return grow_toward(tree_index, backward->first);
                }
            }
            for (std::size_t joint = 0; joint < sample.size(); ++joint) {
                sample[joint] = std::uniform_real_distribution<double>(
                    scene.arm().lower[joint], scene.arm().upper[joint])(random_);
            }
            RrtTraceEvent record{"SAMPLE_GENERATED", tree_index, iteration, -1, -1, sample};
            record.sample_kind = "uniform";
            event(std::move(record));
            return grow_toward(tree_index, sample);
        },
        [&](int tree_index, int node, bool first) {
            const auto& target = trees[1 - tree_index]->point(node);
            if (first) event({"CONNECT_STARTED", tree_index, iteration, -1, -1, target});
            const auto extension = extend(tree_index, target);
            if (extension.second >= 0) {
                event({extension.first == ExtensionStatus::Reached ? "CONNECT_REACHED" : "CONNECT_ADVANCED",
                       tree_index, iteration, extension.second, -1, trees[tree_index]->point(extension.second)});
            }
            return extension;
        });
    result.slices = session_->slices();
    result.active_nodes = trees[0]->activeCount() + trees[1]->activeCount();
    if (connected) {
        return accept(joinRrtBranches(*trees[0], connected->first, *trees[1], connected->second));
    }
    result = reject("ITERATION_LIMIT");
    if (request.persistent && result.reason == "TIME_BUDGET_EXHAUSTED") result.reason = "SEARCH_PAUSED";
    return result;
}

void RrtWorker::improveClearance(
    CollisionContext& scene, const RrtWorkerRequest& request, RrtWorkerResult& result
) {
    const double deadline_s = std::min(request.total_deadline_s,
                                       monotonicSeconds() + request.selection_budget_s);
    const auto interruption = [&]() -> std::string {
        if (cancelled_.load()) return "CANCELLED";
        if (!scene.humanChecksEnabled() || !scene.ready()) return "HUMAN_VISION_UNKNOWN";
        if (scene.revision() != result.scene_revision) return "ENVIRONMENT_CHANGED";
        if (monotonicSeconds() >= deadline_s) return "TIME_BUDGET_EXHAUSTED";
        return {};
    };
    auto settings = request.preference;
    settings.sample_step_rad = std::min(settings.sample_step_rad, scene.maxJointStep());
    result.preference = selectClearancePath(
        result.path, settings, scene.humanMargin(), interruption,
        [&] { return deadline_s - monotonicSeconds(); },
        [&](const JointState& start, const JointState& goal) {
            return checkEdge(start, goal, scene.maxJointStep(),
                [&](const JointState& point) {
                    return interruption().empty() && scene.state(point).issue == StateIssue::None;
                }, [&] { return interruption().empty(); }).status == EdgeCheck::Status::Clear;
        },
        [&](const JointState& point) -> std::optional<double> {
            if (!interruption().empty()) return std::nullopt;
            const auto certificate = scene.state(point, true);
            if (certificate.issue != StateIssue::None) return std::nullopt;
            return certificate.human_clearance_m;
        },
        [&](double preferred_m, double allowance_s) {
            auto guided_scene = scene.withClearancePreference(preferred_m, settings.sample_step_rad);
            auto candidate_request = request;
            candidate_request.persistent = false;
            candidate_request.repair = false;
            candidate_request.use_preference = false;
            candidate_request.visualize = false;
            candidate_request.backward_first = false;
            // A separate tree preserves the baseline session and its RViz trace.
            candidate_request.step_size_rad = .15;
            candidate_request.deadline_s = std::min(deadline_s, monotonicSeconds() + allowance_s);
            RrtWorker candidate_worker;
            auto candidate = candidate_worker.search(*guided_scene, candidate_request,
                                                      [&] { return cancelled_.load(); });
            return ClearanceCandidate{std::move(candidate.path), std::move(candidate.reason)};
        });
    result.reason = result.preference->reason;
    result.path = result.preference->path;
    // The selected path is returned once, without retaining a second full copy.
    result.preference->path.clear();
}

void RrtWorker::projectResult(CollisionContext& scene, const RrtWorkerRequest& request,
                               RrtWorkerResult& result) {
    std::map<JointState, Point3> positions;
    const auto project = [&](const JointState& q) {
        const auto found = positions.find(q);
        if (found != positions.end()) return found->second;
        const auto xyz = scene.project(q, request.projection_body);
        positions.emplace(q, xyz);
        return xyz;
    };
    if (session_ && session_->matches(request.start, request.goal)) {
        for (int side = 0; side < 2; ++side) {
            const auto& tree = session_->tree(side);
            const int count = std::min(tree.size(), request.max_visible_nodes);
            result.omitted_nodes += tree.size() - count;
            for (int node = 0; node < count; ++node) {
                result.trees[side].push_back({
                    project(tree.point(node)), tree.parent(node),
                    tree.active(node), tree.certified(node) == result.scene_revision,
                    trace_.nodeEvent(side, node)});
            }
        }
    } else {
        result.trees[0].push_back({project(request.start), -1, true, true, 0});
        result.trees[1].push_back({project(request.goal), -1, true, true, 0});
    }
    for (const auto& record : trace_.events()) {
        RrtProjectedEvent projected{record, std::nullopt, std::nullopt};
        if (record.joints) projected.xyz = project(*record.joints);
        if (record.parent_joints) projected.parent_xyz = project(*record.parent_joints);
        result.events.push_back(std::move(projected));
    }
    result.omitted_events = trace_.omittedEvents();
    for (const auto& q : result.path) {
        result.projected_path.push_back(project(q));
    }
}

}  // namespace planning
