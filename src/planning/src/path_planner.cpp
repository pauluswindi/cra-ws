#include "planning/path_planner.hh"

#include <algorithm>
#include <cmath>
#include <numeric>
#include <stdexcept>

namespace planning {
namespace {

double distanceSquared(const JointState& a, const JointState& b) {
    double distance = 0.;
    for (std::size_t joint = 0; joint < a.size(); ++joint) {
        const double delta = a[joint] - b[joint];
        distance += delta * delta;
    }
    return distance;
}

bool withinConnectorRange(const JointState& a, const JointState& b, double max_delta_rad) {
    for (std::size_t joint = 0; joint < a.size(); ++joint) {
        if (std::abs(a[joint] - b[joint]) > max_delta_rad) return false;
    }
    return true;
}

}  // namespace

PathPlanner::PathPlanner(
    std::shared_ptr<const JointGraph> graph, std::shared_ptr<RoadmapCollisionCache> cache,
    std::unique_ptr<CollisionContext> scene, JointState start, JointState goal,
    PathPlannerSettings settings, RoadmapRoute::Log log
) : graph_(std::move(graph)), cache_(std::move(cache)), scene_(std::move(scene)),
    start_(start), goal_(goal), settings_(settings), log_(std::move(log)),
    revision_(scene_ ? scene_->revision() : 0) {
    if (!graph_ || !cache_ || !scene_ || !std::isfinite(settings_.max_joint_delta_rad) ||
        settings_.max_joint_delta_rad <= 0. || settings_.connection_count < 1 ||
        settings_.local_connection_count < 1 || settings_.max_intermediate_attempts < 1) {
        throw std::invalid_argument("Invalid path planning request");
    }
    for (const auto& joints : {start_, goal_}) {
        for (double joint : joints) {
            if (!std::isfinite(joint)) throw std::invalid_argument("Nonfinite path endpoint");
        }
    }
    if (!log_) log_ = [](const std::string&) {};
}

bool PathPlanner::done() const { return stage_ == Stage::Done; }

void PathPlanner::finish(const std::string& reason) {
    reason_ = reason;
    stage_ = Stage::Done;
    if (reason != "NONE") path_.reset();
}

bool PathPlanner::sceneReady() {
    if (scene_->revision() != revision_) {
        finish("ENVIRONMENT_CHANGED");
    } else if (!scene_->ready()) {
        finish("HUMAN_VISION_UNKNOWN");
    }
    return !done();
}

bool PathPlanner::stateValid(const JointState& point) {
    return sceneReady() && scene_->state(point).issue == StateIssue::None && sceneReady();
}

bool PathPlanner::edgeValid(const JointState& start, const JointState& goal) {
    if (!sceneReady()) return false;
    const auto edge = scene_->edge(start, goal);
    return sceneReady() && edge.status == EdgeCheck::Status::Clear;
}

void PathPlanner::beginRoute(const JointState& start) {
    route_ = std::make_unique<RoadmapRoute>(
        *graph_, *cache_, start, goal_, settings_.algorithm, settings_.max_joint_delta_rad,
        settings_.connection_count, settings_.local_connection_count,
        [this] { return scene_->revision(); }, [this] { return scene_->ready(); },
        [this](const JointState& q) { return stateValid(q); },
        [this](const JointState& a, const JointState& b) { return edgeValid(a, b); }, log_);
    stage_ = Stage::Route;
}

void PathPlanner::beginAlternatives() {
    alternative_ = true;
    intermediates_.resize(graph_->size());
    std::iota(intermediates_.begin(), intermediates_.end(), 0);
    std::stable_sort(intermediates_.begin(), intermediates_.end(), [&](int a, int b) {
        return distanceSquared(graph_->configuration(a), start_) <
               distanceSquared(graph_->configuration(b), start_);
    });
    stage_ = Stage::Intermediate;
}

void PathPlanner::beginCertification(JointPath candidate) {
    candidate_ = std::move(candidate);
    certificate_.emplace(static_cast<int>(candidate_.size()));
    stage_ = Stage::Certify;
}

bool PathPlanner::advance() {
    if (done() || !sceneReady()) return done();
    switch (stage_) {
        case Stage::Start:
            if (stateValid(start_)) stage_ = Stage::Goal;
            else if (!done()) finish("START_INVALID");
            break;
        case Stage::Goal:
            if (stateValid(goal_)) beginRoute(start_);
            else if (!done()) finish("GOAL_INVALID");
            break;
        case Stage::Route: {
            if (!route_->advance()) break;
            candidate_count_ += route_->candidateCount();
            used_local_connections_ = used_local_connections_ || route_->usedLocalConnections();
            const auto path = route_->path();
            route_.reset();
            if (!sceneReady()) break;
            if (path) {
                auto candidate = *path;
                if (alternative_) candidate.insert(candidate.begin(), start_);
                beginCertification(std::move(candidate));
            } else if (!alternative_) {
                beginAlternatives();
            } else {
                stage_ = Stage::Intermediate;
            }
            break;
        }
        case Stage::Intermediate:
            if (intermediate_attempts_ >= settings_.max_intermediate_attempts ||
                next_intermediate_ >= intermediates_.size()) {
                finish("NO_GRAPH_PATH");
                break;
            }
            intermediate_ = intermediates_[next_intermediate_++];
            if (withinConnectorRange(graph_->configuration(intermediate_), start_,
                                     settings_.max_joint_delta_rad) &&
                stateValid(graph_->configuration(intermediate_))) {
                stage_ = Stage::Connector;
            }
            break;
        case Stage::Connector:
            if (edgeValid(start_, graph_->configuration(intermediate_))) {
                ++intermediate_attempts_;
                beginRoute(graph_->configuration(intermediate_));
            } else if (!done()) {
                stage_ = Stage::Intermediate;
            }
            break;
        case Stage::Certify: {
            const auto valid = certificate_->advance(
                [this] { return sceneReady(); },
                [this](int index) { return stateValid(candidate_[index]); },
                [this](int index) { return edgeValid(candidate_[index], candidate_[index + 1]); },
                [this] { return sceneReady(); });
            if (!valid || done()) break;
            if (*valid) {
                path_ = std::move(candidate_);
                finish("NONE");
            } else if (alternative_) {
                stage_ = Stage::Intermediate;
            } else {
                finish("PATH_INVALID");
            }
            break;
        }
        case Stage::Done:
            break;
    }
    return done();
}

}  // namespace planning
