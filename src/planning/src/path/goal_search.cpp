#include "planning/path/goal_search.hh"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace planning {
namespace {

std::string issueName(StateIssue issue) {
    switch (issue) {
        case StateIssue::None: return "VALID";
        case StateIssue::HumanDataUnknown: return "HUMAN_DATA_UNKNOWN";
        case StateIssue::InvalidJoints: return "INVALID_JOINTS";
        case StateIssue::Contact: return "MUJOCO_CONTACT";
        case StateIssue::HumanNear: return "HUMAN_COLLISION";
        case StateIssue::HumanGeometryUnknown: return "HUMAN_GEOMETRY_UNKNOWN";
    }
    return "UNKNOWN_REJECTION";
}

GoalJoints eigenJoints(const JointState& q) { return Eigen::Map<const GoalJoints>(q.data()); }

}  // namespace

GoalSearch::GoalSearch(
    std::shared_ptr<const GoalDataset> dataset, GoalSelectionState& state,
    std::unique_ptr<CollisionContext> scene, Eigen::Vector3d target,
    double tolerance_m, double clearance_m, GoalSearchSettings settings,
    std::optional<JointState> seed
) : dataset_(std::move(dataset)), state_(state), scene_(std::move(scene)), target_(target),
    tolerance_m_(tolerance_m), clearance_m_(clearance_m), settings_(std::move(settings)),
    seed_(seed), revision_(scene_ ? scene_->revision() : 0) {
    if (!dataset_ || !scene_ || dataset_->joints.rows() != dataset_->tool_positions_m.rows() ||
        settings_.clearance_candidates < 1 || settings_.clearance_candidates > 16 ||
        settings_.max_seeds < 1 || settings_.max_seeds > 32 ||
        settings_.max_iterations < 1 || settings_.max_iterations > 500 ||
        !std::isfinite(settings_.preferred_clearance_m) || settings_.preferred_clearance_m < 0. ||
        !std::isfinite(settings_.time_budget_ms) || settings_.time_budget_ms <= 0. ||
        !std::isfinite(settings_.retry_interval_s) || settings_.retry_interval_s <= 0. ||
        !std::isfinite(settings_.position_tolerance_m) || settings_.position_tolerance_m <= 0. ||
        !std::isfinite(settings_.damping) || settings_.damping <= 0. ||
        !std::isfinite(settings_.step_size) || settings_.step_size <= 0. ||
        !std::isfinite(settings_.max_joint_step_rad) || settings_.max_joint_step_rad <= 0.) {
        throw std::invalid_argument("Invalid goal search request");
    }
    state_.begin(target_, tolerance_m_, clearance_m_);
    window_ = selectGoalWindow(dataset_->tool_positions_m, target_, clearance_m_, tolerance_m_);
    report_.window_candidates = static_cast<int>(window_.size());
}

JointState GoalSearch::graphJoints(int index) const {
    JointState joints;
    for (int i = 0; i < 5; ++i) joints[i] = dataset_->joints(index, i);
    return joints;
}

bool GoalSearch::alive() {
    if (done()) return false;
    if (!scene_->ready()) {
        report_.reason = "DATA_NOT_READY";
        close();
    } else if (scene_->revision() != revision_) {
        report_.reason = "ENVIRONMENT_CHANGED";
        close();
    }
    return !done();
}

bool GoalSearch::ikReady() const {
    return !settings_.require_human ||
           (scene_->humanChecksEnabled() && scene_->ready()) ||
           (!settings_.observation_has_capsules && settings_.empty_until_s &&
            monotonicSeconds() < *settings_.empty_until_s);
}

bool GoalSearch::ikAlive() {
    return alive() && ikReady() && monotonicSeconds() < ik_deadline_s_;
}

bool GoalSearch::valid(const JointState& joints, const std::string& source) {
    ++report_.checked;
    const auto certificate = scene_->state(joints);
    if (certificate.issue == StateIssue::None) {
        if (source == "graph") ++report_.valid_graph;
        else if (source == "ik") ++report_.valid_ik;
        else ++report_.valid_retained;
        return true;
    }
    const auto reason = issueName(certificate.issue);
    ++report_.rejected[reason];
    if (report_.examples.size() < 3) {
        report_.examples.push_back({source, reason, certificate.human_clearance_m, certificate.contact, certificate.human_robot_geom});
    }
    return false;
}

bool GoalSearch::inWindow(const JointState& joints) {
    const auto position = scene_->project(joints, settings_.body_name);
    const double distance_m = (Eigen::Vector3d(position[0], position[1], position[2]) - target_).norm();
    return clearance_m_ <= distance_m && distance_m <= tolerance_m_;
}

void GoalSearch::finishGraph() {
    std::vector<std::string> reasons;
    for (const auto& [reason, count] : report_.rejected) reasons.push_back(reason);
    report_.reason = classifyGraphGoalRejections(!window_.empty(), reasons);
    report_.graph_outcome = report_.reason;
    if (!settings_.ik_enabled) {
        close();
    } else if (!ikReady()) {
        report_.reason = "IK_INPUT_NOT_READY";
        close();
    } else {
        stage_ = Stage::CachedIk;
    }
}

void GoalSearch::finishIk() {
    if (!ik_started_ || ik_finished_) return;
    state_.finishIk(report_.ik_attempts);
    report_.ik_elapsed_ms = std::round((monotonicSeconds() - ik_began_s_) * 1e6) / 1e3;
    ik_finished_ = true;
}

void GoalSearch::close() {
    finishIk();
    ik_.reset();
    stage_ = Stage::Done;
}

std::optional<JointState> GoalSearch::advance() {
    if (!alive()) return std::nullopt;
    switch (stage_) {
        case Stage::Retained:
            stage_ = Stage::Pool;
            if (settings_.retain_valid_goal && state_.last_goal &&
                valid(*state_.last_goal, "retained") && inWindow(*state_.last_goal)) {
                retained_ = state_.last_goal;
                report_.reason = "RETAINED_GOAL";
                report_.source = state_.last_source ? std::string(*state_.last_source) : "";
                return retained_;
            }
            break;
        case Stage::Pool:
            if (window_index_ < window_.size()) {
                const auto [index, distance_m] = window_[window_index_++];
                const auto joints = graphJoints(index);
                if (retained_ && joints == *retained_) break;
                // Use the clearance from this exact certificate, without a second FK.
                ++report_.checked;
                const auto certificate = scene_->state(joints);
                if (certificate.issue == StateIssue::None) {
                    ++report_.valid_graph;
                    pool_.emplace_back(index, distance_m,
                        certificate.human_clearance_m.value_or(settings_.preferred_clearance_m));
                } else {
                    const auto reason = issueName(certificate.issue);
                    ++report_.rejected[reason];
                    if (report_.examples.size() < 3) report_.examples.push_back(
                        {"graph", reason, certificate.human_clearance_m, certificate.contact, certificate.human_robot_geom});
                }
            }
            if (pool_.size() >= static_cast<std::size_t>(settings_.clearance_candidates) ||
                window_index_ == window_.size()) {
                if (!pool_.empty()) {
                    ranked_ = rankGraphGoals(pool_, settings_.preferred_clearance_m);
                    report_.reason = "GRAPH_GOAL_SELECTED";
                    report_.graph_outcome = "VALID";
                    report_.source = "GRAPH";
                    stage_ = Stage::Ranked;
                } else if (retained_) {
                    close();
                } else {
                    finishGraph();
                }
            }
            break;
        case Stage::Ranked:
            if (ranked_index_ < ranked_.size()) return graphJoints(ranked_[ranked_index_++]);
            stage_ = Stage::Remaining;
            break;
        case Stage::Remaining:
            if (window_index_ >= window_.size()) {
                close();
            } else {
                const auto joints = graphJoints(window_[window_index_++].first);
                if ((!retained_ || joints != *retained_) && valid(joints, "graph")) return joints;
            }
            break;
        case Stage::CachedIk:
            if (cached_index_ < state_.cached_ik.size()) {
                const auto joints = state_.cached_ik[cached_index_++];
                if (valid(joints, "ik") && inWindow(joints)) {
                    report_.reason = "CACHED_IK_GOAL";
                    report_.source = "IK";
                    ++report_.ik_cache_hits;
                    close();
                    return joints;
                }
            } else {
                stage_ = Stage::BeginIk;
            }
            break;
        case Stage::BeginIk: {
            const auto seed = seed_.value_or(scene_->currentJoints());
            const auto issue = state_.beginIk(revision_, seed, settings_.retry_interval_s, monotonicSeconds);
            if (issue) {
                report_.reason = *issue;
                close();
                break;
            }
            seeds_ = positionIkSeeds(dataset_->joints, dataset_->tool_positions_m, target_,
                eigenJoints(seed), eigenJoints(scene_->arm().lower), eigenJoints(scene_->arm().upper),
                settings_.max_seeds);
            const auto position = scene_->project(seed, settings_.body_name);
            std::optional<Eigen::Vector3d> nearest;
            if (!window_.empty()) nearest = dataset_->tool_positions_m.row(window_.front().first).transpose();
            points_ = positionIkTargets(target_, {position[0], position[1], position[2]}, nearest,
                                       (clearance_m_ + tolerance_m_) * .5);
            ik_began_s_ = monotonicSeconds();
            ik_deadline_s_ = ik_began_s_ + settings_.time_budget_ms / 1000.;
            ik_started_ = true;
            stage_ = Stage::SolveIk;
            break;
        }
        case Stage::SolveIk:
            if (!ikAlive() || (!ik_ && report_.ik_attempts >= settings_.max_seeds)) {
                if (!done()) {
                    report_.reason = monotonicSeconds() >= ik_deadline_s_
                        ? "IK_BUDGET_EXHAUSTED" : "IK_NO_VALID_GOAL";
                    close();
                }
                break;
            }
            if (!ik_) {
                const int attempt = report_.ik_attempts++;
                ik_ = std::make_unique<PositionIkSearch>(
                    seeds_.at(state_.seedIndex(attempt, seeds_.size())),
                    points_.at((attempt / 2) % points_.size()), eigenJoints(scene_->arm().lower),
                    eigenJoints(scene_->arm().upper), settings_.max_iterations,
                    settings_.position_tolerance_m, settings_.damping,
                    settings_.max_joint_step_rad, settings_.step_size);
            }
            ik_solution_ = scene_->advanceIk(*ik_, settings_.body_name);
            if (ik_solution_) stage_ = Stage::CheckIk;
            else if (!ik_->hasNext()) ik_.reset();
            break;
        case Stage::CheckIk:
            if (!ikAlive()) {
                if (!done()) {
                    report_.reason = monotonicSeconds() >= ik_deadline_s_
                        ? "IK_BUDGET_EXHAUSTED" : "IK_NO_VALID_GOAL";
                    close();
                }
            } else if (valid(*ik_solution_, "ik") && inWindow(*ik_solution_) && ikAlive()) {
                const auto goal = *ik_solution_;
                state_.cacheIkGoal(goal);
                report_.reason = "IK_GOAL_SELECTED";
                report_.source = "IK";
                close();
                return goal;
            } else if (!done()) {
                ik_.reset();
                stage_ = Stage::SolveIk;
            }
            break;
        case Stage::Done:
            break;
    }
    if (!done() && !alive()) return std::nullopt;
    return std::nullopt;
}

}  // namespace planning
