#include "planning/graph/roadmap_route.hh"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <limits>
#include <sstream>
#include <stdexcept>

namespace planning {
namespace {

constexpr int kMaxOptimisticCandidates = 32;

bool finiteConfiguration(const JointState& joints) {
    return std::all_of(joints.begin(), joints.end(), [](double q) { return std::isfinite(q); });
}

std::string formatJoints(const JointState& joints) {
    std::ostringstream out;
    out << '[' << std::fixed << std::setprecision(3);
    for (std::size_t i = 0; i < joints.size(); ++i) {
        if (i != 0) out << ", ";
        out << joints[i];
    }
    out << ']';
    return out.str();
}

}  // namespace

RoadmapRoute::RoadmapRoute(
    const JointGraph& graph, RoadmapCollisionCache& cache, const JointState& start,
    const JointState& goal, GraphAlgorithm algorithm, double max_joint_delta_rad,
    int connection_count, int local_connection_count,
    std::function<RoadmapCollisionCache::Revision()> revision, std::function<bool()> human_ready,
    StateCheck state_check, EdgeCheck edge_check, Log log
)
    : graph_(graph), cache_(cache), start_(start), goal_(goal), algorithm_(algorithm),
      max_joint_delta_rad_(max_joint_delta_rad), connection_count_(connection_count),
      local_connection_count_(local_connection_count), revision_(std::move(revision)),
      expected_revision_(revision_()), human_ready_(std::move(human_ready)),
      state_check_(std::move(state_check)), edge_check_(std::move(edge_check)), log_(std::move(log)) {
    if (!finiteConfiguration(start) || !finiteConfiguration(goal)) {
        throw std::invalid_argument("Start and goal must be finite 5-DOF configurations");
    }
    cache_.beginRequest(expected_revision_, graph_.size());
}

bool RoadmapRoute::advance() {
    switch (stage_) {
        case Stage::Start:
            if (validState(graph_.size(), start_)) {
                stage_ = Stage::Goal;
            } else {
                log_("NO_PATH: invalid start");
                stage_ = Stage::Done;
            }
            break;
        case Stage::Goal:
            if (!validState(graph_.size() + 1, goal_)) {
                log_("NO_PATH: invalid goal");
                stage_ = Stage::Done;
            } else if (start_ == goal_) {
                path_ = JointPath{start_};
                stage_ = Stage::Done;
            } else {
                query_.emplace(graph_, start_, goal_, max_joint_delta_rad_, connection_count_);
                logConnections();
                beginLazySearch();
            }
            break;
        case Stage::Lazy:
        case Stage::Eager:
        case Stage::Local:
            if (search_->advance()) finishTraversal();
            break;
        case Stage::Certify:
            certifyCandidate();
            break;
        case Stage::Done:
            break;
    }
    return stage_ == Stage::Done;
}

void RoadmapRoute::checkRevision() const {
    if (revision_() != expected_revision_ || cache_.revision() != expected_revision_) {
        throw std::runtime_error("Obstacle changed during path planning");
    }
}

bool RoadmapRoute::validState(int node, const JointState& joints) {
    return cache_.stateValid(node, [&] { return state_check_(joints); },
                             [this] { checkRevision(); }, human_ready_);
}

bool RoadmapRoute::validEdge(int from, int to) {
    return cache_.edgeValid(from, to, [&] {
        return edge_check_(query_->configuration(from), query_->configuration(to));
    }, [this] { checkRevision(); }, human_ready_);
}

void RoadmapRoute::beginLazySearch() {
    checkRevision();
    if (!human_ready_() || candidate_count_ >= kMaxOptimisticCandidates) {
        if (human_ready_()) {
            beginSearch(Stage::Eager);
        } else {
            finishFirstPass(false, {});
        }
        return;
    }
    beginSearch(Stage::Lazy);
}

void RoadmapRoute::beginSearch(Stage stage) {
    const bool lazy = stage == Stage::Lazy;
    search_ = std::make_unique<RoadmapSearch>(
        graph_.size(), algorithm_, [this](int node) { return query_->configuration(node); },
        [this](int node) { return query_->neighbors(node); }, human_ready_,
        [this] { checkRevision(); },
        [this, lazy](int from, int to) {
            return lazy ? cache_.mayUseCandidate(from, to) : validState(to, query_->configuration(to));
        },
        [this](int from, int to) { return validEdge(from, to); }, lazy);
    stage_ = stage;
}

void RoadmapRoute::finishTraversal() {
    candidate_ = search_->path();
    if (stage_ == Stage::Lazy && !candidate_.empty()) {
        ++candidate_count_;
        certificate_.emplace(static_cast<int>(candidate_.size()));
        stage_ = Stage::Certify;
        return;
    }
    if (stage_ == Stage::Lazy && human_ready_()) {
        beginSearch(Stage::Eager);
        return;
    }
    if (stage_ != Stage::Local) {
        finishFirstPass(!candidate_.empty(), search_->expanded());
        return;
    }

    log_("Local search expanded: " + std::to_string(search_->expanded().size()) + " states");
    if (candidate_.empty()) {
        log_("NO_PATH: no collision-free connection");
    } else {
        used_local_connections_ = true;
        storePath();
        log_("PATH_FOUND: " + std::to_string(path_->size()) + " waypoints (local connections used)");
    }
    stage_ = Stage::Done;
}

void RoadmapRoute::certifyCandidate() {
    const auto ready = [] { return true; };  // Cache callbacks check freshness and revision.
    const auto valid = certificate_->advance(
        ready, [this](int index) {
            const int node = candidate_[index];
            return validState(node, query_->configuration(node));
        },
        [this](int index) { return validEdge(candidate_[index], candidate_[index + 1]); }, ready);
    if (!valid) return;
    if (*valid && human_ready_()) {
        finishFirstPass(true, search_->expanded());
    } else if (*valid) {
        finishFirstPass(false, search_->expanded());
    } else {
        beginLazySearch();
    }
}

void RoadmapRoute::finishFirstPass(bool found, const std::unordered_set<int>& reached) {
    if (!human_ready_()) {
        log_("NO_PATH: human data expired during search");
        stage_ = Stage::Done;
        return;
    }
    log_("First search expanded: " + std::to_string(reached.size()) + " states");
    log_("Candidate paths tested: " + std::to_string(candidate_count_));
    if (found) {
        storePath();
        log_("PATH_FOUND: " + std::to_string(path_->size()) + " waypoints");
        stage_ = Stage::Done;
    } else {
        query_->allowLocalConnections(reached, local_connection_count_);
        beginSearch(Stage::Local);
    }
}

void RoadmapRoute::storePath() {
    path_.emplace();
    path_->reserve(candidate_.size());
    for (int node : candidate_) path_->push_back(query_->configuration(node));
}

void RoadmapRoute::logConnections() const {
    log_("Start candidates: " + std::to_string(query_->startConnectionCount()) +
         ", Goal candidates: " + std::to_string(query_->goalConnectionCount()));
    int closest = 0;
    double best_squared = std::numeric_limits<double>::infinity();
    double closest_max_delta = 0.0;
    for (int node = 0; node < graph_.size(); ++node) {
        double squared = 0.0;
        double max_delta = 0.0;
        for (std::size_t joint = 0; joint < start_.size(); ++joint) {
            const double delta = std::abs(graph_.configuration(node)[joint] - start_[joint]);
            squared += delta * delta;
            max_delta = std::max(max_delta, delta);
        }
        if (squared < best_squared) {
            closest = node;
            best_squared = squared;
            closest_max_delta = max_delta;
        }
    }
    std::ostringstream nearest;
    nearest << std::fixed << std::setprecision(3) << "Nearest start node: " << closest
            << ", distance=" << std::sqrt(best_squared) << " rad, max_delta=" << closest_max_delta
            << " rad, limit=" << max_joint_delta_rad_ << " rad";
    log_(nearest.str());
    log_("Start joints: " + formatJoints(start_));
    log_("Nearest graph joints: " + formatJoints(graph_.configuration(closest)));
}

}  // namespace planning
