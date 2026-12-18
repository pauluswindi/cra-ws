#include "planning/rrt/rrt_session.hh"

#include <algorithm>
#include <limits>
#include <stdexcept>

namespace planning {
namespace {
double distanceSquared(const JointState& a, const JointState& b) {
    double squared = 0.;
    for (size_t j = 0; j < a.size(); ++j) {
        const double delta = a[j] - b[j];
        squared += delta * delta;
    }
    return squared;
}
}

RrtTree::RrtTree(const JointState& root, int capacity, bool start)
    : from_start(start), capacity_(capacity) {
    if (capacity < 1) throw std::invalid_argument("Invalid RRT tree capacity");
    nodes_.reserve(capacity);
    nodes_.push_back({root, -1, -1, true});
}

int RrtTree::append(const JointState& point, int parent, Revision revision) {
    if (size() >= capacity_ || !active(parent)) throw std::invalid_argument("Invalid RRT extension");
    nodes_.push_back({point, parent, revision, true});
    return size() - 1;
}

int RrtTree::size() const { return static_cast<int>(nodes_.size()); }
int RrtTree::parent(int node) const { return nodes_.at(node).parent; }
int RrtTree::activeCount() const {
    return std::count_if(nodes_.begin(), nodes_.end(), [](const Node& node) { return node.active; });
}
bool RrtTree::active(int node) const { return nodes_.at(node).active; }
RrtTree::Revision RrtTree::certified(int node) const { return nodes_.at(node).revision; }
const JointState& RrtTree::point(int node) const { return nodes_.at(node).point; }

JointPath RrtTree::rootPath(int index) const {
    JointPath path;
    while (index >= 0) {
        const auto& node = nodes_.at(index);
        path.push_back(node.point);
        index = node.parent;
    }
    std::reverse(path.begin(), path.end());
    return path;
}

void RrtTree::invalidateCertificates() {
    for (auto& node : nodes_) node.revision = -1;
}

void RrtTree::prune(int index) {
    nodes_.at(index).active = false;
    for (int i = index + 1; i < size(); ++i) {
        if (!active(nodes_[i].parent)) nodes_[i].active = false;
    }
}

bool RrtTree::certify(int index, Revision revision, const StateCheck& state_valid,
                      const EdgeCheck& edge_valid,
                      const std::function<bool()>& alive, const std::function<void(int)>& on_prune,
                      const std::function<void(int)>& on_certified) {
    std::vector<int> chain;
    for (int i = index; i >= 0; i = nodes_.at(i).parent) {
        if (!active(i)) return false;
        if (certified(i) == revision) break;
        chain.push_back(i);
    }
    for (auto it = chain.rbegin(); it != chain.rend(); ++it) {
        const int i = *it;
        const int parent = nodes_[i].parent;
        const auto& joints = point(i);
        const bool safe = state_valid(joints) &&
            (parent < 0 || (from_start ? edge_valid(point(parent), joints)
                                       : edge_valid(joints, point(parent))));
        if (!safe) {
            // A timeout or scene change cancels this attempt without discarding topology.
            if (alive()) {
                prune(i);
                on_prune(i);
            }
            return false;
        }
        nodes_[i].revision = revision;
        on_certified(i);
    }
    return true;
}

std::pair<ExtensionStatus, std::optional<int>> RrtTree::extend(
    int parent, const JointState& target, double step_size_rad, bool at_capacity,
    Revision revision, const std::function<void()>& node_limit,
    const StateCheck& state_valid, const EdgeCheck& edge_valid
) {
    const auto result = extendTree(point(parent), target, step_size_rad, from_start, at_capacity,
                                   node_limit, state_valid, edge_valid);
    if (result.added) return {result.status, append(result.candidate, parent, revision)};
    if (result.status == ExtensionStatus::Reached) return {result.status, parent};
    return {result.status, std::nullopt};
}

int RrtTree::nearest(const JointState& target) const {
    int nearest = 0;
    double best = std::numeric_limits<double>::infinity();
    for (int i = 0; i < size(); ++i) {
        if (!active(i)) continue;
        const double distance = distanceSquared(point(i), target);
        if (distance < best) {
            best = distance;
            nearest = i;
        }
    }
    return nearest;
}

std::optional<int> RrtTree::nearestValid(const JointState& target, const std::function<bool()>& alive,
                                         const std::function<bool(int)>& validate) const {
    const int first = nearest(target);
    if (!alive()) return std::nullopt;
    if (active(first) && validate(first)) return first;
    if (!alive()) return std::nullopt;
    // Sort only on a failed nearest branch. Index breaks ties in insertion order.
    std::vector<std::pair<double, int>> candidates;
    for (int i = 0; i < size(); ++i) {
        if (i != first && active(i)) candidates.emplace_back(distanceSquared(point(i), target), i);
    }
    std::sort(candidates.begin(), candidates.end());
    for (const auto& [distance, i] : candidates) {
        if (!alive()) break;
        if (active(i) && validate(i)) return i;
    }
    return std::nullopt;
}

JointPath joinRrtBranches(const RrtTree& start, int start_node, const RrtTree& goal, int goal_node) {
    auto result = start.rootPath(start_node);
    const auto goal_branch = goal.rootPath(goal_node);
    // Both branches end at the same configuration. Append it only once.
    result.insert(result.end(), goal_branch.rbegin() + 1, goal_branch.rend());
    return result;
}

RrtSession::RrtSession(const JointState& start, const JointState& goal, int capacity)
    : trees_{RrtTree(start, capacity, true), RrtTree(goal, capacity, false)} {}

RrtTree& RrtSession::tree(int index) {
    return trees_.at(index);
}

bool RrtSession::matches(const JointState& start, const JointState& goal) const {
    return trees_[0].point(0) == start && trees_[1].point(0) == goal;
}

void RrtSession::requestRepair() {
    for (auto& tree : trees_) {
        tree.invalidateCertificates();
    }
    repair_pending_ = true;
}

SlicePreparation RrtSession::prepare(const std::function<bool(int, int)>& branch_valid,
                                     const std::function<bool()>& alive,
                                     const std::function<bool()>& direct_valid) {
    if (!branch_valid(0, 0)) {
        return alive() ? SlicePreparation::StartInvalid : SlicePreparation::Interrupted;
    }
    if (!branch_valid(1, 0)) {
        return alive() ? SlicePreparation::GoalInvalid : SlicePreparation::Interrupted;
    }

    if (repair_pending_) {
        if (connection_) {
            const auto [start_node, goal_node] = *connection_;
            branch_valid(0, start_node);
            if (!alive()) {
                return SlicePreparation::Interrupted;
            }
            branch_valid(1, goal_node);
            if (!alive()) {
                return SlicePreparation::Interrupted;
            }
        }
        repair_pending_ = false;
    }

    if (slices_ == 1 && direct_valid()) {
        return SlicePreparation::Direct;
    }
    return SlicePreparation::Ready;
}

std::optional<std::pair<int, int>> RrtSession::run(
    int max_iterations, const std::function<bool()>& alive,
    const BidirectionalSearch::Grow& grow, const BidirectionalSearch::Advance& advance
) {
    const auto result = search_.run(max_iterations, alive, grow, advance);
    if (result) {
        connection_ = result;
    }
    return result;
}

bool RrtSessionStore::select(std::int64_t attempt, std::int64_t target_generation) {
    const auto key = std::make_pair(attempt, target_generation);
    if (request_ == key) return false;
    request_ = key;
    session_.reset();
    return true;
}

void RrtSessionStore::clear() {
    request_.reset();
    session_.reset();
}

std::shared_ptr<RrtSession> RrtSessionStore::open(
    const JointState& start, const JointState& goal, int max_nodes
) {
    if (!request_) throw std::logic_error("No RRT request selected");
    if (!session_) session_ = std::make_shared<RrtSession>(start, goal, max_nodes);
    return session_;
}

}  // namespace planning
