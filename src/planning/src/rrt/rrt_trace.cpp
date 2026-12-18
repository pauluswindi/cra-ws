#include "planning/rrt/rrt_trace.hh"

#include <stdexcept>

namespace planning {

void RrtTrace::reset(std::size_t max_events) {
    if (max_events < 2 || max_events > 4096) throw std::invalid_argument("Invalid RRT trace event limit");
    limit_ = max_events;
    omitted_events_ = 0;
    events_.clear();
    for (auto& nodes : node_events_) nodes.clear();
}

std::size_t RrtTrace::record(RrtTraceEvent event) {
    const auto index = events_.size();
    // Keep one slot for the terminal outcome supplied to each snapshot.
    if (index + 1 < limit_) events_.push_back(std::move(event));
    else ++omitted_events_;
    return index;
}

void RrtTrace::accepted(int tree, int node, int parent, const JointState& joints, int iteration) {
    const auto event = record({"EXTEND_ACCEPTED", tree, iteration, node, parent, joints});
    auto& indices = node_events_.at(tree);
    if (static_cast<std::size_t>(node) != indices.size()) {
        throw std::logic_error("RRT trace nodes must follow insertion order");
    }
    indices.push_back(event);
}

std::size_t RrtTrace::nodeEvent(int tree, int node) const {
    return node_events_.at(tree).at(node);
}

}  // namespace planning
