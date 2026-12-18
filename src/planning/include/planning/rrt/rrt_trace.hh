#pragma once

#include "planning/joint_state.hh"

#include <array>
#include <optional>
#include <string>
#include <vector>

namespace planning {

struct RrtTraceEvent {
    std::string event;
    int tree = -1;
    int iteration = 0;
    int node = -1;
    int parent = -1;
    std::optional<JointState> joints;
    std::optional<JointState> parent_joints;
    std::string reason;
    std::string check;
    std::string sample_kind;
};

class RrtTrace {
public:
    void reset(std::size_t max_events);
    std::size_t record(RrtTraceEvent event);
    void accepted(int tree, int node, int parent, const JointState& joints, int iteration);
    std::size_t nodeEvent(int tree, int node) const;
    const std::vector<RrtTraceEvent>& events() const { return events_; }
    int omittedEvents() const { return omitted_events_; }

private:
    std::size_t limit_ = 512;
    int omitted_events_ = 0;
    std::vector<RrtTraceEvent> events_;
    std::array<std::vector<std::size_t>, 2> node_events_;
};

}  // namespace planning
