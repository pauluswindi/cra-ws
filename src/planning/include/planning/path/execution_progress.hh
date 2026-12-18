#pragma once

#include "planning/joint_state.hh"
#include <cstddef>
#include <optional>
#include <string>
#include <string_view>
#include <utility>

namespace planning {
struct DirectWaypointProgress {
    std::size_t next_waypoint;
    std::string_view reason;
};

// Waypoints are row-major with five joint angles per row. Only the next waypoint
// and any directly consecutive passages along the current feedback chord may advance.
DirectWaypointProgress advanceDirectWaypoints(
    const double* waypoints, std::size_t waypoint_count, std::size_t next_waypoint,
    const JointState& previous, const JointState& current, double tolerance_rad);

struct NearestSegment {
    std::size_t index;
    double fraction;
    double distance_rad;
};

struct ExecutionGeometry {
    std::size_t nearest_waypoint;
    double waypoint_distance_rad;
    std::optional<double> ordered_waypoint_error_rad;
    std::optional<NearestSegment> nearest_segment;
};

// Read-only diagnostics. Geometric proximity cannot advance the execution cursor.
ExecutionGeometry describeExecutionGeometry(const JointPath& path, const JointState& current,
                                            int ordered_next_waypoint);

class OrderedSegmentProgress {
public:
    OrderedSegmentProgress(JointPath path, double tolerance, int confirmations,
                           double handoff_fraction, double max_feedback_step, int cursor);
    void synchronize(int cursor);
    void observe(const JointState& previous, const JointState& current);
    void invalidFeedback();
    int next_waypoint;
    bool armed = false;
    int confirmed_samples = 0;
    std::string reason = "WAITING_FOR_ORDERED_APPROACH";
private:
    std::pair<double, double> project(const JointState& q, int edge) const;
    void clearEvidence(const char* detail);
    JointPath path_;
    double tolerance_;
    int confirmations_;
    double handoff_fraction_;
    double max_feedback_step_;
};
}
