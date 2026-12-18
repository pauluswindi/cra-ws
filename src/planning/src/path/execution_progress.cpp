#include "planning/path/execution_progress.hh"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace planning {
DirectWaypointProgress advanceDirectWaypoints(
    const double* waypoints, std::size_t waypoint_count, std::size_t next_waypoint,
    const JointState& previous, const JointState& current, double tolerance_rad
) {
    JointState movement{};
    double length_squared = 0.0;
    for (std::size_t joint = 0; joint < movement.size(); ++joint) {
        movement[joint] = current[joint] - previous[joint];
        length_squared += movement[joint] * movement[joint];
    }
    if (length_squared <= 1e-18) {
        return {next_waypoint, "STATIONARY"};
    }

    DirectWaypointProgress result{next_waypoint, "FINAL_WAYPOINT_PENDING"};
    double last_fraction = 0.0;
    while (result.next_waypoint + 1 < waypoint_count) {
        const double* goal = waypoints + result.next_waypoint * movement.size();
        double projection = 0.0;
        for (std::size_t joint = 0; joint < movement.size(); ++joint) {
            projection += (goal[joint] - previous[joint]) * movement[joint];
        }
        const double fraction = projection / length_squared;
        if (!(fraction >= 0.0 && fraction <= 1.0)) {
            return {result.next_waypoint, "OUTSIDE_FEEDBACK_CHORD"};
        }
        if (fraction < last_fraction) {
            return {result.next_waypoint, "ORDER_MISMATCH"};
        }
        for (std::size_t joint = 0; joint < movement.size(); ++joint) {
            const double closest = previous[joint] + fraction * movement[joint];
            if (std::abs(goal[joint] - closest) > tolerance_rad) {
                return {result.next_waypoint, "OUTSIDE_WAYPOINT_TOLERANCE"};
            }
        }
        last_fraction = fraction;
        ++result.next_waypoint;
        result.reason = "ADVANCED";
    }
    return result;
}

ExecutionGeometry describeExecutionGeometry(const JointPath& path, const JointState& current,
                                            int ordered_next_waypoint) {
    if (path.empty()) throw std::invalid_argument("Invalid execution path");

    ExecutionGeometry result{0, 0.0, std::nullopt, std::nullopt};
    double nearest_squared = std::numeric_limits<double>::infinity();
    double segment_squared = std::numeric_limits<double>::infinity();
    for (std::size_t index = 0; index < path.size(); ++index) {
        const auto& waypoint = path[index];
        double distance_squared = 0.0;
        double max_delta_rad = 0.0;
        for (std::size_t joint = 0; joint < current.size(); ++joint) {
            const double delta_rad = current[joint] - waypoint[joint];
            distance_squared += delta_rad * delta_rad;
            max_delta_rad = std::max(max_delta_rad, std::abs(delta_rad));
        }
        if (ordered_next_waypoint >= 0 && index == static_cast<std::size_t>(ordered_next_waypoint)) {
            result.ordered_waypoint_error_rad = max_delta_rad;
        }
        if (distance_squared < nearest_squared) {
            nearest_squared = distance_squared;
            result.nearest_waypoint = index;
        }
        if (index + 1 == path.size()) continue;

        JointState segment;
        double length_squared = 0.0;
        double projection = 0.0;
        for (std::size_t joint = 0; joint < current.size(); ++joint) {
            segment[joint] = path[index + 1][joint] - waypoint[joint];
            length_squared += segment[joint] * segment[joint];
            projection += (current[joint] - waypoint[joint]) * segment[joint];
        }
        const double fraction = length_squared > 1e-18
            ? std::clamp(projection / length_squared, 0.0, 1.0) : 0.0;
        double error_squared = 0.0;
        for (std::size_t joint = 0; joint < current.size(); ++joint) {
            const double error = current[joint] - (waypoint[joint] + fraction * segment[joint]);
            error_squared += error * error;
        }
        if (error_squared < segment_squared) {
            segment_squared = error_squared;
            result.nearest_segment = NearestSegment{index, fraction, std::sqrt(error_squared)};
        }
    }
    result.waypoint_distance_rad = std::sqrt(nearest_squared);
    return result;
}

OrderedSegmentProgress::OrderedSegmentProgress(JointPath path, double tolerance, int confirmations,
                                               double handoff_fraction, double max_feedback_step, int cursor)
    : next_waypoint(cursor), path_(std::move(path)), tolerance_(tolerance),
      confirmations_(confirmations), handoff_fraction_(handoff_fraction), max_feedback_step_(max_feedback_step) {
    if (path_.size() < 2 || !std::isfinite(tolerance_) || tolerance_ <= 0 ||
        confirmations_ < 2 || !(handoff_fraction_ > 0 && handoff_fraction_ < 1) ||
        !std::isfinite(max_feedback_step_) || max_feedback_step_ <= 0)
        throw std::invalid_argument("Invalid ordered segment progress configuration");
    for (const auto& q : path_) {
        for (double v : q) {
            if (!std::isfinite(v)) throw std::invalid_argument("Invalid execution path");
        }
    }
    if (cursor < 1 || static_cast<size_t>(cursor) >= path_.size())
        throw std::invalid_argument("Invalid progress cursor");
}

void OrderedSegmentProgress::synchronize(int cursor) {
    if (cursor > next_waypoint) {
        next_waypoint = cursor;
        armed = false;
        confirmed_samples = 0;
    }
}

void OrderedSegmentProgress::clearEvidence(const char* detail) {
    armed = false;
    confirmed_samples = 0;
    reason = detail;
}

void OrderedSegmentProgress::invalidFeedback() { clearEvidence("INVALID_FEEDBACK"); }

std::pair<double, double> OrderedSegmentProgress::project(const JointState& q, int edge) const {
    const auto& a = path_.at(edge);
    const auto& b = path_.at(edge + 1);
    double length2 = 0, projection = 0, error = 0;
    for (size_t j = 0; j < q.size(); ++j) {
        const double delta = b[j] - a[j];
        length2 += delta * delta;
        projection += (q[j] - a[j]) * delta;
    }
    const double fraction = length2 > 1e-18 ? projection / length2 : 0.;
    for (size_t j = 0; j < q.size(); ++j) {
        const double closest = a[j] + std::clamp(fraction, 0., 1.) * (b[j] - a[j]);
        error = std::max(error, std::abs(q[j] - closest));
    }
    return {fraction, error};
}

void OrderedSegmentProgress::observe(const JointState& previous, const JointState& current) {
    double movement = 0;
    for (size_t j = 0; j < current.size(); ++j) {
        if (!std::isfinite(previous[j]) || !std::isfinite(current[j])) return invalidFeedback();
        movement = std::max(movement, std::abs(current[j] - previous[j]));
    }
    if (movement > max_feedback_step_) return clearEvidence("FEEDBACK_JUMP");
    if (movement <= 1e-9) {
        confirmed_samples = 0;
        reason = "STATIONARY";
        return;
    }
    if (static_cast<size_t>(next_waypoint) >= path_.size() - 1) {
        reason = "FINAL_SEGMENT";
        return;
    }
    const int incoming = next_waypoint - 1, outgoing = next_waypoint;
    const auto [old_fraction, old_error] = project(previous, incoming);
    const auto [fraction, error] = project(current, incoming);
    if (old_error <= tolerance_ && error <= tolerance_ && fraction > old_fraction &&
        fraction >= handoff_fraction_ && fraction <= 1.) {
        armed = true;
    } else if (armed && error <= tolerance_ && fraction < handoff_fraction_ / 2 && fraction < old_fraction) {
        return clearEvidence("BACKWARD_APPROACH");
    }
    if (!armed) return clearEvidence("WAITING_FOR_ORDERED_APPROACH");
    const auto [new_fraction, new_error] = project(current, outgoing);
    if (std::min(error, new_error) > tolerance_) return clearEvidence("OUTSIDE_LOCAL_CORRIDOR");
    const auto [previous_fraction, previous_error] = project(previous, outgoing);
    if (!(error > tolerance_ && new_error <= tolerance_ && std::min(old_error, previous_error) <= tolerance_ &&
          new_fraction > 0 && new_fraction <= 1 && new_fraction > previous_fraction + 1e-9)) {
        confirmed_samples = 0;
        reason = "WAITING_TO_LEAVE_INCOMING_CORRIDOR";
        return;
    }
    // Both endpoints may be inside the corridor even when their chord cuts the corner.
    for (double t : {.25, .5, .75}) {
        JointState probe;
        for (size_t j = 0; j < probe.size(); ++j) probe[j] = previous[j] + t * (current[j] - previous[j]);
        if (std::min(project(probe, incoming).second, project(probe, outgoing).second) > tolerance_)
            return clearEvidence("FEEDBACK_CHORD_OUTSIDE_CORRIDOR");
    }
    reason = "CONFIRMING_NEXT_SEGMENT";
    if (++confirmed_samples >= confirmations_) {
        ++next_waypoint;
        clearEvidence("CANDIDATE_NEXT_SEGMENT");
    }
}
}
