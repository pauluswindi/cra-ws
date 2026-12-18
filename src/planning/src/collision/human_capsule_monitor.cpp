#include "planning/collision/human_capsule_monitor.hh"

#include <algorithm>
#include <cmath>
#include <set>
#include <stdexcept>
#include <tuple>
#include <utility>

namespace planning {
namespace {

constexpr double kNanosecondsPerSecond = 1e9;
constexpr int kLastSegmentId = 7;

ObservationStatus unknownObservation(const std::string& reason) {
    return {"UNKNOWN", reason, std::nullopt};
}

bool isFinitePoint(const Point3& point) {
    return std::all_of(point.begin(), point.end(), [](double value) {
        return std::isfinite(value);
    });
}

bool validCapsule(const HumanCapsule& capsule) {
    return capsule.body_id >= 0 &&
           capsule.segment_id >= 0 && capsule.segment_id <= kLastSegmentId &&
           isFinitePoint(capsule.start) && isFinitePoint(capsule.end) &&
           std::isfinite(capsule.radius) && capsule.radius > 0.0;
}

bool validGeometry(const std::vector<HumanCapsule>& capsules) {
    std::set<std::pair<std::int64_t, int>> seen_segments;
    for (const auto& capsule : capsules) {
        if (!validCapsule(capsule) ||
            !seen_segments.emplace(capsule.body_id, capsule.segment_id).second) {
            return false;
        }
    }
    return true;
}

}  // namespace

std::optional<std::vector<HumanCapsule>> canonicalCapsules(std::vector<HumanCapsule> capsules) {
    if (capsules.empty() || !validGeometry(capsules)) return std::nullopt;
    std::sort(capsules.begin(), capsules.end(), [](const auto& a, const auto& b) {
        return std::tie(a.body_id, a.segment_id) < std::tie(b.body_id, b.segment_id);
    });
    return capsules;
}

HumanCapsuleMonitor::HumanCapsuleMonitor(
    std::string expected_frame, double timeout_s, double future_tolerance_s
)
    : expected_frame_(std::move(expected_frame)),
      timeout_s_(timeout_s),
      future_tolerance_s_(future_tolerance_s) {
    if (!std::isfinite(timeout_s) || timeout_s <= 0.0 ||
        !std::isfinite(future_tolerance_s) || future_tolerance_s < 0.0) {
        throw std::invalid_argument("Invalid Human Capsule monitor configuration");
    }
}

bool HumanCapsuleMonitor::update(
    bool valid, const std::string& frame, std::int64_t capture_stamp_ns, std::int64_t now_ros_ns,
    const std::function<std::vector<HumanCapsule>()>& read_geometry,
    const std::function<double()>& monotonic
) {
    if (!valid) {
        return reject("VISION_INVALID");
    }
    if (frame != expected_frame_) {
        return reject("FRAME_MISMATCH");
    }
    if (capture_stamp_ns <= 0 || now_ros_ns <= 0) {
        return reject("INVALID_GEOMETRY");
    }

    // Delayed or duplicate frames cannot replace geometry or refresh receipt time.
    if (capture_stamp_ns_ && capture_stamp_ns <= *capture_stamp_ns_) {
        return true;
    }
    const double age_s = (now_ros_ns - capture_stamp_ns) / kNanosecondsPerSecond;
    if (age_s > timeout_s_) {
        return reject("STALE_MESSAGE");
    }
    if (age_s < -future_tolerance_s_) {
        return reject("FUTURE_TIMESTAMP");
    }

    auto capsules = read_geometry();
    if (!validGeometry(capsules)) return reject("INVALID_GEOMETRY");

    received_at_s_ = monotonic();
    capture_stamp_ns_ = capture_stamp_ns;
    capsules_ = std::move(capsules);
    if (capsules_.empty()) {
        latest_ = {"EMPTY", "NO_ACTIVE_CAPSULES", std::nullopt};
    } else {
        latest_ = {"OBSERVED", "CAPSULES_PRESENT", std::nullopt};
    }
    return true;
}

std::size_t HumanSnapshot::humanCount() const {
    std::set<std::int64_t> bodies;
    for (const auto& capsule : capsules) bodies.insert(capsule.body_id);
    return bodies.size();
}

HumanSnapshot HumanCapsuleMonitor::snapshot(std::int64_t now_ros_ns, double now_monotonic_s) const {
    auto observation = observationAt(now_ros_ns, now_monotonic_s);
    const bool observed = observation.status == "OBSERVED";
    return {std::move(observation), observed ? capsules_ : std::vector<HumanCapsule>{}};
}

ObservationStatus HumanCapsuleMonitor::observationAt(std::int64_t now_ros_ns,
                                                     double now_monotonic_s) const {
    if (!capture_stamp_ns_) {
        return latest_;
    }
    if (now_monotonic_s - received_at_s_ > timeout_s_) {
        return unknownObservation("MESSAGE_TIMEOUT");
    }
    if (now_ros_ns <= 0) {
        return unknownObservation("INVALID_ROS_TIME");
    }

    const double age_s = (now_ros_ns - *capture_stamp_ns_) / kNanosecondsPerSecond;
    if (age_s > timeout_s_) {
        return unknownObservation("STALE_MESSAGE");
    }
    if (age_s < -future_tolerance_s_) {
        return unknownObservation("CLOCK_MISMATCH");
    }

    // A search snapshot expires at the earlier of the capture and receipt deadlines.
    const double receipt_deadline_s = received_at_s_ + timeout_s_;
    const double capture_deadline_s = now_monotonic_s + timeout_s_ - std::max(age_s, 0.0);
    auto observation = latest_;
    observation.expires_at = std::min(receipt_deadline_s, capture_deadline_s);
    return observation;
}

bool HumanCapsuleMonitor::reject(const std::string& reason) {
    latest_ = unknownObservation(reason);
    capsules_.clear();
    capture_stamp_ns_.reset();
    return false;
}

}  // namespace planning
