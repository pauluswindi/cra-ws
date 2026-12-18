#pragma once

#include "planning/collision/human_geometry.hh"

#include <cstdint>
#include <functional>
#include <optional>
#include <string>
#include <vector>

namespace planning {

struct HumanCapsule {
    std::int64_t body_id;
    int segment_id;
    Point3 start;
    Point3 end;
    double radius;
};

// Canonical order lets the checker compare two observations by geometry.
std::optional<std::vector<HumanCapsule>> canonicalCapsules(std::vector<HumanCapsule> capsules);

struct ObservationStatus {
    std::string status;
    std::string reason;
    std::optional<double> expires_at;
};

struct HumanSnapshot {
    ObservationStatus observation;
    std::vector<HumanCapsule> capsules;

    std::size_t humanCount() const;
};

class HumanCapsuleMonitor {
public:
    HumanCapsuleMonitor(std::string expected_frame, double timeout_s, double future_tolerance_s);
    bool update(
        bool valid, const std::string& frame, std::int64_t capture_stamp_ns, std::int64_t now_ros_ns,
        const std::function<std::vector<HumanCapsule>()>& read_geometry,
        const std::function<double()>& monotonic
    );
    HumanSnapshot snapshot(std::int64_t now_ros_ns, double now_monotonic_s) const;
    bool reject(const std::string& reason);
    const std::vector<HumanCapsule>& capsules() const { return capsules_; }
    std::optional<std::int64_t> stamp() const { return capture_stamp_ns_; }
    const ObservationStatus& latest() const { return latest_; }

private:
    ObservationStatus observationAt(std::int64_t now_ros_ns, double now_monotonic_s) const;
    std::string expected_frame_;
    double timeout_s_;
    double future_tolerance_s_;
    double received_at_s_ = 0.0;
    std::optional<std::int64_t> capture_stamp_ns_;
    std::vector<HumanCapsule> capsules_;
    ObservationStatus latest_{"UNKNOWN", "NO_DATA", std::nullopt};
};

}  // namespace planning
