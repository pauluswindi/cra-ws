#pragma once

#include <mujoco/mujoco.h>

#include <array>
#include <cstddef>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace planning {
using Point3 = std::array<double, 3>;

// Inputs are in the box-local frame. Return unsigned surface distance in metres.
double segmentBoxDistance(const Point3& start, const Point3& end, const Point3& half);

using Rotation3 = std::array<Point3, 3>;
struct LocalBox {
    Point3 center;
    Point3 half_extents;
};

LocalBox geometryLocalBox(const mjModel& model, int geom_id);

// Byte-for-byte identity of the poses and dimensions used for one clearance query.
std::optional<std::string> robotGeometryKey(
    const mjModel& model, const mjData& data, int base_id,
    const std::vector<std::pair<int, LocalBox>>& robot_boxes);

struct CapsuleSegment {
    Point3 start;
    Point3 end;
    double radius_m;
};

struct CapsuleClearance {
    std::size_t box;
    std::size_t capsule;
    double clearance_m;
    double center_distance_m;
    std::vector<double> pair_clearances_m;
};

struct RobotClearance {
    int geom_id;
    CapsuleClearance nearest;
};

// Read the poses after forward kinematics and measure clearance in metres.
std::optional<RobotClearance> robotHumanClearance(
    const mjModel& model, const mjData& data, int base_id,
    const std::vector<std::pair<int, LocalBox>>& robot_boxes,
    const std::vector<CapsuleSegment>& capsules, const Rotation3& robot_from_mujoco,
    bool include_pairs
);

}  // namespace planning
