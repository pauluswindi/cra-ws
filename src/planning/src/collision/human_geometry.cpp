#include "planning/collision/human_geometry.hh"

#include <Eigen/Core>

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>

namespace planning {
double segmentBoxDistance(const Point3& start, const Point3& end, const Point3& half) {
    Point3 delta{};
    std::array<double, 8> bounds{0.0, 1.0};
    int count = 2;
    for (int axis = 0; axis < 3; ++axis) {
        if (!std::isfinite(start[axis]) || !std::isfinite(end[axis]) ||
            !std::isfinite(half[axis]) || half[axis] < 0.0) {
            return std::numeric_limits<double>::quiet_NaN();
        }
        delta[axis] = end[axis] - start[axis];
        if (delta[axis] == 0.0) continue;
        for (double face : {-half[axis], half[axis]}) {
            const double t = (face - start[axis]) / delta[axis];
            if (t > 0.0 && t < 1.0) bounds[count++] = t;
        }
    }
    std::sort(bounds.begin(), bounds.begin() + count);
    double best_squared = std::numeric_limits<double>::infinity();
    // Between two face crossings the squared distance is a single quadratic.
    for (int i = 1; i < count; ++i) {
        const double left = bounds[i - 1], right = bounds[i];
        const double middle = 0.5 * (left + right);
        double derivative = 0.0, curvature = 0.0;
        for (int axis = 0; axis < 3; ++axis) {
            const double position = start[axis] + middle * delta[axis];
            if (std::abs(position) <= half[axis]) continue;
            const double offset = start[axis] - std::copysign(half[axis], position);
            derivative += offset * delta[axis];
            curvature += delta[axis] * delta[axis];
        }
        const double t = curvature > 0.0 ? std::clamp(-derivative / curvature, left, right) : left;
        double squared = 0.0;
        for (int axis = 0; axis < 3; ++axis) {
            const double gap = std::max(0.0, std::abs(start[axis] + t * delta[axis]) - half[axis]);
            squared += gap * gap;
        }
        best_squared = std::min(best_squared, squared);
    }
    return std::sqrt(best_squared);
}

namespace {

Eigen::Vector3d vectorFromPoint(const Point3& point) {
    return {point[0], point[1], point[2]};
}

Eigen::Matrix3d matrixFromRows(const Rotation3& rotation) {
    Eigen::Matrix3d result;
    for (int row = 0; row < 3; ++row) {
        result.row(row) = vectorFromPoint(rotation[row]).transpose();
    }
    return result;
}

Point3 pointFromVector(const Eigen::Vector3d& point) {
    return {point.x(), point.y(), point.z()};
}

LocalBox meshLocalBox(const mjModel& model, int mesh_id) {
    if (mesh_id < 0 || mesh_id >= model.nmesh || model.mesh_vertnum[mesh_id] <= 0) {
        throw std::invalid_argument("Invalid robot mesh vertices");
    }
    Point3 lower, upper;
    lower.fill(std::numeric_limits<double>::infinity());
    upper.fill(-std::numeric_limits<double>::infinity());
    const int first = model.mesh_vertadr[mesh_id];
    const int count = model.mesh_vertnum[mesh_id];
    // Vertices are already scaled and expressed in the compiled geom frame.
    for (int vertex = first; vertex < first + count; ++vertex) {
        for (int axis = 0; axis < 3; ++axis) {
            const double coordinate = model.mesh_vert[3 * vertex + axis];
            if (!std::isfinite(coordinate)) {
                throw std::invalid_argument("Invalid robot mesh vertices");
            }
            lower[axis] = std::min(lower[axis], coordinate);
            upper[axis] = std::max(upper[axis], coordinate);
        }
    }
    LocalBox box{};
    constexpr double kEnclosurePaddingM = 1e-6;
    for (int axis = 0; axis < 3; ++axis) {
        box.center[axis] = (lower[axis] + upper[axis]) * 0.5;
        box.half_extents[axis] = (upper[axis] - lower[axis]) * 0.5 + kEnclosurePaddingM;
    }
    return box;
}

struct LocalCapsule {
    Eigen::Vector3d start;
    Eigen::Vector3d end;
    Eigen::Vector3d axis;
    double length_squared;
    double radius_m;
};

struct OrientedBox {
    Point3 center;
    Rotation3 rotation;
    Point3 half_extents;
};

std::optional<CapsuleClearance> nearestObbCapsule(
    const std::vector<OrientedBox>& boxes, const std::vector<Point3>& geom_centers,
    const std::vector<CapsuleSegment>& capsules, const Rotation3& robot_from_mujoco,
    bool include_pairs
) {
    if (boxes.empty() || capsules.empty() || geom_centers.size() != boxes.size()) {
        return std::nullopt;
    }
    const Eigen::Matrix3d mujoco_from_robot = matrixFromRows(robot_from_mujoco).transpose();
    std::vector<LocalCapsule> local_capsules;
    local_capsules.reserve(capsules.size());
    for (const auto& capsule : capsules) {
        const Eigen::Vector3d start = mujoco_from_robot * vectorFromPoint(capsule.start);
        const Eigen::Vector3d end = mujoco_from_robot * vectorFromPoint(capsule.end);
        const Eigen::Vector3d axis = end - start;
        if (!start.allFinite() || !end.allFinite() ||
            !std::isfinite(capsule.radius_m) || capsule.radius_m <= 0.0) {
            return std::nullopt;
        }
        local_capsules.push_back({start, end, axis, axis.squaredNorm(), capsule.radius_m});
    }

    CapsuleClearance nearest{0, 0, std::numeric_limits<double>::infinity(), 0.0, {}};
    if (include_pairs) {
        nearest.pair_clearances_m.reserve(boxes.size() * capsules.size());
    }
    for (std::size_t box_index = 0; box_index < boxes.size(); ++box_index) {
        const auto& box = boxes[box_index];
        const auto center = vectorFromPoint(box.center);
        const auto geom_center = vectorFromPoint(geom_centers[box_index]);
        const auto half = vectorFromPoint(box.half_extents);
        const auto rotation = matrixFromRows(box.rotation);
        if (!center.allFinite() || !geom_center.allFinite() || !half.allFinite() ||
            (half.array() <= 0.0).any() || !rotation.allFinite() ||
            !(rotation.transpose() * rotation - Eigen::Matrix3d::Identity()).isZero(1e-9)) {
            return std::nullopt;
        }

        for (std::size_t capsule_index = 0; capsule_index < local_capsules.size(); ++capsule_index) {
            const auto& capsule = local_capsules[capsule_index];
            const auto start = pointFromVector(rotation.transpose() * (capsule.start - center));
            const auto end = pointFromVector(rotation.transpose() * (capsule.end - center));
            const double clearance_m = segmentBoxDistance(start, end, box.half_extents) - capsule.radius_m;
            if (!std::isfinite(clearance_m)) {
                return std::nullopt;
            }
            if (include_pairs) {
                nearest.pair_clearances_m.push_back(clearance_m);
            }
            if (clearance_m > nearest.clearance_m) continue;

            const Eigen::Vector3d offset = geom_center - capsule.start;
            const double fraction = capsule.length_squared > 1e-12
                ? std::clamp(offset.dot(capsule.axis) / capsule.length_squared, 0.0, 1.0)
                : 0.0;
            const double center_distance_m = (offset - fraction * capsule.axis).norm();
            // Preserve the clearance-first ordering and the legacy diagnostic tie-break.
            if (clearance_m < nearest.clearance_m ||
                (clearance_m == nearest.clearance_m && center_distance_m < nearest.center_distance_m)) {
                nearest.box = box_index;
                nearest.capsule = capsule_index;
                nearest.clearance_m = clearance_m;
                nearest.center_distance_m = center_distance_m;
            }
        }
    }
    return nearest;
}

}  // namespace

LocalBox geometryLocalBox(const mjModel& model, int geom_id) {
    if (geom_id < 0 || geom_id >= model.ngeom) {
        throw std::invalid_argument("Invalid geometry index");
    }
    const auto* size = model.geom_size + 3 * geom_id;
    LocalBox box{};
    switch (model.geom_type[geom_id]) {
        case mjGEOM_MESH:
            return meshLocalBox(model, model.geom_dataid[geom_id]);
        case mjGEOM_BOX:
        case mjGEOM_ELLIPSOID:
            box.half_extents = {size[0], size[1], size[2]};
            break;
        case mjGEOM_SPHERE:
            box.half_extents = {size[0], size[0], size[0]};
            break;
        case mjGEOM_CYLINDER:
            box.half_extents = {size[0], size[0], size[1]};
            break;
        case mjGEOM_CAPSULE:
            box.half_extents = {size[0], size[0], size[1] + size[0]};
            break;
        default:
            throw std::invalid_argument("No finite robot OBB for geometry " + std::to_string(geom_id));
    }
    for (double half_extent : box.half_extents) {
        if (!std::isfinite(half_extent) || half_extent <= 0.0) {
            throw std::invalid_argument("Invalid robot OBB dimensions");
        }
    }
    return box;
}

std::optional<std::string> robotGeometryKey(
    const mjModel& model, const mjData& data, int base_id,
    const std::vector<std::pair<int, LocalBox>>& robot_boxes
) {
    if (base_id < 0 || base_id >= model.nbody) return std::nullopt;

    std::string key;
    key.reserve(12 * sizeof(mjtNum) + robot_boxes.size() *
                (sizeof(int) + 13 * sizeof(mjtNum) + 6 * sizeof(double)));
    const auto append = [&key](const auto* values, std::size_t count) {
        key.append(reinterpret_cast<const char*>(values), sizeof(*values) * count);
    };
    append(data.xpos + 3 * base_id, 3);
    append(data.xmat + 9 * base_id, 9);
    for (const auto& [geom_id, box] : robot_boxes) {
        if (geom_id < 0 || geom_id >= model.ngeom) return std::nullopt;
        append(&geom_id, 1);
        append(data.geom_xpos + 3 * geom_id, 3);
        append(data.geom_xmat + 9 * geom_id, 9);
        append(model.geom_rbound + geom_id, 1);
        append(box.center.data(), box.center.size());
        append(box.half_extents.data(), box.half_extents.size());
    }
    return key;
}

std::optional<RobotClearance> robotHumanClearance(
    const mjModel& model, const mjData& data, int base_id,
    const std::vector<std::pair<int, LocalBox>>& robot_boxes,
    const std::vector<CapsuleSegment>& capsules, const Rotation3& robot_from_mujoco,
    bool include_pairs
) {
    if (base_id < 0 || base_id >= model.nbody) {
        return std::nullopt;
    }
    using Position = Eigen::Map<const Eigen::Vector3d>;
    using Rotation = Eigen::Map<const Eigen::Matrix<double, 3, 3, Eigen::RowMajor>>;
    const Position base_position(data.xpos + 3 * base_id);
    const Eigen::Matrix3d world_to_base = Rotation(data.xmat + 9 * base_id).transpose();
    std::vector<OrientedBox> boxes;
    std::vector<Point3> geom_centers;
    boxes.reserve(robot_boxes.size());
    geom_centers.reserve(robot_boxes.size());
    for (const auto& [geom_id, local_box] : robot_boxes) {
        if (geom_id < 0 || geom_id >= model.ngeom) {
            return std::nullopt;
        }
        const Position geom_position(data.geom_xpos + 3 * geom_id);
        const Rotation geom_rotation(data.geom_xmat + 9 * geom_id);
        const Eigen::Vector3d box_position = geom_position + geom_rotation * vectorFromPoint(local_box.center);
        const Eigen::Matrix3d box_rotation = world_to_base * geom_rotation;
        Rotation3 orientation;
        for (int axis = 0; axis < 3; ++axis) {
            orientation[axis] = pointFromVector(box_rotation.row(axis).transpose());
        }
        geom_centers.push_back(pointFromVector(world_to_base * (geom_position - base_position)));
        boxes.push_back({pointFromVector(world_to_base * (box_position - base_position)),
                         orientation, local_box.half_extents});
    }
    auto nearest = nearestObbCapsule(boxes, geom_centers, capsules, robot_from_mujoco, include_pairs);
    if (!nearest) return std::nullopt;
    return RobotClearance{robot_boxes[nearest->box].first, std::move(*nearest)};
}

}  // namespace planning
