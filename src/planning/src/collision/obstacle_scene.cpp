#include "planning/collision/obstacle_scene.hh"

#include <algorithm>
#include <cmath>
#include <numeric>
#include <stdexcept>

namespace planning {

ObstacleScene::ObstacleScene(const mjModel& model) {
    for (int body = 0; body < model.nbody; ++body) {
        const char* body_name = mj_id2name(&model, mjOBJ_BODY, body);
        if (!body_name) {
            continue;
        }
        const std::string name(body_name);
        if (name != "target" && name.rfind("obstacle_", 0) != 0) {
            continue;
        }
        const int mocap_id = model.body_mocapid[body];
        if (mocap_id < 0) {
            throw std::invalid_argument("Obstacle must be mocap: " + name);
        }

        ObstacleGeometry obstacle{mocap_id, {}, {}};
        for (int geom = 0; geom < model.ngeom; ++geom) {
            if (model.geom_bodyid[geom] == body) {
                obstacle.geom_ids.push_back(geom);
                obstacle.masks.emplace(geom, std::make_pair(model.geom_contype[geom],
                                                            model.geom_conaffinity[geom]));
            }
        }
        obstacles_.emplace_back(name, std::move(obstacle));
    }
}

void ObstacleScene::setPose(mjModel& model, mjData& data, const std::string& name,
                            const Point3& position_m, const std::array<double, 4>& quaternion,
                            const std::optional<Point3>& dimensions_m) const {
    const auto& obstacle = find(name);
    const auto finite = [](double value) { return std::isfinite(value); };
    if (!std::all_of(position_m.begin(), position_m.end(), finite)) {
        throw std::invalid_argument("Position must contain three finite values");
    }
    if (!std::all_of(quaternion.begin(), quaternion.end(), finite)) {
        throw std::invalid_argument("Quaternion must contain four finite values");
    }

    const double norm = std::sqrt(std::inner_product(
        quaternion.begin(), quaternion.end(), quaternion.begin(), 0.0));
    if (norm < 1e-9 || !std::isfinite(norm)) {
        throw std::invalid_argument("Invalid obstacle quaternion");
    }
    if (dimensions_m) {
        for (double dimension_m : *dimensions_m) {
            if (!std::isfinite(dimension_m) || dimension_m <= 0.0) {
                throw std::invalid_argument("Size must contain positive dimensions");
            }
        }
        for (int geom : obstacle.geom_ids) {
            if (model.geom_type[geom] != mjGEOM_BOX) {
                throw std::invalid_argument("Obstacle geometry is not a box: " + name);
            }
        }
    }

    // Validate the entire update before altering the scene or its collision masks.
    if (dimensions_m) {
        for (int geom : obstacle.geom_ids) {
            for (int axis = 0; axis < 3; ++axis) {
                model.geom_size[3 * geom + axis] = (*dimensions_m)[axis] / 2.0;
            }
        }
    }
    const int mocap = obstacle.mocap_id;
    std::copy(position_m.begin(), position_m.end(), data.mocap_pos + 3 * mocap);
    std::transform(quaternion.begin(), quaternion.end(), data.mocap_quat + 4 * mocap,
                   [norm](double value) { return value / norm; });
    for (const auto& [geom, masks] : obstacle.masks) {
        model.geom_contype[geom] = masks.first;
        model.geom_conaffinity[geom] = masks.second;
    }
    mj_forward(&model, &data);
}

void ObstacleScene::remove(mjModel& model, mjData& data, const std::string& name) const {
    const auto& obstacle = find(name);
    if (name == "target") {
        throw std::invalid_argument("Target cannot be removed as an obstacle");
    }

    std::fill_n(data.mocap_pos + 3 * obstacle.mocap_id, 3, 100.0);
    for (int geom : obstacle.geom_ids) {
        model.geom_contype[geom] = 0;
        model.geom_conaffinity[geom] = 0;
    }
    mj_forward(&model, &data);
}

const ObstacleGeometry& ObstacleScene::find(const std::string& name) const {
    const auto found = std::find_if(obstacles_.begin(), obstacles_.end(), [&](const auto& entry) {
        return entry.first == name;
    });
    if (found == obstacles_.end()) {
        throw std::invalid_argument("Unknown obstacle: " + name);
    }
    return found->second;
}

namespace {

template <typename Value>
std::vector<Value> copyValues(const Value* source, int count) {
    if (count == 0) {
        return {};
    }
    return {source, source + count};
}

template <typename Value>
bool equalValues(const Value* first, const Value* second, int count) {
    return count == 0 || std::equal(first, first + count, second);
}

}  // namespace

ObstacleSnapshot captureObstacleSnapshot(const mjModel& model, const mjData& data) {
    return {
        copyValues(data.mocap_pos, 3 * model.nmocap),
        copyValues(data.mocap_quat, 4 * model.nmocap),
        copyValues(model.geom_size, 3 * model.ngeom),
        copyValues(model.geom_contype, model.ngeom),
        copyValues(model.geom_conaffinity, model.ngeom),
    };
}

void restoreObstacleSnapshot(const ObstacleSnapshot& snapshot, mjModel& model, mjData& data) {
    const auto geoms = static_cast<std::size_t>(model.ngeom);
    const auto mocap_bodies = static_cast<std::size_t>(model.nmocap);
    if (snapshot.mocap_pos.size() != 3 * mocap_bodies ||
        snapshot.mocap_quat.size() != 4 * mocap_bodies ||
        snapshot.geom_size.size() != 3 * geoms ||
        snapshot.geom_contype.size() != geoms || snapshot.geom_conaffinity.size() != geoms) {
        throw std::invalid_argument("Incompatible MuJoCo obstacle snapshot");
    }

    // Commit only after checking all array lengths. FK runs at the next joint check.
    std::copy(snapshot.mocap_pos.begin(), snapshot.mocap_pos.end(), data.mocap_pos);
    std::copy(snapshot.mocap_quat.begin(), snapshot.mocap_quat.end(), data.mocap_quat);
    std::copy(snapshot.geom_size.begin(), snapshot.geom_size.end(), model.geom_size);
    std::copy(snapshot.geom_contype.begin(), snapshot.geom_contype.end(), model.geom_contype);
    std::copy(snapshot.geom_conaffinity.begin(), snapshot.geom_conaffinity.end(),
              model.geom_conaffinity);
}

void copyObstacleState(const mjModel& source_model, const mjData& source_data,
                       mjModel& target_model, mjData& target_data) {
    if (source_model.ngeom != target_model.ngeom || source_model.nmocap != target_model.nmocap) {
        throw std::invalid_argument("Incompatible MuJoCo obstacle scene");
    }
    std::copy_n(source_model.geom_size, 3 * source_model.ngeom, target_model.geom_size);
    std::copy_n(source_model.geom_contype, source_model.ngeom, target_model.geom_contype);
    std::copy_n(source_model.geom_conaffinity, source_model.ngeom, target_model.geom_conaffinity);
    std::copy_n(source_data.mocap_pos, 3 * source_model.nmocap, target_data.mocap_pos);
    std::copy_n(source_data.mocap_quat, 4 * source_model.nmocap, target_data.mocap_quat);
}

bool sameObstacleState(const mjModel& first_model, const mjData& first_data,
                       const mjModel& second_model, const mjData& second_data) {
    const int geoms = first_model.ngeom;
    const int mocap = first_model.nmocap;
    return geoms == second_model.ngeom && mocap == second_model.nmocap &&
           equalValues(first_model.geom_size, second_model.geom_size, 3 * geoms) &&
           equalValues(first_model.geom_contype, second_model.geom_contype, geoms) &&
           equalValues(first_model.geom_conaffinity, second_model.geom_conaffinity, geoms) &&
           equalValues(first_data.mocap_pos, second_data.mocap_pos, 3 * mocap) &&
           equalValues(first_data.mocap_quat, second_data.mocap_quat, 4 * mocap);
}

}  // namespace planning
