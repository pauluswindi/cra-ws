#pragma once

#include "planning/collision/human_geometry.hh"

#include <mujoco/mujoco.h>

#include <map>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace planning {

struct ObstacleGeometry {
    int mocap_id;
    std::vector<int> geom_ids;
    std::map<int, std::pair<int, int>> masks;
};

class ObstacleScene {
public:
    explicit ObstacleScene(const mjModel& model);

    const std::vector<std::pair<std::string, ObstacleGeometry>>& obstacles() const { return obstacles_; }
    void setPose(mjModel& model, mjData& data, const std::string& name, const Point3& position_m,
                 const std::array<double, 4>& quaternion, const std::optional<Point3>& dimensions_m) const;
    void remove(mjModel& model, mjData& data, const std::string& name) const;

private:
    const ObstacleGeometry& find(const std::string& name) const;
    std::vector<std::pair<std::string, ObstacleGeometry>> obstacles_;
};

// Flat MuJoCo arrays owned by a request and safe to send to a worker process.
struct ObstacleSnapshot {
    std::vector<double> mocap_pos;
    std::vector<double> mocap_quat;
    std::vector<double> geom_size;
    std::vector<int> geom_contype;
    std::vector<int> geom_conaffinity;
};

ObstacleSnapshot captureObstacleSnapshot(const mjModel& model, const mjData& data);
void restoreObstacleSnapshot(const ObstacleSnapshot& snapshot, mjModel& model, mjData& data);

// Source and destination are separate collision contexts for the same robot.
void copyObstacleState(const mjModel& source_model, const mjData& source_data,
                       mjModel& target_model, mjData& target_data);
bool sameObstacleState(const mjModel& first_model, const mjData& first_data,
                       const mjModel& second_model, const mjData& second_data);

}  // namespace planning
