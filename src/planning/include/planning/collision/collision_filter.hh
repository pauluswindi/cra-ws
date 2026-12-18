#pragma once

#include "planning/collision/human_geometry.hh"
#include "planning/joint_state.hh"

#include <mujoco/mujoco.h>

#include <cstdint>
#include <functional>
#include <map>
#include <optional>
#include <string>
#include <string_view>
#include <tuple>
#include <utility>

namespace planning {

struct ArmModelInfo {
    std::array<int, 5> joint_ids;
    std::array<int, 5> qpos_addresses;
    JointState lower;
    JointState upper;
    std::array<bool, 5> limited;
    int base_id;
    std::vector<int> robot_geoms;
};

ArmModelInfo describeArmModel(const mjModel& model, const std::vector<std::string>& joint_names);
void initializeCollisionMargins(mjModel& model, mjData& data, double margin_m);

bool setJointConfiguration(const mjModel& model, mjData& data, const JointState& joints,
                           const std::array<int, 5>& qpos_addresses, const JointState& lower,
                           const JointState& upper, const std::array<bool, 5>& limited);

struct RobotContact {
    int geom1;
    int geom2;
    double distance;
    Point3 position;
    Point3 normal;
};

std::vector<RobotContact> robotContacts(const mjData& data, const std::vector<int>& robot_geoms,
                                        double margin_m, bool first_only);

enum class StateIssue { None, HumanDataUnknown, InvalidJoints, Contact, HumanNear, HumanGeometryUnknown };

struct HumanClearance {
    enum class Status { Far, Near, Unknown };
    Status status;
    std::optional<double> clearance_m;
};

struct StateCertificate {
    StateIssue issue;
    std::optional<RobotContact> contact;
    std::optional<double> human_clearance_m;
    std::optional<std::string> human_robot_geom;
};

StateCertificate certifyRobotState(
    const mjData& data, const std::vector<int>& robot_geoms, double safety_margin_m,
    bool human_obstacles_enabled, const std::function<bool()>& human_ready,
    const std::function<bool()>& configure_joints,
    const std::function<HumanClearance()>& human_clearance);

bool humanObservationFresh(std::string_view status, std::optional<double> received_at_s,
                           std::optional<double> expires_at_s, double now_s, double timeout_s);

struct EdgeCheck {
    enum class Status { Clear, InvalidInput, StateInvalid, SceneChanged };
    Status status;
    std::int64_t sample_index = 0;
    std::int64_t sample_count = 0;
    double fraction = 0;
};

// Includes both endpoints. A certificate belongs to one scene revision.
EdgeCheck checkEdge(const JointState& start, const JointState& goal, double max_joint_step_rad,
                    const std::function<bool(const JointState&)>& state_valid,
                    const std::function<bool()>& revision_current);

struct MarginState {
    std::string status;
    double clearance_m;
    std::map<std::tuple<int, std::int64_t, int>, double> pairs;
};

struct ContactState {
    std::string status;
    std::vector<std::pair<std::pair<int, int>, double>> pairs;
    double min_distance;
};

bool nonWorseningPairs(const MarginState& before, const MarginState& after, double margin_m);
bool checkMarginTransition(
    const JointState& start, const JointState& goal, double max_joint_step_rad, double margin_m,
    const std::function<std::optional<MarginState>(const JointState&)>& state_at,
    const std::function<bool()>& revision_current, const std::function<bool()>& human_ready
);
bool checkContactTransition(
    const JointState& start, const JointState& goal, double max_joint_step_rad, double margin_m,
    std::optional<ContactState> initial,
    const std::function<std::optional<ContactState>(const JointState&)>& state_at,
    const std::function<bool()>& revision_current
);

}  // namespace planning
