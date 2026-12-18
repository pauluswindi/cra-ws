#include "planning/collision/collision_context.hh"
#include "planning/path/goal_selection.hh"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iterator>
#include <stdexcept>

namespace planning {
namespace {

mjModel* loadModel(const std::string& path) {
    char error[1024]{};
    auto* model = mj_loadXML(path.c_str(), nullptr, error, sizeof(error));
    if (!model)
        throw std::invalid_argument("Cannot load robot model: " + std::string(error));
    return model;
}

void validateSettings(const CollisionSettings& settings) {
    if (!std::isfinite(settings.static_margin_m) || settings.static_margin_m < 0 ||
        !std::isfinite(settings.human_margin_m) || settings.human_margin_m < 0 ||
        !std::isfinite(settings.human_revision_deadband_m) ||
        settings.human_revision_deadband_m < 0 ||
        !std::isfinite(settings.max_joint_step_rad) || settings.max_joint_step_rad <= 0) {
        throw std::invalid_argument("Invalid collision settings");
    }
}

bool pointWithin(const Point3& a, const Point3& b, double tol) {
    const double dx = a[0] - b[0], dy = a[1] - b[1], dz = a[2] - b[2];
    return dx * dx + dy * dy + dz * dz <= tol * tol;
}

bool capsulesWithin(const std::vector<HumanCapsule>& a, const std::vector<HumanCapsule>& b,
                    double tol) {
    if (a.size() != b.size())
        return false;
    return std::equal(a.begin(), a.end(), b.begin(),
                      [tol](const HumanCapsule& x, const HumanCapsule& y) {
                          if (x.body_id != y.body_id || x.segment_id != y.segment_id)
                              return false;
                          if (tol <= 0.)
                              return x.start == y.start && x.end == y.end && x.radius == y.radius;
                          return pointWithin(x.start, y.start, tol) &&
                                 pointWithin(x.end, y.end, tol) &&
                                 std::abs(x.radius - y.radius) <= tol;
                      });
}

} // namespace

double monotonicSeconds() {
    return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch())
        .count();
}

Point3 CollisionContext::project(const JointState& joints, const std::string& body_name) {
    const int body = mj_name2id(model_.get(), mjOBJ_BODY, body_name.c_str());
    if (body < 0)
        throw std::invalid_argument("Projection body not found: " + body_name);
    Eigen::Matrix3d conversion;
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j)
            conversion(i, j) = robot_from_mujoco_[i][j];
    }
    const auto position = projectJointConfiguration(
        *model_, *data_, arm_.qpos_addresses,
        PositionKinematics{arm_.base_id, body, conversion, arm_.joint_ids}, joints);
    return {position.x(), position.y(), position.z()};
}

JointState CollisionContext::currentJoints() const {
    JointState joints;
    for (std::size_t i = 0; i < joints.size(); ++i)
        joints[i] = data_->qpos[arm_.qpos_addresses[i]];
    return joints;
}

std::optional<JointState> CollisionContext::advanceIk(PositionIkSearch& search,
                                                      const std::string& body_name) {
    const int body = mj_name2id(model_.get(), mjOBJ_BODY, body_name.c_str());
    if (body < 0)
        throw std::invalid_argument("IK body not found: " + body_name);
    Eigen::Matrix3d conversion;
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j)
            conversion(i, j) = robot_from_mujoco_[i][j];
    }
    const auto solution =
        search.advance(*model_, *data_, {arm_.base_id, body, conversion, arm_.joint_ids},
                       arm_.qpos_addresses, arm_.lower, arm_.upper, arm_.limited);
    if (!solution)
        return std::nullopt;
    JointState joints;
    std::copy_n(solution->data(), joints.size(), joints.begin());
    return joints;
}

CollisionContext::CollisionContext(const std::string& model_path,
                                   const std::vector<std::string>& joint_names,
                                   CollisionSettings settings, Rotation3 conversion)
    : model_(loadModel(model_path), mj_deleteModel),
      data_(mj_makeData(model_.get()), mj_deleteData), arm_(describeArmModel(*model_, joint_names)),
      settings_(settings), robot_from_mujoco_(conversion), obstacles_(*model_) {
    validateSettings(settings_);
    if (!data_)
        throw std::runtime_error("Cannot allocate MuJoCo collision data");
    for (int geom : arm_.robot_geoms)
        boxes_.emplace_back(geom, geometryLocalBox(*model_, geom));
    initializeCollisionMargins(*model_, *data_, settings_.static_margin_m);
}

CollisionContext::CollisionContext(Model model, Data data, ArmModelInfo arm,
                                   CollisionSettings settings, Rotation3 conversion)
    : model_(std::move(model)), data_(std::move(data)), arm_(std::move(arm)), settings_(settings),
      robot_from_mujoco_(conversion), obstacles_(*model_) {
    for (int geom : arm_.robot_geoms)
        boxes_.emplace_back(geom, geometryLocalBox(*model_, geom));
}

std::unique_ptr<CollisionContext> CollisionContext::clone() const {
    Model model(mj_copyModel(nullptr, model_.get()), mj_deleteModel);
    if (!model)
        throw std::runtime_error("Cannot copy MuJoCo collision model");
    Data data(mj_makeData(model.get()), mj_deleteData);
    if (!data || !mj_copyData(data.get(), model.get(), data_.get())) {
        throw std::runtime_error("Cannot copy MuJoCo collision data");
    }
    auto copy = std::unique_ptr<CollisionContext>(new CollisionContext(
        std::move(model), std::move(data), arm_, settings_, robot_from_mujoco_));
    // Preserve masks from the original model, including currently removed obstacles.
    copy->obstacles_ = obstacles_;
    copy->human_ = human_;
    copy->revision_capsules_ = revision_capsules_;
    copy->human_checks_ = human_checks_;
    copy->precise_clearance_ = precise_clearance_;
    copy->revision_ = revision_;
    return copy;
}

std::unique_ptr<CollisionContext> CollisionContext::withSamplingStep(double step_rad) const {
    if (!std::isfinite(step_rad) || step_rad <= 0.)
        throw std::invalid_argument("Invalid collision sampling step");
    auto result = clone();
    result->settings_.max_joint_step_rad = std::min(settings_.max_joint_step_rad, step_rad);
    return result;
}

std::unique_ptr<CollisionContext>
CollisionContext::copyOf(const mjModel& source_model, const mjData& source_data,
                         const std::vector<std::string>& joint_names, CollisionSettings settings,
                         Rotation3 conversion, const HumanSnapshot& human, bool checks_enabled,
                         std::int64_t revision) {
    validateSettings(settings);
    Model model(mj_copyModel(nullptr, &source_model), mj_deleteModel);
    if (!model)
        throw std::runtime_error("Cannot copy collision model");
    Data data(mj_makeData(model.get()), mj_deleteData);
    if (!data || !mj_copyData(data.get(), model.get(), &source_data)) {
        throw std::runtime_error("Cannot copy collision data");
    }
    auto arm = describeArmModel(*model, joint_names);
    auto context = std::unique_ptr<CollisionContext>(new CollisionContext(
        std::move(model), std::move(data), std::move(arm), settings, conversion));
    context->observeHuman(human, checks_enabled);
    context->revision_ = revision;
    return context;
}

void CollisionContext::observeHuman(const HumanSnapshot& observation, bool checks_enabled) {
    auto updated = observation;
    if (updated.observation.status == "OBSERVED") {
        const auto canonical = canonicalCapsules(updated.capsules);
        if (canonical)
            updated.capsules = *canonical;
        else
            updated = {{"UNKNOWN", "INVALID_GEOMETRY", std::nullopt}, {}};
    }
    const bool exact_changed =
        human_checks_ != checks_enabled ||
        (checks_enabled &&
         (human_.observation.status != updated.observation.status ||
          !capsulesWithin(human_.capsules, updated.capsules, 0.)));
    const bool revision_changed =
        human_checks_ != checks_enabled ||
        (checks_enabled &&
         (human_.observation.status != updated.observation.status ||
          !capsulesWithin(revision_capsules_, updated.capsules,
                          settings_.human_revision_deadband_m)));
    human_ = std::move(updated);
    human_checks_ = checks_enabled;
    // Live safety checks always see exact geometry; only search revision uses deadband.
    if (exact_changed)
        clearStateCache();
    if (revision_changed) {
        revision_capsules_ = human_.capsules;
        ++revision_;
    }
}

void CollisionContext::restore(const ObstacleSnapshot& obstacles, const HumanSnapshot& human,
                               bool checks_enabled, std::int64_t revision) {
    restoreObstacleSnapshot(obstacles, *model_, *data_);
    observeHuman(human, checks_enabled);
    revision_capsules_ = human_.capsules;
    revision_ = revision;
    clearStateCache();
}

void CollisionContext::setObstacle(const std::string& name, const Point3& position,
                                   const std::array<double, 4>& quaternion,
                                   std::optional<Point3> size) {
    obstacles_.setPose(*model_, *data_, name, position, quaternion, size);
    ++revision_;
    clearStateCache();
}

void CollisionContext::removeObstacle(const std::string& name) {
    obstacles_.remove(*model_, *data_, name);
    ++revision_;
    clearStateCache();
}

bool CollisionContext::ready() const {
    const auto& observation = human_.observation;
    if (!observation.expires_at || monotonicSeconds() > *observation.expires_at)
        return false;
    if (human_checks_)
        return observation.status == "OBSERVED";
    return human_.capsules.empty() &&
           (observation.status == "EMPTY" || observation.status == "SIMULATION_CAMERA_OPTIONAL");
}

std::unique_ptr<CollisionContext> CollisionContext::withClearancePreference(double clearance_m,
                                                                            double step_rad) const {
    if (!std::isfinite(clearance_m) || clearance_m < settings_.human_margin_m ||
        !std::isfinite(step_rad) || step_rad <= 0.) {
        throw std::invalid_argument("Preference cannot reduce the mandatory clearance");
    }
    auto copy = clone();
    copy->settings_.human_margin_m = clearance_m;
    copy->settings_.max_joint_step_rad = std::min(settings_.max_joint_step_rad, step_rad);
    copy->precise_clearance_ = true;
    return copy;
}

std::optional<RobotClearance> CollisionContext::humanClearance(const JointState& joints,
                                                               bool include_pairs) {
    if (!ready() || !human_checks_ ||
        !setJointConfiguration(*model_, *data_, joints, arm_.qpos_addresses, arm_.lower, arm_.upper,
                               arm_.limited))
        return std::nullopt;
    std::vector<CapsuleSegment> capsules;
    for (const auto& capsule : human_.capsules)
        capsules.push_back({capsule.start, capsule.end, capsule.radius});
    const auto report = robotHumanClearance(*model_, *data_, arm_.base_id, boxes_, capsules,
                                            robot_from_mujoco_, include_pairs);
    return ready() ? report : std::nullopt;
}

Point3 CollisionContext::worldFromRobot(const Point3& point) const {
    Point3 local{}, world{};
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j)
            local[i] += robot_from_mujoco_[j][i] * point[j];
    }
    for (int i = 0; i < 3; ++i) {
        world[i] = data_->xpos[3 * arm_.base_id + i];
        for (int j = 0; j < 3; ++j)
            world[i] += data_->xmat[9 * arm_.base_id + 3 * i + j] * local[j];
    }
    return world;
}

Point3 CollisionContext::geometryWorldPosition(const JointState& joints, const std::string& name) {
    const int geom = mj_name2id(model_.get(), mjOBJ_GEOM, name.c_str());
    if (geom < 0 || !setJointConfiguration(*model_, *data_, joints, arm_.qpos_addresses, arm_.lower,
                                           arm_.upper, arm_.limited))
        throw std::invalid_argument("Invalid geometry projection");
    return {data_->geom_xpos[3 * geom], data_->geom_xpos[3 * geom + 1],
            data_->geom_xpos[3 * geom + 2]};
}

std::string CollisionContext::geometryName(int geom_id) const {
    const char* name = mj_id2name(model_.get(), mjOBJ_GEOM, geom_id);
    return name ? name : "";
}

std::vector<std::string> CollisionContext::obstacleNames() const {
    std::vector<std::string> names;
    for (const auto& [name, geometry] : obstacles_.obstacles()) {
        if (name.rfind("obstacle_", 0) == 0)
            names.push_back(name);
    }
    std::sort(names.begin(), names.end());
    return names;
}

void CollisionContext::clearStateCache() {
    state_cache_.clear();
    cache_order_.clear();
}
void CollisionContext::rememberState(const StateKey& key, const StateCertificate& certificate) {
    if (!settings_.state_cache_capacity)
        return;
    cache_order_.push_back(key);
    state_cache_.emplace(key, std::make_pair(certificate, std::prev(cache_order_.end())));
    while (state_cache_.size() > settings_.state_cache_capacity) {
        state_cache_.erase(cache_order_.front());
        cache_order_.pop_front();
    }
}

StateCertificate CollisionContext::state(const JointState& joints, bool precise_clearance) {
    if (!ready())
        return {StateIssue::HumanDataUnknown, std::nullopt, std::nullopt};
    const bool finite = std::all_of(joints.begin(), joints.end(),
                                    [](double value) { return std::isfinite(value); });
    if (!finite)
        return {StateIssue::InvalidJoints, std::nullopt, std::nullopt};
    const StateKey key{joints, precise_clearance || precise_clearance_};
    const auto cached = state_cache_.find(key);
    if (cached != state_cache_.end()) {
        cache_order_.splice(cache_order_.end(), cache_order_, cached->second.second);
        if (!ready())
            return {StateIssue::HumanDataUnknown, std::nullopt, std::nullopt};
        return cached->second.first;
    }
    std::optional<std::string> human_geom;
    auto certificate = certifyRobotState(
        *data_, arm_.robot_geoms, settings_.static_margin_m, human_checks_,
        [this] { return ready(); },
        [&] {
            return setJointConfiguration(*model_, *data_, joints, arm_.qpos_addresses, arm_.lower,
                                         arm_.upper, arm_.limited);
        },
        [&] {
            std::vector<CapsuleSegment> capsules;
            capsules.reserve(human_.capsules.size());
            for (const auto& capsule : human_.capsules) {
                capsules.push_back({capsule.start, capsule.end, capsule.radius});
            }
            const auto nearest =
                robotHumanClearance(*model_, *data_, arm_.base_id, boxes_, capsules,
                                    robot_from_mujoco_, precise_clearance || precise_clearance_);
            if (!ready() || !nearest) {
                return HumanClearance{HumanClearance::Status::Unknown, std::nullopt};
            }
            if (const char* name = mj_id2name(model_.get(), mjOBJ_GEOM, nearest->geom_id))
                human_geom = name;
            const double clearance = nearest->nearest.clearance_m;
            return HumanClearance{clearance <= settings_.human_margin_m
                                      ? HumanClearance::Status::Near
                                      : HumanClearance::Status::Far,
                                  clearance};
        });
    if (!ready())
        return {StateIssue::HumanDataUnknown, std::nullopt, std::nullopt};
    certificate.human_robot_geom = std::move(human_geom);
    rememberState(key, certificate);
    return certificate;
}

EdgeCheck CollisionContext::edge(const JointState& start, const JointState& goal) {
    const auto revision = revision_;
    return checkEdge(
        start, goal, settings_.max_joint_step_rad,
        [this](const JointState& joints) { return state(joints).issue == StateIssue::None; },
        [this, revision] { return revision_ == revision; });
}

} // namespace planning
