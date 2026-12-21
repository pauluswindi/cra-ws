#pragma once

#include <string>
#include <unordered_map>

namespace motion {

class TorqueEstimator {
public:
    struct JointParams {
        double current_offset{0.0};
        double friction_coulomb{0.0};
        double friction_viscous{0.0};
        double friction_vel_scale{0.02};
        double current_deadband{0.0};
        double kt_effective{3.5};
        double torque_sign{-1.0};
    };

    struct Estimate {
        double current_ref{0.0};
        double current_delta{0.0};
        double current_deadband{0.0};
        double tau_ext{0.0};
    };

    static bool isValidParams(const JointParams& params, std::string& error);

    void setJointParams(const std::string& name, const JointParams& params);
    bool hasJoint(const std::string& name) const;

    Estimate updateJoint(
        const std::string& name,
        double position_rad,
        double vel_filt,
        double current_filt
    ) const;

private:
    std::unordered_map<std::string, JointParams> params_;
};

}  // namespace motion
