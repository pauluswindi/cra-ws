#include "feedback/torque_estimator.hpp"

#include <cmath>
#include <stdexcept>

namespace motion {

bool TorqueEstimator::isValidParams(
    const JointParams& params,
    std::string& error
) {
    if (!std::isfinite(params.current_offset) ||
        !std::isfinite(params.friction_coulomb) ||
        !std::isfinite(params.friction_viscous) ||
        !std::isfinite(params.friction_vel_scale) ||
        !std::isfinite(params.current_deadband) ||
        !std::isfinite(params.kt_effective) ||
        !std::isfinite(params.torque_sign)) {
        error = "all parameters must be finite";
        return false;
    }

    if (params.friction_vel_scale <= 0.0) {
        error = "friction_vel_scale must be > 0";
        return false;
    }

    if (params.current_deadband < 0.0) {
        error = "current_deadband must be >= 0";
        return false;
    }

    if (params.kt_effective <= 0.0) {
        error = "kt_effective must be > 0";
        return false;
    }

    if (params.torque_sign != 1.0 && params.torque_sign != -1.0) {
        error = "torque_sign must be +1.0 or -1.0";
        return false;
    }

    return true;
}

void TorqueEstimator::setJointParams(
    const std::string& name,
    const JointParams& params
) {
    std::string error;
    if (!isValidParams(params, error)) {
        throw std::invalid_argument(
            "Invalid TorqueEstimator params for '" + name + "': " + error
        );
    }
    params_[name] = params;
}

bool TorqueEstimator::hasJoint(const std::string& name) const {
    return params_.find(name) != params_.end();
}

TorqueEstimator::Estimate TorqueEstimator::updateJoint(
    const std::string& name,
    double position_rad,
    double vel_filt,
    double current_filt
) const {
    (void)position_rad;  // Reserved for future gravity term.

    const auto it = params_.find(name);
    if (it == params_.end() ||
        !std::isfinite(vel_filt) ||
        !std::isfinite(current_filt)) {
        return Estimate{};
    }

    const JointParams& params = it->second;

    Estimate result;
    result.current_ref =
        params.current_offset +
        params.friction_coulomb * std::tanh(vel_filt / params.friction_vel_scale) +
        params.friction_viscous * vel_filt;
    result.current_delta = current_filt - result.current_ref;

    const double abs_delta = std::abs(result.current_delta);
    if (abs_delta <= params.current_deadband) {
        result.current_deadband = 0.0;
    } else {
        result.current_deadband = std::copysign(
            abs_delta - params.current_deadband,
            result.current_delta
        );
    }

    result.tau_ext = params.torque_sign * params.kt_effective * result.current_deadband;
    return result;
}

}  // namespace motion
