#include "admittance/admittance_controller.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace motion {

namespace {
constexpr uint8_t kStateNone = 0;
constexpr uint8_t kStateStaticContact = 1;
constexpr uint8_t kStateResistive = 2;
constexpr uint8_t kStateAssistive = 3;
}  // namespace

bool AdmittanceController::isValidParams(
    const JointParams& params,
    std::string& error
) {
    if (!std::isfinite(params.virtual_mass) ||
        !std::isfinite(params.damping_fixed) ||
        !std::isfinite(params.damping_none) ||
        !std::isfinite(params.damping_static) ||
        !std::isfinite(params.damping_resistive) ||
        !std::isfinite(params.damping_assistive) ||
        !std::isfinite(params.gain_none) ||
        !std::isfinite(params.gain_static) ||
        !std::isfinite(params.gain_resistive) ||
        !std::isfinite(params.gain_assistive) ||
        !std::isfinite(params.damping_smooth_sec) ||
        !std::isfinite(params.max_vel_rad_s) ||
        !std::isfinite(params.max_dt_sec)) {
        error = "all parameters must be finite";
        return false;
    }

    if (params.virtual_mass <= 0.0) {
        error = "virtual_mass must be > 0";
        return false;
    }

    if (params.damping_fixed <= 0.0 ||
        params.damping_none <= 0.0 ||
        params.damping_static <= 0.0 ||
        params.damping_resistive <= 0.0 ||
        params.damping_assistive <= 0.0) {
        error = "all damping parameters must be > 0";
        return false;
    }

    if (params.gain_none < 0.0 ||
        params.gain_static < 0.0 ||
        params.gain_resistive < 0.0 ||
        params.gain_assistive < 0.0) {
        error = "all response_gain parameters must be >= 0";
        return false;
    }

    if (params.damping_smooth_sec < 0.0) {
        error = "damping_smooth_sec must be >= 0";
        return false;
    }

    if (params.max_vel_rad_s <= 0.0) {
        error = "max_vel_rad_s must be > 0";
        return false;
    }

    if (params.max_dt_sec <= 0.0) {
        error = "max_dt_sec must be > 0";
        return false;
    }

    return true;
}

void AdmittanceController::setMode(Mode mode) {
    mode_ = mode;
}

AdmittanceController::Mode AdmittanceController::mode() const {
    return mode_;
}

void AdmittanceController::setJointParams(
    const std::string& name,
    const JointParams& params
) {
    std::string error;
    if (!isValidParams(params, error)) {
        throw std::invalid_argument(
            "Invalid AdmittanceController params for '" + name + "': " + error
        );
    }

    JointEntry& entry = entries_[name];
    entry.params = params;
    entry.active_damping = (mode_ == Mode::Fixed)
        ? params.damping_fixed
        : params.damping_none;
    entry.vel_adm = 0.0;
    entry.last_stamp_sec = 0.0;
    entry.has_stamp = false;
    entry.initialized = false;
}

bool AdmittanceController::hasJoint(const std::string& name) const {
    return entries_.find(name) != entries_.end();
}

double AdmittanceController::selectTargetDamping(
    const JointParams& params,
    uint8_t interaction_state
) const {
    if (mode_ == Mode::Fixed) {
        return params.damping_fixed;
    }

    switch (interaction_state) {
        case kStateStaticContact:
            return params.damping_static;
        case kStateResistive:
            return params.damping_resistive;
        case kStateAssistive:
            return params.damping_assistive;
        case kStateNone:
        default:
            return params.damping_none;
    }
}

double AdmittanceController::selectResponseGain(
    const JointParams& params,
    uint8_t interaction_state
) const {
    if (mode_ == Mode::Fixed) {
        return 1.0;
    }

    switch (interaction_state) {
        case kStateStaticContact:
            return params.gain_static;
        case kStateResistive:
            return params.gain_resistive;
        case kStateAssistive:
            return params.gain_assistive;
        case kStateNone:
        default:
            return params.gain_none;
    }
}

AdmittanceController::Output AdmittanceController::updateJoint(
    const std::string& name,
    double tau_ext,
    uint8_t interaction_state,
    double base_vel_rad_s,
    double stamp_sec
) {
    const auto it = entries_.find(name);
    if (it == entries_.end() ||
        !std::isfinite(tau_ext) ||
        !std::isfinite(base_vel_rad_s)) {
        return Output{};
    }

    JointEntry& entry = it->second;
    const JointParams& params = entry.params;
    const double target_damping = selectTargetDamping(params, interaction_state);
    const double gain = selectResponseGain(params, interaction_state);
    const double tau_adm = gain * tau_ext;

    double dt_sec = std::numeric_limits<double>::quiet_NaN();
    if (std::isfinite(stamp_sec)) {
        if (entry.has_stamp) {
            dt_sec = stamp_sec - entry.last_stamp_sec;
        }
        entry.last_stamp_sec = stamp_sec;
        entry.has_stamp = true;
    }

    if (!entry.initialized || !std::isfinite(dt_sec) || dt_sec < 0.0 || dt_sec > params.max_dt_sec) {
        entry.vel_adm = 0.0;
        entry.active_damping = target_damping;
        entry.initialized = true;
    } else if (dt_sec > 0.0) {
        if (params.damping_smooth_sec <= 0.0) {
            entry.active_damping = target_damping;
        } else {
            const double smoothing_alpha = std::clamp(
                1.0 - std::exp(-dt_sec / params.damping_smooth_sec),
                0.0,
                1.0
            );
            entry.active_damping +=
                smoothing_alpha * (target_damping - entry.active_damping);
        }

        const double decay_factor = std::exp(
            -(entry.active_damping / params.virtual_mass) * dt_sec
        );
        const double steady_vel = tau_adm / entry.active_damping;
        const double updated_vel =
            decay_factor * entry.vel_adm + (1.0 - decay_factor) * steady_vel;

        entry.vel_adm = std::clamp(
            updated_vel,
            -params.max_vel_rad_s,
            params.max_vel_rad_s
        );
    }

    const double vel_cmd = std::clamp(
        base_vel_rad_s + entry.vel_adm,
        -params.max_vel_rad_s,
        params.max_vel_rad_s
    );

    Output out;
    out.tau_adm = tau_adm;
    out.virtual_mass = params.virtual_mass;
    out.active_damping = entry.active_damping;
    out.vel_adm = entry.vel_adm;
    out.vel_cmd = vel_cmd;
    return out;
}

void AdmittanceController::reset() {
    for (auto& kv : entries_) {
        JointEntry& entry = kv.second;
        entry.active_damping = (mode_ == Mode::Fixed)
            ? entry.params.damping_fixed
            : entry.params.damping_none;
        entry.vel_adm = 0.0;
        entry.last_stamp_sec = 0.0;
        entry.has_stamp = false;
        entry.initialized = false;
    }
}

}  // namespace motion
