#include "feedback/interaction_state_estimator.hpp"

#include <cmath>
#include <limits>
#include <stdexcept>

namespace motion {

bool InteractionStateEstimator::isValidParams(
    const JointParams& params,
    std::string& error
) {
    if (!std::isfinite(params.tau_enter_nm) ||
        !std::isfinite(params.tau_exit_nm) ||
        !std::isfinite(params.static_vel_min) ||
        !std::isfinite(params.debounce_sec) ||
        !std::isfinite(params.max_dt_sec)) {
        error = "all parameters must be finite";
        return false;
    }

    if (params.tau_enter_nm <= 0.0) {
        error = "tau_enter_nm must be > 0";
        return false;
    }

    if (params.tau_exit_nm < 0.0 || params.tau_exit_nm > params.tau_enter_nm) {
        error = "tau_exit_nm must satisfy 0 <= exit <= enter";
        return false;
    }

    if (params.static_vel_min < 0.0) {
        error = "static_vel_min must be >= 0";
        return false;
    }

    if (params.debounce_sec < 0.0) {
        error = "debounce_sec must be >= 0";
        return false;
    }

    if (params.max_dt_sec <= 0.0) {
        error = "max_dt_sec must be > 0";
        return false;
    }

    return true;
}

void InteractionStateEstimator::setJointParams(
    const std::string& name,
    const JointParams& params
) {
    std::string error;
    if (!isValidParams(params, error)) {
        throw std::invalid_argument(
            "Invalid InteractionStateEstimator params for '" + name + "': " + error
        );
    }

    JointEntry& entry = entries_[name];
    entry.params = params;
    entry.active_state = State::NONE;
    entry.pending_state = State::NONE;
    entry.pending_elapsed_sec = 0.0;
    entry.last_stamp_sec = 0.0;
    entry.has_stamp = false;
}

bool InteractionStateEstimator::hasJoint(const std::string& name) const {
    return entries_.find(name) != entries_.end();
}

InteractionStateEstimator::Result InteractionStateEstimator::updateJoint(
    const std::string& name,
    double vel_rad_s,
    double tau_ext,
    double stamp_sec
) {
    const auto it = entries_.find(name);
    if (it == entries_.end()) {
        return Result{};
    }

    JointEntry& entry = it->second;
    if (!std::isfinite(vel_rad_s) || !std::isfinite(tau_ext)) {
        return Result{entry.active_state, 0.0};
    }

    const JointParams& params = entry.params;

    double dt_sec = std::numeric_limits<double>::quiet_NaN();
    if (std::isfinite(stamp_sec)) {
        if (entry.has_stamp) {
            dt_sec = stamp_sec - entry.last_stamp_sec;
        }
        entry.last_stamp_sec = stamp_sec;
        entry.has_stamp = true;
    }

    if (!std::isfinite(dt_sec) || dt_sec < 0.0 || dt_sec > params.max_dt_sec) {
        entry.pending_elapsed_sec = 0.0;
        dt_sec = 0.0;
    }

    const double power_w = tau_ext * vel_rad_s;
    const double abs_tau = std::abs(tau_ext);
    const bool in_contact = (entry.active_state == State::NONE)
        ? (abs_tau >= params.tau_enter_nm)
        : (abs_tau > params.tau_exit_nm);

    State candidate_state = State::NONE;
    if (in_contact) {
        if (std::abs(vel_rad_s) < params.static_vel_min) {
            candidate_state = State::STATIC_CONTACT;
        } else if (power_w < 0.0) {
            candidate_state = State::RESISTIVE;
        } else if (power_w > 0.0) {
            candidate_state = State::ASSISTIVE;
        } else {
            candidate_state = State::STATIC_CONTACT;
        }
    }

    if (candidate_state == entry.active_state) {
        entry.pending_state = entry.active_state;
        entry.pending_elapsed_sec = 0.0;
    } else if (params.debounce_sec <= 0.0) {
        entry.active_state = candidate_state;
        entry.pending_state = candidate_state;
        entry.pending_elapsed_sec = 0.0;
    } else {
        if (candidate_state != entry.pending_state) {
            entry.pending_state = candidate_state;
            entry.pending_elapsed_sec = dt_sec;
        } else {
            entry.pending_elapsed_sec += dt_sec;
        }

        if (entry.pending_elapsed_sec >= params.debounce_sec) {
            entry.active_state = candidate_state;
            entry.pending_elapsed_sec = 0.0;
        }
    }

    return Result{entry.active_state, power_w};
}

void InteractionStateEstimator::reset() {
    for (auto& kv : entries_) {
        JointEntry& entry = kv.second;
        entry.active_state = State::NONE;
        entry.pending_state = State::NONE;
        entry.pending_elapsed_sec = 0.0;
        entry.last_stamp_sec = 0.0;
        entry.has_stamp = false;
    }
}

}  // namespace motion
