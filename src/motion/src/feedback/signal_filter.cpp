#include "feedback/signal_filter.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace motion {

namespace {
constexpr double kPi = 3.14159265358979323846;
}  // namespace

void SignalFilter::ScalarLpf::reset() {
    value = 0.0;
    initialized = false;
}

double SignalFilter::ScalarLpf::update(
    double raw_value,
    double dt_sec,
    double cutoff_hz,
    double max_dt_sec
) {
    if (!std::isfinite(raw_value)) {
        return initialized ? value : 0.0;
    }

    if (!initialized || !std::isfinite(dt_sec) || dt_sec < 0.0 || dt_sec > max_dt_sec) {
        value = raw_value;
        initialized = true;
        return value;
    }

    if (cutoff_hz <= 0.0) {
        value = raw_value;
        return value;
    }

    if (dt_sec == 0.0) {
        return value;
    }

    const double smoothing_alpha = std::clamp(
        1.0 - std::exp(-2.0 * kPi * cutoff_hz * dt_sec),
        0.0,
        1.0
    );
    value += smoothing_alpha * (raw_value - value);
    return value;
}

SignalFilter::SignalFilter(const Config& config)
: config_(config) {}

SignalFilter::FilteredSample SignalFilter::updateJoint(
    const std::string& name,
    double position,
    double velocity,
    double current,
    double stamp_sec
) {
    JointState& joint_state = states_[name];

    double dt_sec = std::numeric_limits<double>::quiet_NaN();
    if (std::isfinite(stamp_sec)) {
        if (joint_state.has_stamp) {
            dt_sec = stamp_sec - joint_state.last_stamp_sec;
        }
        joint_state.last_stamp_sec = stamp_sec;
        joint_state.has_stamp = true;
    }

    FilteredSample filtered;
    filtered.position = position;
    filtered.velocity = joint_state.velocity.update(
        velocity, dt_sec, config_.velocity_cutoff_hz, config_.max_dt_sec
    );
    filtered.current = joint_state.current.update(
        current, dt_sec, config_.current_cutoff_hz, config_.max_dt_sec
    );
    return filtered;
}

void SignalFilter::reset() {
    states_.clear();
}

const SignalFilter::Config& SignalFilter::config() const {
    return config_;
}

}  // namespace motion
