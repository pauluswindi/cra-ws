#pragma once

#include <string>
#include <unordered_map>

namespace motion {

class SignalFilter {
public:
    struct Config {
        double current_cutoff_hz{5.0};
        double velocity_cutoff_hz{5.0};
        double max_dt_sec{0.5};
    };

    struct FilteredSample {
        double position{0.0};
        double velocity{0.0};
        double current{0.0};
    };

    SignalFilter() = default;
    explicit SignalFilter(const Config& config);

    FilteredSample updateJoint(
        const std::string& name,
        double position,
        double velocity,
        double current,
        double stamp_sec
    );

    void reset();
    const Config& config() const;

private:
    struct ScalarLpf {
        double value{0.0};
        bool initialized{false};

        void reset();
        double update(double raw_value, double dt_sec, double cutoff_hz, double max_dt_sec);
    };

    struct JointState {
        ScalarLpf velocity;
        ScalarLpf current;
        double last_stamp_sec{0.0};
        bool has_stamp{false};
    };

    Config config_;
    std::unordered_map<std::string, JointState> states_;
};

}  // namespace motion
