#pragma once

#include <cstdint>
#include <string>
#include <unordered_map>

namespace motion {

class InteractionStateEstimator {
public:
    enum class State : uint8_t {
        NONE = 0,
        STATIC_CONTACT = 1,
        RESISTIVE = 2,
        ASSISTIVE = 3
    };

    struct JointParams {
        double tau_enter_nm{0.40};
        double tau_exit_nm{0.20};
        double static_vel_min{0.03};
        double debounce_sec{0.04};
        double max_dt_sec{0.5};
    };

    struct Result {
        State state{State::NONE};
        double power_w{0.0};
    };

    static bool isValidParams(const JointParams& params, std::string& error);

    void setJointParams(const std::string& name, const JointParams& params);
    bool hasJoint(const std::string& name) const;

    Result updateJoint(
        const std::string& name,
        double vel_rad_s,
        double tau_ext,
        double stamp_sec
    );

    void reset();

private:
    struct JointEntry {
        JointParams params;
        State active_state{State::NONE};
        State pending_state{State::NONE};
        double pending_elapsed_sec{0.0};
        double last_stamp_sec{0.0};
        bool has_stamp{false};
    };

    std::unordered_map<std::string, JointEntry> entries_;
};

}  // namespace motion
