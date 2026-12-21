#pragma once

#include <cstdint>
#include <string>
#include <unordered_map>

namespace motion {

class AdmittanceController {
public:
    enum class Mode {
        Fixed,
        Adaptive
    };

    struct JointParams {
        double virtual_mass{0.50};
        double damping_fixed{5.00};
        double damping_none{6.00};
        double damping_static{4.00};
        double damping_resistive{7.00};
        double damping_assistive{3.00};
        double gain_none{0.0};
        double gain_static{1.0};
        double gain_resistive{1.0};
        double gain_assistive{1.0};
        double damping_smooth_sec{0.05};
        double max_vel_rad_s{0.30};
        double max_dt_sec{0.5};
    };

    struct Output {
        double tau_adm{0.0};
        double virtual_mass{0.0};
        double active_damping{0.0};
        double vel_adm{0.0};
        double vel_cmd{0.0};
    };

    static bool isValidParams(const JointParams& params, std::string& error);

    void setMode(Mode mode);
    Mode mode() const;

    void setJointParams(const std::string& name, const JointParams& params);
    bool hasJoint(const std::string& name) const;

    Output updateJoint(
        const std::string& name,
        double tau_ext,
        uint8_t interaction_state,
        double base_vel_rad_s,
        double stamp_sec
    );

    void reset();

private:
    struct JointEntry {
        JointParams params;
        double active_damping{5.00};
        double vel_adm{0.0};
        double last_stamp_sec{0.0};
        bool has_stamp{false};
        bool initialized{false};
    };

    double selectTargetDamping(const JointParams& params, uint8_t interaction_state) const;
    double selectResponseGain(const JointParams& params, uint8_t interaction_state) const;

    Mode mode_{Mode::Fixed};
    std::unordered_map<std::string, JointEntry> entries_;
};

}  // namespace motion
