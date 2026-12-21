#include "admittance/admittance_component.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <unordered_map>

#include "rclcpp_components/register_node_macro.hpp"

namespace motion {

AdmittanceComponent::AdmittanceComponent(const rclcpp::NodeOptions& options)
: Node("admittance_component", options) {
    const std::string mode_name = declare_parameter<std::string>("mode", "fixed");
    if (mode_name == "fixed") {
        controller_.setMode(AdmittanceController::Mode::Fixed);
    } else if (mode_name == "adaptive") {
        controller_.setMode(AdmittanceController::Mode::Adaptive);
    } else {
        throw std::invalid_argument(
            "Invalid admittance mode '" + mode_name + "' (expected 'fixed' or 'adaptive')"
        );
    }

    publish_servo_command_ = declare_parameter<bool>("publish_servo_command", false);

    const double max_dt_sec = declare_parameter<double>("max_dt_sec", 0.5);
    const double damping_smooth_sec = declare_parameter<double>("damping_smooth_sec", 0.05);
    const double max_vel_rad_s = declare_parameter<double>("max_vel_rad_s", 0.30);

    const double scale_none = declare_parameter<double>("adaptive_damping_scale.none", 1.2);
    const double scale_static =
        declare_parameter<double>("adaptive_damping_scale.static_contact", 0.8);
    const double scale_resistive =
        declare_parameter<double>("adaptive_damping_scale.resistive", 1.4);
    const double scale_assistive =
        declare_parameter<double>("adaptive_damping_scale.assistive", 0.6);

    if (!std::isfinite(scale_none) || scale_none <= 0.0 ||
        !std::isfinite(scale_static) || scale_static <= 0.0 ||
        !std::isfinite(scale_resistive) || scale_resistive <= 0.0 ||
        !std::isfinite(scale_assistive) || scale_assistive <= 0.0) {
        throw std::invalid_argument("all adaptive_damping_scale values must be finite and > 0");
    }

    const double gain_none = declare_parameter<double>("response_gain.none", 0.0);
    const double gain_static = declare_parameter<double>("response_gain.static_contact", 1.0);
    const double gain_resistive = declare_parameter<double>("response_gain.resistive", 1.0);
    const double gain_assistive = declare_parameter<double>("response_gain.assistive", 1.0);

    active_joints_ = declare_parameter<std::vector<std::string>>(
        "active_joints",
        std::vector<std::string>{}
    );
    latest_base_velocity_rad_s_.assign(active_joints_.size(), 0.0);

    for (const auto& joint_name : active_joints_) {
        const std::string prefix = "joints." + joint_name + ".";
        AdmittanceController::JointParams params;
        params.virtual_mass = declare_parameter<double>(prefix + "virtual_mass", 0.50);
        params.damping_fixed = declare_parameter<double>(prefix + "damping_fixed", 5.00);
        params.damping_none = params.damping_fixed * scale_none;
        params.damping_static = params.damping_fixed * scale_static;
        params.damping_resistive = params.damping_fixed * scale_resistive;
        params.damping_assistive = params.damping_fixed * scale_assistive;
        params.gain_none = gain_none;
        params.gain_static = gain_static;
        params.gain_resistive = gain_resistive;
        params.gain_assistive = gain_assistive;
        params.damping_smooth_sec = damping_smooth_sec;
        params.max_vel_rad_s = max_vel_rad_s;
        params.max_dt_sec = max_dt_sec;

        std::string error;
        if (!AdmittanceController::isValidParams(params, error)) {
            RCLCPP_ERROR(
                get_logger(),
                "Invalid admittance config for '%s': %s",
                joint_name.c_str(),
                error.c_str()
            );
            throw std::invalid_argument(
                "Invalid admittance config for '" + joint_name + "': " + error
            );
        }

        controller_.setJointParams(joint_name, params);
        RCLCPP_INFO(
            get_logger(),
            "Admittance[%s] | mass=%.3f damping_fixed=%.3f max_vel=%.3f rad/s",
            joint_name.c_str(),
            params.virtual_mass,
            params.damping_fixed,
            params.max_vel_rad_s
        );
    }

    const auto feedback_qos = rclcpp::QoS(rclcpp::KeepLast(10)).reliable();
    const auto command_qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable();

    interaction_sub_ = create_subscription<msgs::msg::InteractionState>(
        "/motion/interaction_state",
        feedback_qos,
        std::bind(&AdmittanceComponent::InteractionStateCallback, this, std::placeholders::_1)
    );
    base_velocity_sub_ = create_subscription<msgs::msg::SetVelocity>(
        "/motion/base_velocity",
        command_qos,
        std::bind(&AdmittanceComponent::BaseVelocityCallback, this, std::placeholders::_1)
    );
    torque_sub_ = create_subscription<msgs::msg::TorqueEstimate>(
        "/motion/torque_estimate",
        feedback_qos,
        std::bind(&AdmittanceComponent::TorqueEstimateCallback, this, std::placeholders::_1)
    );

    admittance_state_pub_ = create_publisher<msgs::msg::AdmittanceState>(
        "/motion/admittance_state",
        feedback_qos
    );
    servo_velocity_pub_ = create_publisher<msgs::msg::SetVelocity>(
        "/servo/set_velocity",
        command_qos
    );

    RCLCPP_INFO(
        get_logger(),
        "AdmittanceComponent ready | mode=%s | publish_servo_command=%s | active_joints=%zu",
        mode_name.c_str(),
        publish_servo_command_ ? "true" : "false",
        active_joints_.size()
    );
}

void AdmittanceComponent::InteractionStateCallback(
    const msgs::msg::InteractionState::SharedPtr msg
) {
    const size_t count = std::min(msg->name.size(), msg->state.size());
    for (size_t i = 0; i < count; ++i) {
        latest_interaction_state_[msg->name[i]] = msg->state[i];
    }
}

void AdmittanceComponent::BaseVelocityCallback(
    const msgs::msg::SetVelocity::SharedPtr msg
) {
    if (msg->velocities.size() != active_joints_.size()) {
        return;
    }
    latest_base_velocity_rad_s_ = msg->velocities;
}

void AdmittanceComponent::TorqueEstimateCallback(
    const msgs::msg::TorqueEstimate::SharedPtr msg
) {
    const size_t count = std::min(msg->name.size(), msg->tau_ext.size());
    if (count == 0 || active_joints_.empty()) {
        return;
    }

    std::unordered_map<std::string, double> torque_by_joint;
    torque_by_joint.reserve(count);
    for (size_t i = 0; i < count; ++i) {
        torque_by_joint[msg->name[i]] = msg->tau_ext[i];
    }

    const double stamp_sec = rclcpp::Time(msg->header.stamp).seconds();

    msgs::msg::AdmittanceState state_msg;
    state_msg.header = msg->header;

    std::vector<double> servo_velocities;
    servo_velocities.reserve(active_joints_.size());

    for (size_t i = 0; i < active_joints_.size(); ++i) {
        const auto& joint_name = active_joints_[i];
        const auto torque_it = torque_by_joint.find(joint_name);
        if (torque_it == torque_by_joint.end()) {
            continue;
        }

        const auto state_it = latest_interaction_state_.find(joint_name);
        const uint8_t interaction_state =
            (state_it != latest_interaction_state_.end()) ? state_it->second : 0;
        const double base_vel_rad_s =
            (i < latest_base_velocity_rad_s_.size()) ? latest_base_velocity_rad_s_[i] : 0.0;

        const auto output = controller_.updateJoint(
            joint_name,
            torque_it->second,
            interaction_state,
            base_vel_rad_s,
            stamp_sec
        );

        state_msg.name.push_back(joint_name);
        state_msg.tau_adm.push_back(output.tau_adm);
        state_msg.virtual_mass.push_back(output.virtual_mass);
        state_msg.active_damping.push_back(output.active_damping);
        state_msg.vel_adm.push_back(output.vel_adm);
        state_msg.vel_cmd.push_back(output.vel_cmd);
        servo_velocities.push_back(output.vel_cmd);
    }

    if (!state_msg.name.empty()) {
        admittance_state_pub_->publish(state_msg);
    }

    if (publish_servo_command_ && servo_velocities.size() == active_joints_.size()) {
        msgs::msg::SetVelocity command_msg;
        command_msg.header = msg->header;
        command_msg.velocities = servo_velocities;
        servo_velocity_pub_->publish(command_msg);
    }
}

}  // namespace motion

RCLCPP_COMPONENTS_REGISTER_NODE(motion::AdmittanceComponent)
