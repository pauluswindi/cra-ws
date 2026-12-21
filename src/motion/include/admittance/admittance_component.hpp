#pragma once

#include <cstdint>
#include <string>
#include <unordered_map>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include "admittance/admittance_controller.hpp"
#include "msgs/msg/admittance_state.hpp"
#include "msgs/msg/interaction_state.hpp"
#include "msgs/msg/set_velocity.hpp"
#include "msgs/msg/torque_estimate.hpp"

namespace motion {

class AdmittanceComponent : public rclcpp::Node {
public:
    explicit AdmittanceComponent(const rclcpp::NodeOptions& options);

private:
    void InteractionStateCallback(const msgs::msg::InteractionState::SharedPtr msg);
    void BaseVelocityCallback(const msgs::msg::SetVelocity::SharedPtr msg);
    void TorqueEstimateCallback(const msgs::msg::TorqueEstimate::SharedPtr msg);

    AdmittanceController controller_;
    std::vector<std::string> active_joints_;
    bool publish_servo_command_{false};

    std::unordered_map<std::string, uint8_t> latest_interaction_state_;
    std::vector<double> latest_base_velocity_rad_s_;

    rclcpp::Subscription<msgs::msg::InteractionState>::SharedPtr interaction_sub_;
    rclcpp::Subscription<msgs::msg::SetVelocity>::SharedPtr base_velocity_sub_;
    rclcpp::Subscription<msgs::msg::TorqueEstimate>::SharedPtr torque_sub_;

    rclcpp::Publisher<msgs::msg::AdmittanceState>::SharedPtr admittance_state_pub_;
    rclcpp::Publisher<msgs::msg::SetVelocity>::SharedPtr servo_velocity_pub_;
};

}  // namespace motion
