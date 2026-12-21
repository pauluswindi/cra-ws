#include "feedback/feedback_component.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>
#include <vector>

#include "rclcpp_components/register_node_macro.hpp"

namespace motion {

FeedbackComponent::FeedbackComponent(const rclcpp::NodeOptions& options)
: Node("feedback_component", options) {
    SignalFilter::Config filter_config;
    filter_config.current_cutoff_hz = declare_parameter<double>("current_cutoff_hz", 5.0);
    filter_config.velocity_cutoff_hz = declare_parameter<double>("velocity_cutoff_hz", 5.0);
    filter_config.max_dt_sec = declare_parameter<double>("max_dt_sec", 0.5);

    if (!std::isfinite(filter_config.max_dt_sec) || filter_config.max_dt_sec <= 0.0) {
        RCLCPP_WARN(
            get_logger(),
            "Invalid max_dt_sec (%.3f); falling back to 0.5 s",
            filter_config.max_dt_sec
        );
        filter_config.max_dt_sec = 0.5;
    }

    filter_ = SignalFilter(filter_config);

    const double friction_vel_scale = declare_parameter<double>("friction_vel_scale", 0.02);
    const double torque_sign = declare_parameter<double>("torque_sign", -1.0);
    const double static_vel_min = declare_parameter<double>("static_vel_min", 0.03);
    const double debounce_sec = declare_parameter<double>("debounce_sec", 0.04);

    const auto active_joints = declare_parameter<std::vector<std::string>>(
        "active_joints",
        std::vector<std::string>{}
    );

    for (const auto& joint_name : active_joints) {
        const std::string prefix = "joints." + joint_name + ".";

        TorqueEstimator::JointParams torque_params;
        torque_params.current_offset = declare_parameter<double>(prefix + "current_offset", 0.0);
        torque_params.friction_coulomb = declare_parameter<double>(prefix + "friction_coulomb", 0.0);
        torque_params.friction_viscous = declare_parameter<double>(prefix + "friction_viscous", 0.0);
        torque_params.friction_vel_scale = friction_vel_scale;
        torque_params.current_deadband = declare_parameter<double>(prefix + "current_deadband", 0.0);
        torque_params.kt_effective = declare_parameter<double>(prefix + "kt_effective", 3.5);
        torque_params.torque_sign = torque_sign;

        std::string error;
        if (!TorqueEstimator::isValidParams(torque_params, error)) {
            RCLCPP_ERROR(
                get_logger(),
                "Invalid torque params for '%s': %s",
                joint_name.c_str(),
                error.c_str()
            );
            throw std::invalid_argument(
                "Invalid torque params for '" + joint_name + "': " + error
            );
        }
        torque_estimator_.setJointParams(joint_name, torque_params);

        InteractionStateEstimator::JointParams interaction_params;
        interaction_params.tau_enter_nm = declare_parameter<double>(prefix + "tau_enter_nm", 0.40);
        interaction_params.tau_exit_nm = declare_parameter<double>(prefix + "tau_exit_nm", 0.20);
        interaction_params.static_vel_min = static_vel_min;
        interaction_params.debounce_sec = debounce_sec;
        interaction_params.max_dt_sec = filter_config.max_dt_sec;

        if (!InteractionStateEstimator::isValidParams(interaction_params, error)) {
            RCLCPP_ERROR(
                get_logger(),
                "Invalid interaction params for '%s': %s",
                joint_name.c_str(),
                error.c_str()
            );
            throw std::invalid_argument(
                "Invalid interaction params for '" + joint_name + "': " + error
            );
        }
        interaction_estimator_.setJointParams(joint_name, interaction_params);

        RCLCPP_INFO(
            get_logger(),
            "Feedback[%s] | kt=%.3f deadband=%.3f tau=[%.2f, %.2f] Nm",
            joint_name.c_str(),
            torque_params.kt_effective,
            torque_params.current_deadband,
            interaction_params.tau_enter_nm,
            interaction_params.tau_exit_nm
        );
    }

    const auto qos = rclcpp::QoS(rclcpp::KeepLast(10)).reliable();
    feedback_sub_ = create_subscription<msgs::msg::JointFeedback>(
        "/servo/joint_feedback",
        qos,
        std::bind(&FeedbackComponent::FeedbackCallback, this, std::placeholders::_1)
    );
    filtered_pub_ = create_publisher<msgs::msg::JointFeedback>(
        "/motion/joint_feedback_filtered",
        qos
    );
    torque_pub_ = create_publisher<msgs::msg::TorqueEstimate>(
        "/motion/torque_estimate",
        qos
    );
    interaction_pub_ = create_publisher<msgs::msg::InteractionState>(
        "/motion/interaction_state",
        qos
    );

    RCLCPP_INFO(
        get_logger(),
        "FeedbackComponent ready | current_cutoff_hz=%.2f | velocity_cutoff_hz=%.2f | max_dt_sec=%.3f | active_joints=%zu",
        filter_config.current_cutoff_hz,
        filter_config.velocity_cutoff_hz,
        filter_config.max_dt_sec,
        active_joints.size()
    );
}

void FeedbackComponent::FeedbackCallback(
    const msgs::msg::JointFeedback::SharedPtr msg
) {
    const size_t joint_count = std::min({
        msg->name.size(),
        msg->position.size(),
        msg->velocity.size(),
        msg->current.size()
    });
    if (joint_count == 0) {
        return;
    }

    const double stamp_sec = rclcpp::Time(msg->header.stamp).seconds();

    msgs::msg::JointFeedback filtered_msg;
    filtered_msg.header = msg->header;
    filtered_msg.name.reserve(joint_count);
    filtered_msg.position.reserve(joint_count);
    filtered_msg.velocity.reserve(joint_count);
    filtered_msg.current.reserve(joint_count);

    msgs::msg::TorqueEstimate torque_msg;
    torque_msg.header = msg->header;

    msgs::msg::InteractionState interaction_msg;
    interaction_msg.header = msg->header;

    for (size_t i = 0; i < joint_count; ++i) {
        const auto& joint_name = msg->name[i];
        const auto filtered = filter_.updateJoint(
            joint_name,
            msg->position[i],
            msg->velocity[i],
            msg->current[i],
            stamp_sec
        );
        filtered_msg.name.push_back(joint_name);
        filtered_msg.position.push_back(filtered.position);
        filtered_msg.velocity.push_back(filtered.velocity);
        filtered_msg.current.push_back(filtered.current);

        if (torque_estimator_.hasJoint(joint_name)) {
            const auto torque_result = torque_estimator_.updateJoint(
                joint_name,
                filtered.position,
                filtered.velocity,
                filtered.current
            );
            torque_msg.name.push_back(joint_name);
            torque_msg.current_ref.push_back(torque_result.current_ref);
            torque_msg.current_delta.push_back(torque_result.current_delta);
            torque_msg.current_deadband.push_back(torque_result.current_deadband);
            torque_msg.tau_ext.push_back(torque_result.tau_ext);

            if (interaction_estimator_.hasJoint(joint_name)) {
                const auto interaction_result = interaction_estimator_.updateJoint(
                    joint_name,
                    filtered.velocity,
                    torque_result.tau_ext,
                    stamp_sec
                );
                interaction_msg.name.push_back(joint_name);
                interaction_msg.state.push_back(static_cast<uint8_t>(interaction_result.state));
                interaction_msg.power_w.push_back(interaction_result.power_w);
            }
        }
    }

    filtered_pub_->publish(filtered_msg);
    if (!torque_msg.name.empty()) {
        torque_pub_->publish(torque_msg);
    }
    if (!interaction_msg.name.empty()) {
        interaction_pub_->publish(interaction_msg);
    }
}

}  // namespace motion

RCLCPP_COMPONENTS_REGISTER_NODE(motion::FeedbackComponent)
