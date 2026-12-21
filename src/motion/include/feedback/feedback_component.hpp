#pragma once

#include <rclcpp/rclcpp.hpp>

#include "feedback/interaction_state_estimator.hpp"
#include "feedback/signal_filter.hpp"
#include "feedback/torque_estimator.hpp"
#include "msgs/msg/interaction_state.hpp"
#include "msgs/msg/joint_feedback.hpp"
#include "msgs/msg/torque_estimate.hpp"

namespace motion {

class FeedbackComponent : public rclcpp::Node {
public:
    explicit FeedbackComponent(const rclcpp::NodeOptions& options);

private:
    void FeedbackCallback(const msgs::msg::JointFeedback::SharedPtr msg);

    SignalFilter filter_;
    TorqueEstimator torque_estimator_;
    InteractionStateEstimator interaction_estimator_;
    rclcpp::Subscription<msgs::msg::JointFeedback>::SharedPtr feedback_sub_;
    rclcpp::Publisher<msgs::msg::JointFeedback>::SharedPtr filtered_pub_;
    rclcpp::Publisher<msgs::msg::TorqueEstimate>::SharedPtr torque_pub_;
    rclcpp::Publisher<msgs::msg::InteractionState>::SharedPtr interaction_pub_;
};

}  // namespace motion
