#include "logic/robot_initializer.hpp"

#include <algorithm>
#include <cmath>
#include <thread>

RobotInitializer::RobotInitializer(
    ServoModule* servo_module,
    DataModule* data_module)
: servo_module_(servo_module),
  data_module_(data_module)
{
}

void RobotInitializer::SetAcceleration(
    double acceleration_rad_s2)
{
    if (!std::isfinite(acceleration_rad_s2) ||
        acceleration_rad_s2 <= 0.0)
    {
        RCLCPP_WARN(
            servo_module_->GetLogger(),
            "Invalid acceleration %.3f rad/s^2. "
            "Acceleration remains %.3f rad/s^2.",
            acceleration_rad_s2,
            acceleration_rad_s2_);
        return;
    }

    acceleration_rad_s2_ = acceleration_rad_s2;

    RCLCPP_INFO(
        servo_module_->GetLogger(),
        "Velocity acceleration set to %.3f rad/s^2.",
        acceleration_rad_s2_);
}

double RobotInitializer::GetAcceleration() const
{
    return acceleration_rad_s2_;
}

void RobotInitializer::SetVelocity(double rad_s)
{
    std::array<double, kServoCount> velocity{};
    velocity.fill(rad_s);

    servo_module_->SetVelocity(velocity);
}

void RobotInitializer::StopVelocity()
{
    RCLCPP_INFO(
        servo_module_->GetLogger(),
        "Setting ID 0 and ID 1 velocity to 0 rad/s.");

    for (int i = 0; i < 10 && rclcpp::ok(); ++i)
    {
        SetVelocity(0.0);
        std::this_thread::sleep_for(kCommandPeriod);
    }
}

void RobotInitializer::RampVelocity(
    double start_rad_s,
    double target_rad_s)
{
    if (!rclcpp::ok()) {
        return;
    }

    if (!std::isfinite(start_rad_s) ||
        !std::isfinite(target_rad_s))
    {
        RCLCPP_ERROR(
            servo_module_->GetLogger(),
            "Invalid velocity value. "
            "start=%.3f target=%.3f",
            start_rad_s,
            target_rad_s);

        return;
    }

    if (start_rad_s == target_rad_s)
    {
        SetVelocity(target_rad_s);
        return;
    }

    const double step =
        acceleration_rad_s2_ * 0.05;

    if (step <= 0.0)
    {
        RCLCPP_ERROR(
            servo_module_->GetLogger(),
            "Invalid acceleration value: %.3f rad/s^2.",
            acceleration_rad_s2_);

        return;
    }

    double current_rad_s = start_rad_s;

    const double direction =
        target_rad_s > start_rad_s ? 1.0 : -1.0;

    RCLCPP_INFO(
        servo_module_->GetLogger(),
        "Ramp velocity %.2f -> %.2f rad/s "
        "with acceleration %.2f rad/s^2.",
        start_rad_s,
        target_rad_s,
        acceleration_rad_s2_);

    while (rclcpp::ok())
    {
        const double remaining =
            std::abs(target_rad_s - current_rad_s);

        if (remaining <= step)
        {
            current_rad_s = target_rad_s;
        }
        else
        {
            current_rad_s += direction * step;
        }

        SetVelocity(current_rad_s);

        if (current_rad_s == target_rad_s)
        {
            break;
        }

        std::this_thread::sleep_for(kCommandPeriod);
    }
}

void RobotInitializer::HoldVelocity(
    double rad_s,
    std::chrono::seconds duration)
{
    if (!rclcpp::ok()) {
        return;
    }

    RCLCPP_INFO(
        servo_module_->GetLogger(),
        "Holding ID 0 / ID 1 at %.2f rad/s for %ld seconds.",
        rad_s,
        duration.count());

    const auto start_time =
        std::chrono::steady_clock::now();

    while (
        rclcpp::ok() &&
        std::chrono::steady_clock::now() - start_time < duration)
    {
        SetVelocity(rad_s);

        std::this_thread::sleep_for(kCommandPeriod);
    }
}

void RobotInitializer::PosRobotInit()
{
    if (servo_module_ == nullptr)
    {
        return;
    }

    RCLCPP_INFO(
        servo_module_->GetLogger(),
        "Starting servo velocity test.");

    RCLCPP_INFO(
        servo_module_->GetLogger(),
        "Test configuration:");
    
    RCLCPP_INFO(
        servo_module_->GetLogger(),
        "  Servo ID      : 0, 1");

    RCLCPP_INFO(
        servo_module_->GetLogger(),
        "  Command period: 50 ms");

    RCLCPP_INFO(
        servo_module_->GetLogger(),
        "  Acceleration  : %.2f rad/s^2",
        acceleration_rad_s2_);

    RCLCPP_INFO(
        servo_module_->GetLogger(),
        "  Hold time     : %ld seconds",
        kVelocityHoldTime.count());

    RCLCPP_INFO(
        servo_module_->GetLogger(),
        "Disabling torque for ID 0 and ID 1.");

    servo_module_->SetTorque(0, false);
    servo_module_->SetTorque(1, false);

    std::this_thread::sleep_for(
        std::chrono::milliseconds(200));

    if (!rclcpp::ok()) {
        return;
    }

    RCLCPP_INFO(
        servo_module_->GetLogger(),
        "Switching ID 0 and ID 1 to Velocity Mode.");

    servo_module_->SetOperatingMode(0, kModeVelocity);
    servo_module_->SetOperatingMode(1, kModeVelocity);

    std::this_thread::sleep_for(
        std::chrono::milliseconds(200));

    if (!rclcpp::ok()) {
        return;
    }

    RCLCPP_INFO(
        servo_module_->GetLogger(),
        "Enabling torque for ID 0 and ID 1.");

    servo_module_->SetTorque(0, true);
    servo_module_->SetTorque(1, true);

    std::this_thread::sleep_for(
        std::chrono::milliseconds(200));

    if (!rclcpp::ok()) {
        return;
    }

    StopVelocity();

    if (!rclcpp::ok()) {
        return;
    }

    RCLCPP_INFO(
        servo_module_->GetLogger(),
        "Starting positive velocity test.");

    RampVelocity(0.0, 0.10);
    HoldVelocity(0.10, kVelocityHoldTime);

    RampVelocity(0.10, 0.20);
    HoldVelocity(0.20, kVelocityHoldTime);

    RampVelocity(0.20, 0.30);
    HoldVelocity(0.30, kVelocityHoldTime);

    if (!rclcpp::ok()) {
        StopVelocity();
        return;
    }

    RCLCPP_INFO(
        servo_module_->GetLogger(),
        "Returning from +0.30 rad/s to 0 rad/s.");

    RampVelocity(0.30, 0.20);
    HoldVelocity(0.20, kVelocityHoldTime);

    RampVelocity(0.20, 0.10);
    HoldVelocity(0.10, kVelocityHoldTime);

    RampVelocity(0.10, 0.0);

    StopVelocity();

    if (!rclcpp::ok()) {
        return;
    }

    RCLCPP_INFO(
        servo_module_->GetLogger(),
        "Positive velocity test completed.");

    RCLCPP_INFO(
        servo_module_->GetLogger(),
        "Starting negative velocity test.");

    RampVelocity(0.0, -0.10);
    HoldVelocity(-0.10, kVelocityHoldTime);

    RampVelocity(-0.10, -0.20);
    HoldVelocity(-0.20, kVelocityHoldTime);

    RampVelocity(-0.20, -0.30);
    HoldVelocity(-0.30, kVelocityHoldTime);

    if (!rclcpp::ok()) {
        StopVelocity();
        return;
    }

    RCLCPP_INFO(
        servo_module_->GetLogger(),
        "Returning from -0.30 rad/s to 0 rad/s.");

    RampVelocity(-0.30, -0.20);
    HoldVelocity(-0.20, kVelocityHoldTime);

    RampVelocity(-0.20, -0.10);
    HoldVelocity(-0.10, kVelocityHoldTime);

    RampVelocity(-0.10, 0.0);

    StopVelocity();

    if (!rclcpp::ok()) {
        return;
    }

    RCLCPP_INFO(
        servo_module_->GetLogger(),
        "Servo velocity test completed.");

    RCLCPP_INFO(
        servo_module_->GetLogger(),
        "Final velocity: ID 0 = 0 rad/s, ID 1 = 0 rad/s.");

    RCLCPP_INFO(
        servo_module_->GetLogger(),
        "Disabling torque for ID 0 and ID 1.");

    servo_module_->SetTorque(0, false);
    servo_module_->SetTorque(1, false);

    RCLCPP_INFO(
        servo_module_->GetLogger(),
        "Servo test finished successfully.");
}