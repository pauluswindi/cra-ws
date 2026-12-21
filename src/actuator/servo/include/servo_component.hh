#ifndef SERVO_COMPONENT_HH_
#define SERVO_COMPONENT_HH_

#include <atomic>
#include <chrono>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include <rclcpp_components/register_node_macro.hpp>

#include "std_msgs/msg/float32_multi_array.hpp"

#include "dynamixel_sdk/dynamixel_sdk.h"

#include "msgs/msg/joint_feedback.hpp"
#include "msgs/msg/set_position.hpp"
#include "msgs/msg/set_velocity.hpp"
#include "msgs/srv/get_joint.hpp"
#include "msgs/srv/set_operating_mode.hpp"
#include "msgs/srv/set_torque.hpp"

namespace servo_driver
{

class ServoComponent : public rclcpp::Node
{
public:
    explicit ServoComponent(
        const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

    ~ServoComponent();

private:
    struct JointConfig
    {
        std::string name;
        uint8_t id;
        int model;
        uint8_t operating_mode;
        int direction;
        double zero_offset_rad;
        double min_position_rad;
        double max_position_rad;
        double max_velocity_rad_s;
    };

    static constexpr uint8_t CURRENT_MODE = 0;
    static constexpr uint8_t VELOCITY_MODE = 1;
    static constexpr uint8_t POSITION_MODE = 3;
    static constexpr uint8_t EXTENDED_POSITION_MODE = 4;

    static constexpr double PI = 3.14159265358979323846;

    static constexpr uint16_t ADDR_OPERATING_MODE = 11;
    static constexpr uint16_t ADDR_TORQUE_ENABLE = 512;
    static constexpr uint16_t ADDR_HARDWARE_ERROR_STATUS = 518;
    static constexpr uint16_t ADDR_BUS_WATCHDOG = 546;

    static constexpr uint16_t ADDR_GOAL_VELOCITY = 552;
    static constexpr uint16_t ADDR_GOAL_POSITION = 564;

    static constexpr uint16_t ADDR_PRESENT_CURRENT = 574;
    static constexpr uint16_t ADDR_PRESENT_VELOCITY = 576;
    static constexpr uint16_t ADDR_PRESENT_POSITION = 580;
    static constexpr uint16_t ADDR_PRESENT_TEMPERATURE = 594;

    static constexpr uint16_t SYNC_READ_FEEDBACK_START =
        ADDR_PRESENT_CURRENT;
    static constexpr uint16_t SYNC_READ_FEEDBACK_LENGTH = 10;

    static constexpr uint16_t SYNC_READ_TEMP_START =
        ADDR_PRESENT_TEMPERATURE;
    static constexpr uint16_t SYNC_READ_TEMP_LENGTH = 1;

    static constexpr double PULSES_PER_RAD_PH42 = 303750.0 / PI;
    static constexpr double PULSES_PER_RAD_PH54 = 501923.0 / PI;

    static constexpr double VELOCITY_RAD_S_PER_UNIT = 0.01 * 2.0 * PI / 60.0;
    static constexpr double CURRENT_A_PER_UNIT = 0.001;

    static constexpr uint8_t BUS_WATCHDOG_TICKS = 100;
    static constexpr int BUS_WATCHDOG_TIMEOUT_MS = 2000;
    static constexpr int VELOCITY_COMMAND_TIMEOUT_MS = 250;
    static constexpr int TEMPERATURE_PERIOD_MS = 1000;
    static constexpr uint8_t TEMPERATURE_WARNING_C = 70;

    bool LoadParameters();
    void Init();
    void InitTimerCallback();
    bool InitializeDynamixel();
    void InitializeGroupSync();
    void InitializePublishersSubscribers();

    bool ReadHardwareError(uint8_t id, uint8_t & status);
    void PrintHardwareError(uint8_t id, uint8_t status);
    bool ReadTorqueState(uint8_t id, uint8_t & torque_state);
    bool ReadOperatingMode(uint8_t id, uint8_t & mode);
    bool ConfigureBusWatchdog(uint8_t id, uint8_t ticks);

    bool EnableTorque(uint8_t id, bool enable);
    bool SwitchOperatingMode(uint8_t id, uint8_t mode);

    bool WriteJointPositions(const std::vector<int32_t> & pulses);
    bool WriteJointVelocities(const std::vector<int32_t> & velocities);

    bool ReadJointFeedback();
    bool ReadJointTemperatures();

    void FeedbackTimerCallback();
    void TemperatureTimerCallback();

    void SetPositionCallback(
        const msgs::msg::SetPosition::SharedPtr msg);
    void SetVelocityCallback(
        const msgs::msg::SetVelocity::SharedPtr msg);

    void GetJointStateCallback(
        const std::shared_ptr<msgs::srv::GetJoint::Request> request,
        const std::shared_ptr<msgs::srv::GetJoint::Response> response);

    void SetTorqueCallback(
        const std::shared_ptr<msgs::srv::SetTorque::Request> request,
        const std::shared_ptr<msgs::srv::SetTorque::Response> response);

    void SetOperatingModeCallback(
        const std::shared_ptr<msgs::srv::SetOperatingMode::Request> request,
        const std::shared_ptr<msgs::srv::SetOperatingMode::Response> response);

    int FindJointIndexById(int32_t id) const;
    bool IsValidPosition(double rad, int joint_index) const;

    double PulsesPerRad(int joint_index) const;
    double WrapRadians(double rad) const;

    int32_t RadToPulse(double rad, int joint_index) const;
    double PulseToRad(int32_t pulse, int joint_index) const;

    int32_t RadSToVelocityUnit(double rad_s, int joint_index) const;
    double VelocityUnitToRadS(int32_t unit, int joint_index) const;
    double RawCurrentToAmpere(int16_t raw, int joint_index) const;

    rclcpp::TimerBase::SharedPtr init_timer_;
    rclcpp::TimerBase::SharedPtr feedback_timer_;
    rclcpp::TimerBase::SharedPtr temperature_timer_;

    rclcpp::Publisher<msgs::msg::JointFeedback>::SharedPtr joint_feedback_pub_;
    rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr
        joint_temperature_pub_;

    rclcpp::Subscription<msgs::msg::SetPosition>::SharedPtr position_cmd_sub_;
    rclcpp::Subscription<msgs::msg::SetVelocity>::SharedPtr velocity_cmd_sub_;

    rclcpp::Service<msgs::srv::GetJoint>::SharedPtr get_joint_state_srv_;
    rclcpp::Service<msgs::srv::SetTorque>::SharedPtr set_torque_srv_;
    rclcpp::Service<msgs::srv::SetOperatingMode>::SharedPtr
        set_operating_mode_srv_;

    rclcpp::CallbackGroup::SharedPtr service_cb_group_;

    dynamixel::PortHandler * portHandler_ = nullptr;
    dynamixel::PacketHandler * packetHandler_ = nullptr;

    dynamixel::GroupSyncWrite * groupSyncWritePosition_ = nullptr;
    dynamixel::GroupSyncWrite * groupSyncWriteVelocity_ = nullptr;
    dynamixel::GroupSyncRead * groupSyncReadFeedback_ = nullptr;
    dynamixel::GroupSyncRead * groupSyncReadTemperature_ = nullptr;

    std::string port_name_{"/dev/ttyUSB1"};
    int baudrate_{4000000};
    float protocol_version_{2.0f};
    double feedback_rate_hz_{50.0};

    std::atomic_bool initialized_{false};
    std::atomic_bool hardware_ready_{false};
    std::atomic_bool velocity_watchdog_stopped_{false};
    std::atomic<int64_t> last_velocity_command_ns_{0};

    std::vector<JointConfig> joints_;
    std::vector<uint8_t> joint_modes_;
    std::vector<int32_t> joint_positions_;
    std::vector<int32_t> joint_velocities_;
    std::vector<int16_t> joint_currents_;
    std::vector<uint8_t> joint_temperatures_;

    std::mutex port_mutex_;
    std::mutex state_mutex_;
};

}  // namespace servo_driver

#endif  // SERVO_COMPONENT_HH_