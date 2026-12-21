#include "servo_component.hh"

#include <algorithm>
#include <cmath>
#include <limits>
#include <set>
#include <thread>

namespace servo_driver
{

ServoComponent::ServoComponent(const rclcpp::NodeOptions & options)
    : Node("servo_component", options)
{
    service_cb_group_ =
        create_callback_group(rclcpp::CallbackGroupType::Reentrant);

    last_velocity_command_ns_.store(
        this->now().nanoseconds(),
        std::memory_order_relaxed);

    Init();

    RCLCPP_INFO(get_logger(), "ServoComponent constructed");
}

ServoComponent::~ServoComponent()
{
    initialized_.store(false, std::memory_order_relaxed);
    hardware_ready_.store(false, std::memory_order_relaxed);

    std::lock_guard<std::mutex> lock(port_mutex_);

    if (portHandler_ != nullptr)
    {
        portHandler_->closePort();
    }

    delete groupSyncWritePosition_;
    delete groupSyncWriteVelocity_;
    delete groupSyncReadFeedback_;
    delete groupSyncReadTemperature_;

    groupSyncWritePosition_ = nullptr;
    groupSyncWriteVelocity_ = nullptr;
    groupSyncReadFeedback_ = nullptr;
    groupSyncReadTemperature_ = nullptr;
    portHandler_ = nullptr;
    packetHandler_ = nullptr;

    RCLCPP_INFO(get_logger(), "ServoComponent destroyed");
}

void ServoComponent::Init()
{
    if (initialized_.load(std::memory_order_relaxed))
    {
        return;
    }

    init_timer_ = create_wall_timer(
        std::chrono::milliseconds(10),
        std::bind(&ServoComponent::InitTimerCallback, this));
}

void ServoComponent::InitTimerCallback()
{
    if (init_timer_)
    {
        init_timer_->cancel();
        init_timer_.reset();
    }

    RCLCPP_INFO(get_logger(), "Starting DYNAMIXEL initialization");

    const bool params_ok = LoadParameters();
    const bool success = params_ok && InitializeDynamixel();

    if (params_ok)
    {
        InitializePublishersSubscribers();
    }

    hardware_ready_.store(success, std::memory_order_release);
    initialized_.store(params_ok, std::memory_order_release);

    if (success)
    {
        RCLCPP_INFO(
            get_logger(),
            "DYNAMIXEL initialization completed");
    }
    else
    {
        RCLCPP_ERROR(
            get_logger(),
            "DYNAMIXEL initialization failed");
    }
}

bool ServoComponent::LoadParameters()
{
    port_name_ = declare_parameter<std::string>("bus.port", "/dev/ttyUSB1");
    baudrate_ = declare_parameter<int>("bus.baudrate", 4000000);
    protocol_version_ = static_cast<float>(
        declare_parameter<double>("bus.protocol_version", 2.0));
    feedback_rate_hz_ = declare_parameter<double>("bus.feedback_rate_hz", 50.0);

    if (port_name_.empty() || baudrate_ <= 0 ||
        !std::isfinite(protocol_version_) || protocol_version_ <= 0.0f ||
        !std::isfinite(feedback_rate_hz_) || feedback_rate_hz_ <= 0.0)
    {
        RCLCPP_ERROR(get_logger(), "Invalid bus parameters");
        return false;
    }

    const auto active = declare_parameter<std::vector<std::string>>(
        "active_joints", std::vector<std::string>{});
    if (active.empty())
    {
        RCLCPP_ERROR(get_logger(), "active_joints must not be empty");
        return false;
    }

    joints_.clear();
    std::set<int> used_ids;
    std::set<std::string> used_names;

    for (const auto & name : active)
    {
        if (name.empty() || !used_names.insert(name).second)
        {
            RCLCPP_ERROR(get_logger(), "Invalid or duplicate joint name: '%s'", name.c_str());
            return false;
        }

        const std::string p = "joints." + name + ".";
        const int id = declare_parameter<int>(p + "id", -1);
        const int model = declare_parameter<int>(p + "model", 0);
        const int mode = declare_parameter<int>(p + "operating_mode", VELOCITY_MODE);
        const int direction = declare_parameter<int>(p + "direction", 1);
        const double zero_offset = declare_parameter<double>(p + "zero_offset_rad", 0.0);
        const double min_pos = declare_parameter<double>(p + "min_position_rad", -1.57);
        const double max_pos = declare_parameter<double>(p + "max_position_rad", 1.57);
        const double max_vel = declare_parameter<double>(p + "max_velocity_rad_s", 0.30);

        if (id < 0 || id > 252 || !used_ids.insert(id).second)
        {
            RCLCPP_ERROR(get_logger(), "Joint '%s': invalid or duplicate id %d", name.c_str(), id);
            return false;
        }
        if (model != 42 && model != 54)
        {
            RCLCPP_ERROR(get_logger(), "Joint '%s': model must be 42 or 54 (got %d)", name.c_str(), model);
            return false;
        }
        if (mode != CURRENT_MODE && mode != VELOCITY_MODE &&
            mode != POSITION_MODE && mode != EXTENDED_POSITION_MODE)
        {
            RCLCPP_ERROR(get_logger(), "Joint '%s': invalid operating_mode %d", name.c_str(), mode);
            return false;
        }
        if (direction != 1 && direction != -1)
        {
            RCLCPP_ERROR(get_logger(), "Joint '%s': direction must be +1 or -1", name.c_str());
            return false;
        }
        if (!std::isfinite(zero_offset) || !std::isfinite(min_pos) ||
            !std::isfinite(max_pos) || min_pos >= max_pos ||
            !std::isfinite(max_vel) || max_vel <= 0.0)
        {
            RCLCPP_ERROR(get_logger(), "Joint '%s': invalid limits or velocity", name.c_str());
            return false;
        }

        joints_.push_back({
            name,
            static_cast<uint8_t>(id),
            model,
            static_cast<uint8_t>(mode),
            direction,
            zero_offset,
            min_pos,
            max_pos,
            max_vel
        });
    }

    const size_t n = joints_.size();
    joint_modes_.assign(n, VELOCITY_MODE);
    for (size_t i = 0; i < n; ++i)
    {
        joint_modes_[i] = joints_[i].operating_mode;
    }
    joint_positions_.assign(n, 0);
    joint_velocities_.assign(n, 0);
    joint_currents_.assign(n, 0);
    joint_temperatures_.assign(n, 0);

    RCLCPP_INFO(get_logger(), "Loaded %zu active joint(s) from parameters", n);
    return true;
}

bool ServoComponent::InitializeDynamixel()
{
    std::lock_guard<std::mutex> lock(port_mutex_);

    portHandler_ = dynamixel::PortHandler::getPortHandler(port_name_.c_str());
    packetHandler_ =
        dynamixel::PacketHandler::getPacketHandler(protocol_version_);

    while (rclcpp::ok() && !portHandler_->openPort())
    {
        RCLCPP_ERROR(
            get_logger(),
            "Failed to open %s, retrying",
            port_name_.c_str());
        rclcpp::sleep_for(std::chrono::seconds(1));
    }

    if (!rclcpp::ok())
    {
        return false;
    }

    while (rclcpp::ok() &&
           !portHandler_->setBaudRate(baudrate_))
    {
        RCLCPP_ERROR(
            get_logger(),
            "Failed to set baudrate %d, retrying",
            baudrate_);
        rclcpp::sleep_for(std::chrono::seconds(1));
    }

    if (!rclcpp::ok())
    {
        return false;
    }

    RCLCPP_INFO(
        get_logger(),
        "Port=%s baudrate=%d protocol=%.1f",
        port_name_.c_str(),
        baudrate_,
        protocol_version_);

    InitializeGroupSync();

    const size_t count = joints_.size();
    std::vector<bool> configured(count, false);

    for (size_t i = 0; i < count; ++i)
    {
        const uint8_t id = joints_[i].id;
        const uint8_t target_mode = joints_[i].operating_mode;
        const char * model_str =
            joints_[i].model == 42 ? "PH42-020-S300-R" : "PH54-100-S500-R";

        RCLCPP_INFO(
            get_logger(),
            "Configuring %s ID %d (series %s, mode=%u)",
            joints_[i].name.c_str(),
            id,
            model_str,
            target_mode);

        uint8_t hardware_error = 0;

        if (!ReadHardwareError(id, hardware_error))
        {
            RCLCPP_ERROR(
                get_logger(),
                "ID %d: cannot read Hardware Error Status",
                id);
            continue;
        }

        if (hardware_error != 0)
        {
            RCLCPP_ERROR(
                get_logger(),
                "ID %d: hardware error is active, configuration skipped",
                id);
            continue;
        }

        uint8_t torque_state = 0;
        if (ReadTorqueState(id, torque_state))
        {
            RCLCPP_INFO(
                get_logger(),
                "ID %d: Torque Enable=%u",
                id,
                torque_state);
        }

        uint8_t current_mode = 0;
        if (ReadOperatingMode(id, current_mode))
        {
            RCLCPP_INFO(
                get_logger(),
                "ID %d: Operating Mode=%u",
                id,
                current_mode);
        }

        bool motor_configured = false;

        for (int attempt = 1; attempt <= 3; ++attempt)
        {
            RCLCPP_INFO(
                get_logger(),
                "ID %d configuration attempt %d/3",
                id,
                attempt);

            uint8_t dxl_error = 0;

            int result = packetHandler_->write1ByteTxRx(
                portHandler_,
                id,
                ADDR_TORQUE_ENABLE,
                0,
                &dxl_error);

            if (result != COMM_SUCCESS || dxl_error != 0)
            {
                RCLCPP_ERROR(
                    get_logger(),
                    "ID %d: Torque OFF failed, result=%d (%s), "
                    "dxl_error=%u (%s)",
                    id,
                    result,
                    packetHandler_->getTxRxResult(result),
                    dxl_error,
                    packetHandler_->getRxPacketError(dxl_error));

                ReadHardwareError(id, hardware_error);
                continue;
            }

            std::this_thread::sleep_for(
                std::chrono::milliseconds(50));

            dxl_error = 0;
            result = packetHandler_->write1ByteTxRx(
                portHandler_,
                id,
                ADDR_OPERATING_MODE,
                target_mode,
                &dxl_error);

            if (result != COMM_SUCCESS || dxl_error != 0)
            {
                RCLCPP_ERROR(
                    get_logger(),
                    "ID %d: Operating Mode=%u failed, result=%d (%s), "
                    "dxl_error=%u (%s)",
                    id,
                    target_mode,
                    result,
                    packetHandler_->getTxRxResult(result),
                    dxl_error,
                    packetHandler_->getRxPacketError(dxl_error));

                ReadHardwareError(id, hardware_error);
                continue;
            }

            std::this_thread::sleep_for(
                std::chrono::milliseconds(50));

            dxl_error = 0;
            result = packetHandler_->write1ByteTxRx(
                portHandler_,
                id,
                ADDR_TORQUE_ENABLE,
                1,
                &dxl_error);

            if (result != COMM_SUCCESS || dxl_error != 0)
            {
                RCLCPP_ERROR(
                    get_logger(),
                    "ID %d: Torque ON failed, result=%d (%s), "
                    "dxl_error=%u (%s)",
                    id,
                    result,
                    packetHandler_->getTxRxResult(result),
                    dxl_error,
                    packetHandler_->getRxPacketError(dxl_error));

                ReadHardwareError(id, hardware_error);
                continue;
            }

            std::this_thread::sleep_for(
                std::chrono::milliseconds(50));

            uint8_t verified_torque = 0;
            if (!ReadTorqueState(id, verified_torque) ||
                verified_torque != 1)
            {
                RCLCPP_ERROR(
                    get_logger(),
                    "ID %d: Torque Enable verification failed",
                    id);
                ReadHardwareError(id, hardware_error);
                continue;
            }

            motor_configured = true;

            RCLCPP_INFO(
                get_logger(),
                "ID %d configured in mode %u",
                id,
                target_mode);
            break;
        }

        configured[i] = motor_configured;

        if (!motor_configured)
        {
            RCLCPP_ERROR(
                get_logger(),
                "ID %d could not be configured",
                id);
        }
    }

    bool all_success = true;

    for (size_t i = 0; i < count; ++i)
    {
        if (!configured[i])
        {
            all_success = false;
            continue;
        }

        if (!ConfigureBusWatchdog(joints_[i].id, BUS_WATCHDOG_TICKS))
        {
            all_success = false;
            RCLCPP_ERROR(
                get_logger(),
                "ID %d: failed to enable Bus Watchdog",
                joints_[i].id);
        }
    }

    if (!all_success)
    {
        for (size_t i = 0; i < count; ++i)
        {
            if (configured[i])
            {
                ConfigureBusWatchdog(joints_[i].id, 0);
                packetHandler_->write1ByteTxRx(
                    portHandler_,
                    joints_[i].id,
                    ADDR_TORQUE_ENABLE,
                    0,
                    nullptr);
            }
        }

        return false;
    }

    velocity_watchdog_stopped_.store(
        false,
        std::memory_order_release);

    RCLCPP_INFO(
        get_logger(),
        "Bus Watchdog enabled: %d ms",
        BUS_WATCHDOG_TIMEOUT_MS);

    return true;
}

void ServoComponent::InitializeGroupSync()
{
    groupSyncWritePosition_ =
        new dynamixel::GroupSyncWrite(
            portHandler_,
            packetHandler_,
            ADDR_GOAL_POSITION,
            4);

    groupSyncWriteVelocity_ =
        new dynamixel::GroupSyncWrite(
            portHandler_,
            packetHandler_,
            ADDR_GOAL_VELOCITY,
            4);

    groupSyncReadFeedback_ =
        new dynamixel::GroupSyncRead(
            portHandler_,
            packetHandler_,
            SYNC_READ_FEEDBACK_START,
            SYNC_READ_FEEDBACK_LENGTH);

    groupSyncReadTemperature_ =
        new dynamixel::GroupSyncRead(
            portHandler_,
            packetHandler_,
            SYNC_READ_TEMP_START,
            SYNC_READ_TEMP_LENGTH);
}

void ServoComponent::InitializePublishersSubscribers()
{
    const auto qos = rclcpp::QoS(rclcpp::KeepLast(10)).reliable();

    joint_feedback_pub_ =
        create_publisher<msgs::msg::JointFeedback>(
            "/servo/joint_feedback",
            qos);

    joint_temperature_pub_ =
        create_publisher<std_msgs::msg::Float32MultiArray>(
            "/servo/joint_temperatures",
            qos);

    position_cmd_sub_ =
        create_subscription<msgs::msg::SetPosition>(
            "/servo/set_position",
            qos,
            std::bind(
                &ServoComponent::SetPositionCallback,
                this,
                std::placeholders::_1));

    velocity_cmd_sub_ =
        create_subscription<msgs::msg::SetVelocity>(
            "/servo/set_velocity",
            qos,
            std::bind(
                &ServoComponent::SetVelocityCallback,
                this,
                std::placeholders::_1));

    const rmw_qos_profile_t service_qos =
        rmw_qos_profile_services_default;

    get_joint_state_srv_ =
        create_service<msgs::srv::GetJoint>(
            "/servo/get_joint",
            std::bind(
                &ServoComponent::GetJointStateCallback,
                this,
                std::placeholders::_1,
                std::placeholders::_2),
            service_qos,
            service_cb_group_);

    set_torque_srv_ =
        create_service<msgs::srv::SetTorque>(
            "/servo/set_torque",
            std::bind(
                &ServoComponent::SetTorqueCallback,
                this,
                std::placeholders::_1,
                std::placeholders::_2),
            service_qos,
            service_cb_group_);

    set_operating_mode_srv_ =
        create_service<msgs::srv::SetOperatingMode>(
            "/servo/set_operating_mode",
            std::bind(
                &ServoComponent::SetOperatingModeCallback,
                this,
                std::placeholders::_1,
                std::placeholders::_2),
            service_qos,
            service_cb_group_);

    const int feedback_period_ms =
        std::max(1, static_cast<int>(std::lround(1000.0 / feedback_rate_hz_)));

    feedback_timer_ = create_wall_timer(
        std::chrono::milliseconds(feedback_period_ms),
        std::bind(&ServoComponent::FeedbackTimerCallback, this));

    temperature_timer_ = create_wall_timer(
        std::chrono::milliseconds(TEMPERATURE_PERIOD_MS),
        std::bind(&ServoComponent::TemperatureTimerCallback, this));

    RCLCPP_INFO(get_logger(), "ROS interfaces initialized");
}

void ServoComponent::PrintHardwareError(
    uint8_t id,
    uint8_t status)
{
    if (status == 0)
    {
        RCLCPP_DEBUG(
            get_logger(),
            "ID %d: Hardware Error Status=0",
            id);
        return;
    }

    RCLCPP_ERROR(
        get_logger(),
        "ID %d: Hardware Error Status=%u (0x%02X)",
        id,
        status,
        status);

    if (status & 0x01)
    {
        RCLCPP_ERROR(get_logger(), "ID %d: Input Voltage Error", id);
    }
    if (status & 0x02)
    {
        RCLCPP_ERROR(get_logger(), "ID %d: Motor Hall Sensor Error", id);
    }
    if (status & 0x04)
    {
        RCLCPP_ERROR(get_logger(), "ID %d: Overheating Error", id);
    }
    if (status & 0x08)
    {
        RCLCPP_ERROR(get_logger(), "ID %d: Motor Encoder Error", id);
    }
    if (status & 0x10)
    {
        RCLCPP_ERROR(get_logger(), "ID %d: Electrical Shock Error", id);
    }
    if (status & 0x20)
    {
        RCLCPP_ERROR(get_logger(), "ID %d: Overload Error", id);
    }
    if (status & 0x80)
    {
        RCLCPP_ERROR(get_logger(), "ID %d: Alert Bit", id);
    }
}

bool ServoComponent::ReadHardwareError(
    uint8_t id,
    uint8_t & status)
{
    status = 0;
    uint8_t dxl_error = 0;

    const int result = packetHandler_->read1ByteTxRx(
        portHandler_,
        id,
        ADDR_HARDWARE_ERROR_STATUS,
        &status,
        &dxl_error);

    if (result != COMM_SUCCESS || dxl_error != 0)
    {
        RCLCPP_ERROR(
            get_logger(),
            "ID %d: Hardware Error read failed, result=%d (%s), "
            "dxl_error=%u (%s)",
            id,
            result,
            packetHandler_->getTxRxResult(result),
            dxl_error,
            packetHandler_->getRxPacketError(dxl_error));
        return false;
    }

    PrintHardwareError(id, status);
    return true;
}

bool ServoComponent::ReadTorqueState(
    uint8_t id,
    uint8_t & torque_state)
{
    uint8_t dxl_error = 0;

    const int result = packetHandler_->read1ByteTxRx(
        portHandler_,
        id,
        ADDR_TORQUE_ENABLE,
        &torque_state,
        &dxl_error);

    if (result != COMM_SUCCESS || dxl_error != 0)
    {
        RCLCPP_ERROR(
            get_logger(),
            "ID %d: Torque read failed, result=%d (%s), "
            "dxl_error=%u (%s)",
            id,
            result,
            packetHandler_->getTxRxResult(result),
            dxl_error,
            packetHandler_->getRxPacketError(dxl_error));
        return false;
    }

    return true;
}

bool ServoComponent::ReadOperatingMode(
    uint8_t id,
    uint8_t & mode)
{
    uint8_t dxl_error = 0;

    const int result = packetHandler_->read1ByteTxRx(
        portHandler_,
        id,
        ADDR_OPERATING_MODE,
        &mode,
        &dxl_error);

    if (result != COMM_SUCCESS || dxl_error != 0)
    {
        RCLCPP_ERROR(
            get_logger(),
            "ID %d: Operating Mode read failed, result=%d (%s), "
            "dxl_error=%u (%s)",
            id,
            result,
            packetHandler_->getTxRxResult(result),
            dxl_error,
            packetHandler_->getRxPacketError(dxl_error));
        return false;
    }

    return true;
}

bool ServoComponent::ConfigureBusWatchdog(
    uint8_t id,
    uint8_t ticks)
{
    uint8_t dxl_error = 0;

    int result = packetHandler_->write1ByteTxRx(
        portHandler_,
        id,
        ADDR_BUS_WATCHDOG,
        0,
        &dxl_error);

    if (result != COMM_SUCCESS || dxl_error != 0)
    {
        RCLCPP_ERROR(
            get_logger(),
            "ID %d: failed to clear Bus Watchdog, result=%d (%s), "
            "dxl_error=%u (%s)",
            id,
            result,
            packetHandler_->getTxRxResult(result),
            dxl_error,
            packetHandler_->getRxPacketError(dxl_error));
        return false;
    }

    if (ticks == 0)
    {
        return true;
    }

    dxl_error = 0;
    result = packetHandler_->write1ByteTxRx(
        portHandler_,
        id,
        ADDR_BUS_WATCHDOG,
        ticks,
        &dxl_error);

    if (result != COMM_SUCCESS || dxl_error != 0)
    {
        RCLCPP_ERROR(
            get_logger(),
            "ID %d: failed to set Bus Watchdog=%u, result=%d (%s), "
            "dxl_error=%u (%s)",
            id,
            ticks,
            result,
            packetHandler_->getTxRxResult(result),
            dxl_error,
            packetHandler_->getRxPacketError(dxl_error));
        return false;
    }

    return true;
}

bool ServoComponent::EnableTorque(
    uint8_t id,
    bool enable)
{
    if (!hardware_ready_.load(std::memory_order_acquire))
    {
        RCLCPP_WARN(
            get_logger(),
            "Torque command ignored: hardware is not ready");
        return false;
    }

    std::lock_guard<std::mutex> lock(port_mutex_);

    uint8_t dxl_error = 0;

    const int result = packetHandler_->write1ByteTxRx(
        portHandler_,
        id,
        ADDR_TORQUE_ENABLE,
        enable ? 1 : 0,
        &dxl_error);

    if (result != COMM_SUCCESS || dxl_error != 0)
    {
        RCLCPP_ERROR(
            get_logger(),
            "ID %d: failed to %s torque, result=%d (%s), "
            "dxl_error=%u (%s)",
            id,
            enable ? "enable" : "disable",
            result,
            packetHandler_->getTxRxResult(result),
            dxl_error,
            packetHandler_->getRxPacketError(dxl_error));

        uint8_t hardware_error = 0;
        ReadHardwareError(id, hardware_error);
        return false;
    }

    RCLCPP_INFO(
        get_logger(),
        "ID %d: Torque %s",
        id,
        enable ? "ON" : "OFF");

    return true;
}

bool ServoComponent::SwitchOperatingMode(
    uint8_t id,
    uint8_t mode)
{
    if (!hardware_ready_.load(std::memory_order_acquire))
    {
        RCLCPP_WARN(
            get_logger(),
            "Mode change ignored: hardware is not ready");
        return false;
    }

    const int index = FindJointIndexById(id);
    if (index < 0)
    {
        RCLCPP_ERROR(get_logger(), "Unknown servo ID: %u", id);
        return false;
    }

    if (mode != CURRENT_MODE && mode != VELOCITY_MODE &&
        mode != POSITION_MODE && mode != EXTENDED_POSITION_MODE)
    {
        RCLCPP_ERROR(
            get_logger(),
            "Unsupported operating mode: %u",
            mode);
        return false;
    }

    std::lock_guard<std::mutex> lock(port_mutex_);

    uint8_t dxl_error = 0;

    int result = packetHandler_->write1ByteTxRx(
        portHandler_,
        id,
        ADDR_TORQUE_ENABLE,
        0,
        &dxl_error);

    if (result != COMM_SUCCESS || dxl_error != 0)
    {
        RCLCPP_ERROR(
            get_logger(),
            "ID %d: failed to disable torque before mode change, "
            "result=%d (%s), dxl_error=%u (%s)",
            id,
            result,
            packetHandler_->getTxRxResult(result),
            dxl_error,
            packetHandler_->getRxPacketError(dxl_error));

        uint8_t hardware_error = 0;
        ReadHardwareError(id, hardware_error);
        return false;
    }

    std::this_thread::sleep_for(
        std::chrono::milliseconds(50));

    dxl_error = 0;
    result = packetHandler_->write1ByteTxRx(
        portHandler_,
        id,
        ADDR_OPERATING_MODE,
        mode,
        &dxl_error);

    if (result != COMM_SUCCESS || dxl_error != 0)
    {
        RCLCPP_ERROR(
            get_logger(),
            "ID %d: failed to set Operating Mode=%u, "
            "result=%d (%s), dxl_error=%u (%s)",
            id,
            mode,
            result,
            packetHandler_->getTxRxResult(result),
            dxl_error,
            packetHandler_->getRxPacketError(dxl_error));

        uint8_t hardware_error = 0;
        ReadHardwareError(id, hardware_error);
        return false;
    }

    std::this_thread::sleep_for(
        std::chrono::milliseconds(50));

    dxl_error = 0;
    result = packetHandler_->write1ByteTxRx(
        portHandler_,
        id,
        ADDR_TORQUE_ENABLE,
        1,
        &dxl_error);

    if (result != COMM_SUCCESS || dxl_error != 0)
    {
        RCLCPP_ERROR(
            get_logger(),
            "ID %d: failed to re-enable torque, result=%d (%s), "
            "dxl_error=%u (%s)",
            id,
            result,
            packetHandler_->getTxRxResult(result),
            dxl_error,
            packetHandler_->getRxPacketError(dxl_error));

        uint8_t hardware_error = 0;
        ReadHardwareError(id, hardware_error);
        return false;
    }

    {
        std::lock_guard<std::mutex> state_lock(state_mutex_);
        joint_modes_[index] = mode;
    }

    if (mode == VELOCITY_MODE)
    {
        velocity_watchdog_stopped_.store(
            false,
            std::memory_order_release);

        last_velocity_command_ns_.store(
            this->now().nanoseconds(),
            std::memory_order_release);
    }

    RCLCPP_INFO(
        get_logger(),
        "ID %d: Operating Mode=%u",
        id,
        mode);

    return true;
}

void ServoComponent::SetPositionCallback(
    const msgs::msg::SetPosition::SharedPtr msg)
{
    if (!hardware_ready_.load(std::memory_order_acquire))
    {
        RCLCPP_WARN(
            get_logger(),
            "Position command ignored: hardware is not ready");
        return;
    }

    if (msg->positions.size() != joints_.size())
    {
        RCLCPP_ERROR(
            get_logger(),
            "Position array size mismatch: expected %zu, got %zu",
            joints_.size(),
            msg->positions.size());
        return;
    }

    {
        std::lock_guard<std::mutex> state_lock(state_mutex_);
        for (size_t i = 0; i < joints_.size(); ++i)
        {
            if (joint_modes_[i] != POSITION_MODE &&
                joint_modes_[i] != EXTENDED_POSITION_MODE)
            {
                RCLCPP_WARN(
                    get_logger(),
                    "Position command ignored: %s is not in Position Mode",
                    joints_[i].name.c_str());
                return;
            }
        }
    }

    std::vector<int32_t> pulses(joints_.size(), 0);

    for (size_t i = 0; i < joints_.size(); ++i)
    {
        const int idx = static_cast<int>(i);
        if (!IsValidPosition(msg->positions[i], idx))
        {
            RCLCPP_ERROR(
                get_logger(),
                "%s position %.3f rad is outside %.3f..%.3f rad",
                joints_[i].name.c_str(),
                msg->positions[i],
                joints_[i].min_position_rad,
                joints_[i].max_position_rad);
            return;
        }

        pulses[i] = RadToPulse(msg->positions[i], idx);
    }

    if (!WriteJointPositions(pulses))
    {
        RCLCPP_ERROR(
            get_logger(),
            "Position command failed");
    }
}

void ServoComponent::SetVelocityCallback(
    const msgs::msg::SetVelocity::SharedPtr msg)
{
    if (!hardware_ready_.load(std::memory_order_acquire))
    {
        RCLCPP_WARN(
            get_logger(),
            "Velocity command ignored: hardware is not ready");
        return;
    }

    if (msg->velocities.size() != joints_.size())
    {
        RCLCPP_ERROR(
            get_logger(),
            "Velocity array size mismatch: expected %zu, got %zu",
            joints_.size(),
            msg->velocities.size());
        return;
    }

    {
        std::lock_guard<std::mutex> state_lock(state_mutex_);
        for (size_t i = 0; i < joints_.size(); ++i)
        {
            if (joint_modes_[i] != VELOCITY_MODE)
            {
                RCLCPP_WARN(
                    get_logger(),
                    "Velocity command ignored: %s is not in Velocity Mode",
                    joints_[i].name.c_str());
                return;
            }
        }
    }

    std::vector<int32_t> raw_velocities(joints_.size(), 0);

    for (size_t i = 0; i < joints_.size(); ++i)
    {
        if (!std::isfinite(msg->velocities[i]))
        {
            RCLCPP_ERROR(
                get_logger(),
                "%s velocity is not finite",
                joints_[i].name.c_str());
            return;
        }

        const double max_vel = joints_[i].max_velocity_rad_s;
        const double clamped_vel = std::clamp(msg->velocities[i], -max_vel, max_vel);
        raw_velocities[i] =
            RadSToVelocityUnit(clamped_vel, static_cast<int>(i));
    }

    if (!WriteJointVelocities(raw_velocities))
    {
        RCLCPP_ERROR(
            get_logger(),
            "Velocity command failed");
        return;
    }

    last_velocity_command_ns_.store(
        this->now().nanoseconds(),
        std::memory_order_release);

    velocity_watchdog_stopped_.store(
        false,
        std::memory_order_release);
}

void ServoComponent::GetJointStateCallback(
    const std::shared_ptr<msgs::srv::GetJoint::Request> request,
    const std::shared_ptr<msgs::srv::GetJoint::Response> response)
{
    const int index = FindJointIndexById(request->id);
    if (index < 0)
    {
        response->success = false;
        response->message = "Servo ID not configured";
        return;
    }

    std::lock_guard<std::mutex> lock(state_mutex_);

    response->success = true;
    response->message = "Success";
    response->position = PulseToRad(joint_positions_[index], index);
    response->velocity =
        VelocityUnitToRadS(joint_velocities_[index], index);
    response->current =
        RawCurrentToAmpere(joint_currents_[index], index);
}

void ServoComponent::SetTorqueCallback(
    const std::shared_ptr<msgs::srv::SetTorque::Request> request,
    const std::shared_ptr<msgs::srv::SetTorque::Response> response)
{
    if (FindJointIndexById(request->id) < 0)
    {
        response->success = false;
        return;
    }

    response->success =
        EnableTorque(
            static_cast<uint8_t>(request->id),
            request->enable);
}

void ServoComponent::SetOperatingModeCallback(
    const std::shared_ptr<msgs::srv::SetOperatingMode::Request> request,
    const std::shared_ptr<msgs::srv::SetOperatingMode::Response> response)
{
    if (FindJointIndexById(request->id) < 0)
    {
        response->success = false;
        return;
    }

    response->success =
        SwitchOperatingMode(
            static_cast<uint8_t>(request->id),
            static_cast<uint8_t>(request->mode));
}

bool ServoComponent::WriteJointPositions(
    const std::vector<int32_t> & pulses)
{
    std::lock_guard<std::mutex> lock(port_mutex_);

    if (groupSyncWritePosition_ == nullptr || pulses.size() != joints_.size())
    {
        return false;
    }

    groupSyncWritePosition_->clearParam();

    bool all_added = true;

    for (size_t i = 0; i < joints_.size(); ++i)
    {
        const int32_t target = pulses[i];

        uint8_t param[4] = {
            DXL_LOBYTE(DXL_LOWORD(target)),
            DXL_HIBYTE(DXL_LOWORD(target)),
            DXL_LOBYTE(DXL_HIWORD(target)),
            DXL_HIBYTE(DXL_HIWORD(target))
        };

        if (!groupSyncWritePosition_->addParam(
                joints_[i].id,
                param))
        {
            all_added = false;
            RCLCPP_ERROR(
                get_logger(),
                "Failed to add position for ID %d",
                joints_[i].id);
        }
    }

    if (!all_added)
    {
        groupSyncWritePosition_->clearParam();
        return false;
    }

    const int result = groupSyncWritePosition_->txPacket();
    groupSyncWritePosition_->clearParam();

    if (result != COMM_SUCCESS)
    {
        RCLCPP_ERROR(
            get_logger(),
            "Position sync write failed, result=%d (%s)",
            result,
            packetHandler_->getTxRxResult(result));
        return false;
    }

    return true;
}

bool ServoComponent::WriteJointVelocities(
    const std::vector<int32_t> & velocities)
{
    std::lock_guard<std::mutex> lock(port_mutex_);

    if (groupSyncWriteVelocity_ == nullptr || velocities.size() != joints_.size())
    {
        return false;
    }

    groupSyncWriteVelocity_->clearParam();

    bool all_added = true;

    for (size_t i = 0; i < joints_.size(); ++i)
    {
        const int32_t target = velocities[i];

        uint8_t param[4] = {
            DXL_LOBYTE(DXL_LOWORD(target)),
            DXL_HIBYTE(DXL_LOWORD(target)),
            DXL_LOBYTE(DXL_HIWORD(target)),
            DXL_HIBYTE(DXL_HIWORD(target))
        };

        if (!groupSyncWriteVelocity_->addParam(
                joints_[i].id,
                param))
        {
            all_added = false;
            RCLCPP_ERROR(
                get_logger(),
                "Failed to add velocity for ID %d",
                joints_[i].id);
        }
    }

    if (!all_added)
    {
        groupSyncWriteVelocity_->clearParam();
        return false;
    }

    const int result = groupSyncWriteVelocity_->txPacket();
    groupSyncWriteVelocity_->clearParam();

    if (result != COMM_SUCCESS)
    {
        RCLCPP_ERROR(
            get_logger(),
            "Velocity sync write failed, result=%d (%s)",
            result,
            packetHandler_->getTxRxResult(result));
        return false;
    }

    return true;
}

bool ServoComponent::ReadJointFeedback()
{
    std::lock_guard<std::mutex> port_lock(port_mutex_);

    if (groupSyncReadFeedback_ == nullptr)
    {
        return false;
    }

    groupSyncReadFeedback_->clearParam();

    for (const auto & joint : joints_)
    {
        if (!groupSyncReadFeedback_->addParam(joint.id))
        {
            RCLCPP_ERROR(
                get_logger(),
                "Failed to add feedback read for ID %d",
                joint.id);
            groupSyncReadFeedback_->clearParam();
            return false;
        }
    }

    const int result = groupSyncReadFeedback_->txRxPacket();

    if (result != COMM_SUCCESS)
    {
        RCLCPP_ERROR_THROTTLE(
            get_logger(),
            *get_clock(),
            2000,
            "Feedback read failed, result=%d (%s)",
            result,
            packetHandler_->getTxRxResult(result));
        groupSyncReadFeedback_->clearParam();
        return false;
    }

    std::lock_guard<std::mutex> state_lock(state_mutex_);

    for (size_t i = 0; i < joints_.size(); ++i)
    {
        const uint8_t id = joints_[i].id;

        if (!groupSyncReadFeedback_->isAvailable(
                id,
                ADDR_PRESENT_CURRENT,
                SYNC_READ_FEEDBACK_LENGTH))
        {
            RCLCPP_WARN_THROTTLE(
                get_logger(),
                *get_clock(),
                2000,
                "Feedback not available for ID %d",
                id);
            continue;
        }

        joint_positions_[i] =
            static_cast<int32_t>(
                groupSyncReadFeedback_->getData(
                    id,
                    ADDR_PRESENT_POSITION,
                    4));

        joint_velocities_[i] =
            static_cast<int32_t>(
                groupSyncReadFeedback_->getData(
                    id,
                    ADDR_PRESENT_VELOCITY,
                    4));

        joint_currents_[i] =
            static_cast<int16_t>(
                groupSyncReadFeedback_->getData(
                    id,
                    ADDR_PRESENT_CURRENT,
                    2));
    }

    groupSyncReadFeedback_->clearParam();
    return true;
}

bool ServoComponent::ReadJointTemperatures()
{
    std::lock_guard<std::mutex> port_lock(port_mutex_);

    if (groupSyncReadTemperature_ == nullptr)
    {
        return false;
    }

    groupSyncReadTemperature_->clearParam();

    for (const auto & joint : joints_)
    {
        if (!groupSyncReadTemperature_->addParam(joint.id))
        {
            RCLCPP_ERROR(
                get_logger(),
                "Failed to add temperature read for ID %d",
                joint.id);
            groupSyncReadTemperature_->clearParam();
            return false;
        }
    }

    const int result = groupSyncReadTemperature_->txRxPacket();

    if (result != COMM_SUCCESS)
    {
        RCLCPP_ERROR_THROTTLE(
            get_logger(),
            *get_clock(),
            2000,
            "Temperature read failed, result=%d (%s)",
            result,
            packetHandler_->getTxRxResult(result));
        groupSyncReadTemperature_->clearParam();
        return false;
    }

    std::lock_guard<std::mutex> state_lock(state_mutex_);

    for (size_t i = 0; i < joints_.size(); ++i)
    {
        const uint8_t id = joints_[i].id;

        if (!groupSyncReadTemperature_->isAvailable(
                id,
                SYNC_READ_TEMP_START,
                SYNC_READ_TEMP_LENGTH))
        {
            continue;
        }

        joint_temperatures_[i] =
            static_cast<uint8_t>(
                groupSyncReadTemperature_->getData(
                    id,
                    ADDR_PRESENT_TEMPERATURE,
                    1));

        if (joint_temperatures_[i] >= TEMPERATURE_WARNING_C)
        {
            RCLCPP_WARN_THROTTLE(
                get_logger(),
                *get_clock(),
                2000,
                "ID %d temperature is %u C",
                id,
                joint_temperatures_[i]);
        }
    }

    groupSyncReadTemperature_->clearParam();
    return true;
}

void ServoComponent::FeedbackTimerCallback()
{
    if (!initialized_.load(std::memory_order_acquire))
    {
        return;
    }

    ReadJointFeedback();

    if (hardware_ready_.load(std::memory_order_acquire))
    {
        std::vector<uint8_t> vel_ids;
        {
            std::lock_guard<std::mutex> lock(state_mutex_);
            for (size_t i = 0; i < joints_.size(); ++i)
            {
                if (joint_modes_[i] == VELOCITY_MODE)
                {
                    vel_ids.push_back(joints_[i].id);
                }
            }
        }

        const int64_t now_ns = this->now().nanoseconds();
        const int64_t last_ns =
            last_velocity_command_ns_.load(
                std::memory_order_acquire);

        const bool timed_out =
            !vel_ids.empty() &&
            (now_ns - last_ns) >
            static_cast<int64_t>(VELOCITY_COMMAND_TIMEOUT_MS) * 1000000LL;

        if (timed_out &&
            !velocity_watchdog_stopped_.exchange(
                true,
                std::memory_order_acq_rel))
        {
            RCLCPP_WARN(
                get_logger(),
                "Velocity command timeout; stopping joints");

            std::lock_guard<std::mutex> port_lock(port_mutex_);
            if (groupSyncWriteVelocity_ != nullptr)
            {
                groupSyncWriteVelocity_->clearParam();
                uint8_t zero[4] = {0, 0, 0, 0};
                for (const uint8_t id : vel_ids)
                {
                    groupSyncWriteVelocity_->addParam(id, zero);
                }
                groupSyncWriteVelocity_->txPacket();
                groupSyncWriteVelocity_->clearParam();
            }
        }
    }

    msgs::msg::JointFeedback msg;
    msg.header.stamp = this->now();

    {
        std::lock_guard<std::mutex> lock(state_mutex_);

        for (size_t i = 0; i < joints_.size(); ++i)
        {
            const int idx = static_cast<int>(i);
            msg.name.push_back(joints_[i].name);

            msg.position.push_back(
                PulseToRad(joint_positions_[i], idx));

            msg.velocity.push_back(
                VelocityUnitToRadS(
                    joint_velocities_[i],
                    idx));

            msg.current.push_back(
                RawCurrentToAmpere(joint_currents_[i], idx));
        }
    }

    joint_feedback_pub_->publish(msg);
}

void ServoComponent::TemperatureTimerCallback()
{
    if (!initialized_.load(std::memory_order_acquire))
    {
        return;
    }

    ReadJointTemperatures();

    std_msgs::msg::Float32MultiArray msg;

    {
        std::lock_guard<std::mutex> lock(state_mutex_);

        for (const uint8_t temperature : joint_temperatures_)
        {
            msg.data.push_back(
                static_cast<float>(temperature));
        }
    }

    joint_temperature_pub_->publish(msg);
}

int ServoComponent::FindJointIndexById(int32_t id) const
{
    for (size_t i = 0; i < joints_.size(); ++i)
    {
        if (static_cast<int32_t>(joints_[i].id) == id)
        {
            return static_cast<int>(i);
        }
    }
    return -1;
}

bool ServoComponent::IsValidPosition(
    double rad,
    int joint_index) const
{
    if (joint_index < 0 || joint_index >= static_cast<int>(joints_.size()))
    {
        return false;
    }

    return std::isfinite(rad) &&
           rad >= joints_[joint_index].min_position_rad &&
           rad <= joints_[joint_index].max_position_rad;
}

double ServoComponent::PulsesPerRad(int joint_index) const
{
    if (joint_index < 0 || joint_index >= static_cast<int>(joints_.size()))
    {
        return 0.0;
    }

    return joints_[joint_index].model == 54
        ? PULSES_PER_RAD_PH54
        : PULSES_PER_RAD_PH42;
}

double ServoComponent::WrapRadians(double rad) const
{
    if (!std::isfinite(rad))
    {
        return 0.0;
    }

    constexpr double TWO_PI = 2.0 * PI;
    rad = std::fmod(rad + PI, TWO_PI);

    if (rad < 0.0)
    {
        rad += TWO_PI;
    }

    return rad - PI;
}

int32_t ServoComponent::RadToPulse(
    double rad,
    int joint_index) const
{
    const double factor = PulsesPerRad(joint_index);

    if (factor <= 0.0)
    {
        return 0;
    }

    const double pulse =
        (rad + joints_[joint_index].zero_offset_rad) *
        factor *
        static_cast<double>(joints_[joint_index].direction);

    if (pulse > static_cast<double>(std::numeric_limits<int32_t>::max()))
    {
        return std::numeric_limits<int32_t>::max();
    }

    if (pulse < static_cast<double>(std::numeric_limits<int32_t>::min()))
    {
        return std::numeric_limits<int32_t>::min();
    }

    return static_cast<int32_t>(std::lround(pulse));
}

double ServoComponent::PulseToRad(
    int32_t pulse,
    int joint_index) const
{
    const double factor = PulsesPerRad(joint_index);

    if (factor <= 0.0)
    {
        return 0.0;
    }

    const double rad =
        static_cast<double>(pulse) /
        factor *
        static_cast<double>(joints_[joint_index].direction) -
        joints_[joint_index].zero_offset_rad;

    if (joint_modes_[joint_index] == EXTENDED_POSITION_MODE)
    {
        return rad;
    }
    return WrapRadians(rad);
}

int32_t ServoComponent::RadSToVelocityUnit(
    double rad_s,
    int joint_index) const
{
    if (joint_index < 0 || joint_index >= static_cast<int>(joints_.size()) ||
        !std::isfinite(rad_s))
    {
        return 0;
    }

    const double unit =
        rad_s /
        VELOCITY_RAD_S_PER_UNIT *
        static_cast<double>(joints_[joint_index].direction);

    if (unit > static_cast<double>(std::numeric_limits<int32_t>::max()))
    {
        return std::numeric_limits<int32_t>::max();
    }

    if (unit < static_cast<double>(std::numeric_limits<int32_t>::min()))
    {
        return std::numeric_limits<int32_t>::min();
    }

    return static_cast<int32_t>(std::lround(unit));
}

double ServoComponent::VelocityUnitToRadS(
    int32_t unit,
    int joint_index) const
{
    if (joint_index < 0 || joint_index >= static_cast<int>(joints_.size()))
    {
        return 0.0;
    }

    return static_cast<double>(unit) *
           VELOCITY_RAD_S_PER_UNIT *
           static_cast<double>(joints_[joint_index].direction);
}

double ServoComponent::RawCurrentToAmpere(
    int16_t raw,
    int joint_index) const
{
    if (joint_index < 0 || joint_index >= static_cast<int>(joints_.size()))
    {
        return 0.0;
    }

    return static_cast<double>(raw) *
           CURRENT_A_PER_UNIT *
           static_cast<double>(joints_[joint_index].direction);
}

}  // namespace servo_driver

RCLCPP_COMPONENTS_REGISTER_NODE(servo_driver::ServoComponent)