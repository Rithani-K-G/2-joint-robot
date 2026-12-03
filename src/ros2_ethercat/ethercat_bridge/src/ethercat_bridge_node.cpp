
#include <rclcpp/rclcpp.hpp>
#include <moveit_msgs/msg/display_trajectory.hpp>

#include "ethercat_bridge/cia402_converter.hpp"
#include <soem/soem.h>

#include <memory>
#include <functional>
#include <stdexcept>
#include <string>
#include <algorithm>

class EthercatBridge : public rclcpp::Node
{
public:

    EthercatBridge()
        : Node("ethercat_bridge")
    {
        units_per_revolution_ =
            declare_parameter<double>(
                "command_units_per_revolution", 10000.0);

        interface_name_ =
            declare_parameter<std::string>(
                "ethercat_interface", "enp3s0");

        if (units_per_revolution_ <= 0.0)
        {
            throw std::invalid_argument(
                "command_units_per_revolution must be positive");
        }

        // Initialize SOEM on the selected Ethernet interface.
        if (!ecx_init(&context_, interface_name_.c_str()))
        {
            throw std::runtime_error(
                "SOEM initialization failed. Check interface and permissions.");
        }

        soem_initialized_ = true;

        RCLCPP_INFO(
            get_logger(),
            "SOEM initialized on interface: %s",
            interface_name_.c_str());

        // Scan for EtherCAT slaves.
        const int slave_count = ecx_config_init(&context_);

        RCLCPP_INFO(
            get_logger(),
            "EtherCAT slaves detected: %d",
            slave_count);

        if (slave_count == 0)
        {
            RCLCPP_WARN(
                get_logger(),
                "No EtherCAT slave detected. Continuing with read-only frame test.");
        }

        // Receive planned trajectories from MoveIt.
        trajectory_subscription_ =
            create_subscription<
                moveit_msgs::msg::DisplayTrajectory>(
                "/display_planned_path",
                10,
                std::bind(
                    &EthercatBridge::trajectory_callback,
                    this,
                    std::placeholders::_1));

        // Send a read-only EtherCAT broadcast every 100 ms.
        ethercat_timer_ = create_wall_timer(
            std::chrono::milliseconds(100),
            std::bind(
                &EthercatBridge::ethercat_transmit_callback,
                this));

        RCLCPP_INFO(
            get_logger(),
            "Bridge ready. Waiting for MoveIt trajectories and sending EtherCAT BRD frames.");
    }

    ~EthercatBridge()
    {
        if (soem_initialized_)
        {
            ecx_close(&context_);
        }
    }

private:

    ecx_contextt context_{};

    bool soem_initialized_ = false;

    double units_per_revolution_;

    std::string interface_name_;

    rclcpp::Subscription<
        moveit_msgs::msg::DisplayTrajectory>::SharedPtr
        trajectory_subscription_;

    rclcpp::TimerBase::SharedPtr ethercat_timer_;

    void trajectory_callback(
        const moveit_msgs::msg::DisplayTrajectory::SharedPtr msg)
    {
        if (msg->trajectory.empty())
            return;

        const auto &trajectory =
            msg->trajectory[0].joint_trajectory;

        const auto &names = trajectory.joint_names;

        auto j1 = std::find(
            names.begin(), names.end(), "joint1");

        auto j2 = std::find(
            names.begin(), names.end(), "joint2");

        if (j1 == names.end() || j2 == names.end())
        {
            RCLCPP_ERROR(
                get_logger(),
                "joint1 or joint2 missing from trajectory.");
            return;
        }

        const size_t index1 =
            std::distance(names.begin(), j1);

        const size_t index2 =
            std::distance(names.begin(), j2);

        RCLCPP_INFO(
            get_logger(),
            "Received trajectory: %zu points",
            trajectory.points.size());

        for (size_t i = 0; i < trajectory.points.size(); ++i)
        {
            const auto &point = trajectory.points[i];

            if (point.positions.size() <=
                std::max(index1, index2))
            {
                continue;
            }

            try
            {
                const int32_t position1 =
                    ethercat_bridge::radians_to_position(
                        point.positions[index1],
                        units_per_revolution_);

                const int32_t position2 =
                    ethercat_bridge::radians_to_position(
                        point.positions[index2],
                        units_per_revolution_);

                RCLCPP_INFO(
                    get_logger(),
                    "Point %zu | J1: %.4f rad -> %d | J2: %.4f rad -> %d",
                    i,
                    point.positions[index1], position1,
                    point.positions[index2], position2);
            }
            catch (const std::exception &e)
            {
                RCLCPP_ERROR(
                    get_logger(), "%s", e.what());
            }
        }
    }

    void ethercat_transmit_callback()
    {
        // Read EtherCAT Type register (0x0000).
        // BRD is a read-only broadcast command.
        uint16_t ethercat_type = 0;

        const int wkc = ecx_BRD(
            &context_.port,
            0x0000,
            ECT_REG_TYPE,
            sizeof(ethercat_type),
            &ethercat_type,
            EC_TIMEOUTRET);

        RCLCPP_INFO_THROTTLE(
            get_logger(),
            *get_clock(),
            2000,
            "EtherCAT BRD frame transmitted | WKC: %d | Type: 0x%04X",
            wkc,
            ethercat_type);
    }
};

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);

    try
    {
        auto node =
            std::make_shared<EthercatBridge>();

        rclcpp::spin(node);
    }
    catch (const std::exception &e)
    {
        RCLCPP_ERROR(
            rclcpp::get_logger("ethercat_bridge"),
            "Error: %s",
            e.what());
    }

    rclcpp::shutdown();

    return 0;
}
