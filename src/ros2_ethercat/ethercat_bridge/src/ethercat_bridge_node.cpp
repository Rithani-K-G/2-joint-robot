
#include <rclcpp/rclcpp.hpp>
#include <moveit_msgs/msg/display_trajectory.hpp>

#include "ethercat_bridge/cia402_converter.hpp"

#include <iomanip>
#include <memory>
#include <sstream>
#include <functional>
#include <stdexcept>
#include <algorithm>

class EthercatBridge : public rclcpp::Node
{
public:

    EthercatBridge() : Node("ethercat_bridge")
    {
        units_per_revolution_ =
            this->declare_parameter<double>(
                "command_units_per_revolution", 1.0);

        if (units_per_revolution_ <= 0.0)
        {
            throw std::invalid_argument(
                "command_units_per_revolution must be positive");
        }

        subscription_ =
            this->create_subscription<
                moveit_msgs::msg::DisplayTrajectory>(
                "/display_planned_path",
                10,
                std::bind(
                    &EthercatBridge::trajectory_callback,
                    this,
                    std::placeholders::_1));

        RCLCPP_INFO(
            this->get_logger(),
            "EtherCAT bridge started. Waiting for planned trajectories.");
    }

private:

    double units_per_revolution_;

    void trajectory_callback(
        const moveit_msgs::msg::DisplayTrajectory::SharedPtr msg)
    {
        if (msg->trajectory.empty())
        {
            RCLCPP_WARN(
                this->get_logger(),
                "Received empty trajectory.");
            return;
        }

        const auto &joint_trajectory =
            msg->trajectory[0].joint_trajectory;

        const auto &joint_names =
            joint_trajectory.joint_names;

        auto joint1_it =
            std::find(joint_names.begin(), joint_names.end(), "joint1");

        auto joint2_it =
            std::find(joint_names.begin(), joint_names.end(), "joint2");

        if (joint1_it == joint_names.end() ||
            joint2_it == joint_names.end())
        {
            RCLCPP_ERROR(
                this->get_logger(),
                "joint1 or joint2 not found in trajectory.");
            return;
        }

        const size_t joint1_index =
            std::distance(joint_names.begin(), joint1_it);

        const size_t joint2_index =
            std::distance(joint_names.begin(), joint2_it);

        RCLCPP_INFO(
            this->get_logger(),
            "Received trajectory with %zu points.",
            joint_trajectory.points.size());

        for (size_t i = 0;
             i < joint_trajectory.points.size();
             ++i)
        {
            const auto &point =
                joint_trajectory.points[i];

            if (point.positions.size() <=
                    std::max(joint1_index, joint2_index))
            {
                RCLCPP_WARN(
                    this->get_logger(),
                    "Skipping point %zu: position data is incomplete.",
                    i);
                continue;
            }

            const double joint1_rad =
                point.positions[joint1_index];

            const double joint2_rad =
                point.positions[joint2_index];

            ethercat_bridge::RxPdoCsp pdo1{};
            ethercat_bridge::RxPdoCsp pdo2{};

            // Safe test value: drive remains disabled.
            pdo1.control_word = 0x0000;
            pdo2.control_word = 0x0000;

            // CiA 402 Cyclic Synchronous Position mode.
            pdo1.operation_mode = 8;
            pdo2.operation_mode = 8;

            try
            {
                pdo1.target_position =
                    ethercat_bridge::radians_to_position(
                        joint1_rad, units_per_revolution_);

                pdo2.target_position =
                    ethercat_bridge::radians_to_position(
                        joint2_rad, units_per_revolution_);
            }
            catch (const std::exception &e)
            {
                RCLCPP_ERROR(
                    this->get_logger(), "%s", e.what());
                continue;
            }

            const auto payload1 =
                ethercat_bridge::serialize_csp(pdo1);

            const auto payload2 =
                ethercat_bridge::serialize_csp(pdo2);

            std::ostringstream output1;
            std::ostringstream output2;

            for (const auto byte : payload1)
            {
                output1 << std::hex
                        << std::setw(2)
                        << std::setfill('0')
                        << static_cast<int>(byte) << " ";
            }

            for (const auto byte : payload2)
            {
                output2 << std::hex
                        << std::setw(2)
                        << std::setfill('0')
                        << static_cast<int>(byte) << " ";
            }

            RCLCPP_INFO(
                this->get_logger(),
                "Point %zu | Joint1: %.4f rad -> %d | Joint2: %.4f rad -> %d",
                i,
                joint1_rad, pdo1.target_position,
                joint2_rad, pdo2.target_position);

            RCLCPP_INFO(
                this->get_logger(),
                "Joint1 test payload: %s",
                output1.str().c_str());

            RCLCPP_INFO(
                this->get_logger(),
                "Joint2 test payload: %s",
                output2.str().c_str());
        }
    }

    rclcpp::Subscription<
        moveit_msgs::msg::DisplayTrajectory>::SharedPtr subscription_;
};

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);

    rclcpp::spin(
        std::make_shared<EthercatBridge>());

    rclcpp::shutdown();

    return 0;
}
