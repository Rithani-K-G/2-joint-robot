
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>

#include "ethercat_bridge/cia402_converter.hpp"

#include <iomanip>
#include <memory>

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
                std_msgs::msg::Float64MultiArray>(
                "/forward_position_controller/commands",
                10,
                std::bind(
                    &EthercatBridge::command_callback,
                    this,
                    std::placeholders::_1));

        RCLCPP_INFO(
            this->get_logger(),
            "EtherCAT bridge started. Waiting for joint commands.");
    }

private:

    double units_per_revolution_;

    void command_callback(
        const std_msgs::msg::Float64MultiArray::SharedPtr msg)
    {
        if (msg->data.empty())
            return;

        const double joint_position = msg->data[0];

        ethercat_bridge::RxPdoCsp pdo{};

        // Safe packet-test value: do not enable a drive.
        pdo.control_word = 0x0000;

        // CiA 402: CSP mode
        pdo.operation_mode = 8;

        try
        {
            pdo.target_position =
                ethercat_bridge::radians_to_position(
                    joint_position,
                    units_per_revolution_);
        }
        catch (const std::exception& e)
        {
            RCLCPP_ERROR(
                this->get_logger(), "%s", e.what());
            return;
        }

        const auto payload =
            ethercat_bridge::serialize_csp(pdo);

        RCLCPP_INFO(
            this->get_logger(),
            "ROS position: %.4f rad | Drive position: %d",
            joint_position,
            pdo.target_position);

        std::ostringstream output;

        output << "PDO test payload: ";

        for (const auto byte : payload)
        {
            output << std::hex
                   << std::setw(2)
                   << std::setfill('0')
                   << static_cast<int>(byte)
                   << " ";
        }

        RCLCPP_INFO(
            this->get_logger(), "%s",
            output.str().c_str());
    }

    rclcpp::Subscription<
        std_msgs::msg::Float64MultiArray>::SharedPtr subscription_;
};

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);

    rclcpp::spin(
        std::make_shared<EthercatBridge>());

    rclcpp::shutdown();

    return 0;
}
