#include <chrono>
#include <cstdint>
#include <memory>
#include <thread>

#include "rclcpp/rclcpp.hpp"
#include "std_srvs/srv/trigger.hpp"

using Trigger = std_srvs::srv::Trigger;

int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);

    auto node =
        rclcpp::Node::make_shared("l3_service_server");

    node->declare_parameter<bool>(
        "perception_ready", true);

    // Startup-only fault injection for testing.
    const auto delay_ms =
        node->declare_parameter<std::int64_t>(
            "test_delay_ms", 0);

    if (delay_ms < 0 || delay_ms > 5000) {
        RCLCPP_ERROR(node->get_logger(),
            "Invalid test_delay_ms");
        rclcpp::shutdown();
        return 1;
    }

    auto service = node->create_service<Trigger>(
        "/l3/get_perception_status",

        [node, delay_ms](
            const std::shared_ptr<Trigger::Request>,
            std::shared_ptr<Trigger::Response> response)
        {
            RCLCPP_INFO(node->get_logger(),
                "REQUEST_RECEIVED");

            if (delay_ms > 0) {
                std::this_thread::sleep_for(
                    std::chrono::milliseconds(delay_ms));
            }

            const bool ready =
                node->get_parameter(
                    "perception_ready").as_bool();

            response->success = ready;

            response->message = ready
                ? "Perception ready"
                : "Perception not ready";

            RCLCPP_INFO(node->get_logger(),
                "RESPONSE_PREPARED: %s",
                response->message.c_str());
        });

    RCLCPP_INFO(node->get_logger(),
        "SERVICE_SERVER_READY");

    rclcpp::spin(node);
    rclcpp::shutdown();

    return 0;
}
