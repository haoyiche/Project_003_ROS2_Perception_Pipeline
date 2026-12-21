#include <chrono>
#include <cstdint>
#include <iostream>
#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "std_srvs/srv/trigger.hpp"

using Trigger = std_srvs::srv::Trigger;
using namespace std::chrono_literals;

int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);

    auto node =
        rclcpp::Node::make_shared("l3_service_client");

    const auto response_timeout_ms =
        node->declare_parameter<std::int64_t>(
            "response_timeout_ms", 2000);

    if (response_timeout_ms <= 0 ||
        response_timeout_ms > 10000) {

        RCLCPP_ERROR(
            node->get_logger(),
            "Invalid response_timeout_ms");

        rclcpp::shutdown();
        return 1;
    }

    auto client = node->create_client<Trigger>(
        "/l3/get_perception_status");

    if (!client->wait_for_service(5s)) {
        std::cerr << "SERVICE_UNAVAILABLE\n";
        rclcpp::shutdown();
        return 3;
    }

    auto request =
        std::make_shared<Trigger::Request>();

    auto future =
        client->async_send_request(request);

    const auto status =
        rclcpp::spin_until_future_complete(
            node, future,
            std::chrono::milliseconds(
                response_timeout_ms));

    if (status != rclcpp::FutureReturnCode::SUCCESS) {
        client->remove_pending_request(future);

        const bool timed_out =
            status == rclcpp::FutureReturnCode::TIMEOUT;

        std::cerr << (timed_out
            ? "RESPONSE_TIMEOUT"
            : "REQUEST_INTERRUPTED") << '\n';

        rclcpp::shutdown();
        return timed_out ? 4 : 5;
    }

    const auto response = future.get();

    std::cout << "COMMUNICATION_OK\n";

    std::cout << "BUSINESS_SUCCESS="
              << (response->success ? "true" : "false")
              << '\n';

    std::cout << "MESSAGE="
              << response->message << '\n';

    const int exit_code = response->success ? 0 : 2;

    rclcpp::shutdown();

    return exit_code;
}
