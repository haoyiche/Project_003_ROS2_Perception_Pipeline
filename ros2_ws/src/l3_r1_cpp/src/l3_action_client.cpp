#include <chrono>
#include <cstdint>
#include <iostream>
#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "l3_interfaces/action/locate_object.hpp"

using Action = l3_interfaces::action::LocateObject;
using GoalHandle = rclcpp_action::ClientGoalHandle<Action>;
using namespace std::chrono_literals;

int run()
{
    auto node =
        rclcpp::Node::make_shared("l3_action_client");

    const auto steps =
        node->declare_parameter<std::int64_t>(
            "steps", 12);

    const auto cancel_after =
        node->declare_parameter<std::int64_t>(
            "cancel_after_step", 0);

    if (steps < -1000 || steps > 1000 ||
        cancel_after < 0 || cancel_after > 40) {

        std::cerr << "INVALID_CLIENT_CONFIG\n";
        return 1;
    }

    auto client = rclcpp_action::create_client<Action>(
        node, "/l3/locate_object");

    if (!client->wait_for_action_server(5s)) {
        std::cerr << "ACTION_UNAVAILABLE\n";
        return 4;
    }

    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);

    Action::Goal goal;
    goal.steps = static_cast<std::int32_t>(steps);

    std::int32_t observed_steps = 0;
    bool cancel_sent = false;

    auto options =
        rclcpp_action::Client<Action>::SendGoalOptions();

    options.feedback_callback =
        [&observed_steps](
            GoalHandle::SharedPtr,
            const std::shared_ptr<
                const Action::Feedback> feedback)
        {
            observed_steps = feedback->completed_steps;

            std::cout
                << "FEEDBACK_STEP=" << observed_steps
                << " PROGRESS=" << feedback->progress
                << std::endl;
        };

    auto goal_future =
        client->async_send_goal(goal, options);

    if (executor.spin_until_future_complete(
            goal_future, 3s)
        != rclcpp::FutureReturnCode::SUCCESS) {

        std::cerr << "GOAL_RESPONSE_TIMEOUT\n";
        return 5;
    }

    auto handle = goal_future.get();

    if (!handle) {
        std::cout << "GOAL_REJECTED\n";
        return 3;
    }

    std::cout << "GOAL_ACCEPTED\n";

    auto result_future =
        client->async_get_result(handle);

    const auto deadline =
        std::chrono::steady_clock::now() + 15s;

    while (rclcpp::ok()) {
        const auto status =
            executor.spin_until_future_complete(
                result_future, 50ms);

        if (status == rclcpp::FutureReturnCode::SUCCESS) {
            break;
        }

        if (status == rclcpp::FutureReturnCode::INTERRUPTED ||
            std::chrono::steady_clock::now() >= deadline) {

            std::cerr << "RESULT_WAIT_FAILED\n";
            return 5;
        }

        if (!cancel_sent &&
            cancel_after > 0 &&
            observed_steps >= cancel_after) {

            cancel_sent = true;

            std::cout << "CANCEL_REQUESTED\n";

            auto cancel_future =
                client->async_cancel_goal(handle);

            if (executor.spin_until_future_complete(
                    cancel_future, 2s)
                != rclcpp::FutureReturnCode::SUCCESS) {

                std::cerr << "CANCEL_RESPONSE_TIMEOUT\n";
                return 5;
            }

            auto cancel_response = cancel_future.get();

            if (cancel_response->return_code != 0 ||
                cancel_response->goals_canceling.empty()) {

                std::cerr << "CANCEL_NOT_ACCEPTED\n";
                return 7;
            }

            std::cout << "CANCEL_ACCEPTED\n";
        }
    }

    if (!rclcpp::ok()) {
        return 5;
    }

    const auto wrapped = result_future.get();

    if (!wrapped.result) {
        std::cerr << "MISSING_RESULT\n";
        return 7;
    }

    std::cout
        << "COMPLETED_STEPS="
        << wrapped.result->completed_steps << '\n'
        << "MESSAGE="
        << wrapped.result->message << '\n';

    switch (wrapped.code) {
        case rclcpp_action::ResultCode::SUCCEEDED:
            std::cout << "RESULT=SUCCEEDED\n";
            return 0;

        case rclcpp_action::ResultCode::ABORTED:
            std::cout << "RESULT=ABORTED\n";
            return 2;

        case rclcpp_action::ResultCode::CANCELED:
            std::cout << "RESULT=CANCELED\n";
            return 6;

        default:
            std::cerr << "RESULT=UNKNOWN\n";
            return 7;
    }
}

int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);

    const int rc = run();

    rclcpp::shutdown();
    return rc;
}
