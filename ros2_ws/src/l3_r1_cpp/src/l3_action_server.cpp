#include <chrono>
#include <cstdint>
#include <memory>
#include <stdexcept>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "l3_interfaces/action/locate_object.hpp"

using Action = l3_interfaces::action::LocateObject;
using GoalHandle = rclcpp_action::ServerGoalHandle<Action>;
using namespace std::chrono_literals;

class LocateServer : public rclcpp::Node
{
public:
    LocateServer() : Node("l3_action_server")
    {
        abort_at_step_ =
            declare_parameter<std::int64_t>(
                "abort_at_step", 0);

        if (abort_at_step_ < 0 || abort_at_step_ > 40) {
            throw std::runtime_error(
                "Invalid abort_at_step");
        }

        server_ = rclcpp_action::create_server<Action>(
            this,
            "/l3/locate_object",

            // Validate incoming goals.
            [this](
                const rclcpp_action::GoalUUID &,
                std::shared_ptr<const Action::Goal> goal)
            {
                if (busy_) {
                    RCLCPP_WARN(
                        get_logger(),
                        "GOAL_REJECTED_BUSY");

                    return rclcpp_action::GoalResponse::REJECT;
                }

                if (goal->steps < 1 ||
                    goal->steps > 40) {

                    RCLCPP_WARN(
                        get_logger(),
                        "GOAL_REJECTED_INVALID_STEPS");

                    return rclcpp_action::GoalResponse::REJECT;
                }

                busy_ = true;

                return rclcpp_action::GoalResponse::
                    ACCEPT_AND_EXECUTE;
            },

            // Accept cancellation without blocking.
            [this](std::shared_ptr<GoalHandle>)
            {
                RCLCPP_INFO(
                    get_logger(),
                    "CANCEL_ACCEPTED");

                return rclcpp_action::CancelResponse::ACCEPT;
            },

            // Initialize task state and return immediately.
            [this](std::shared_ptr<GoalHandle> handle)
            {
                active_ = handle;
                completed_ = 0;

                RCLCPP_INFO(
                    get_logger(),
                    "GOAL_ACCEPTED");
            });

        timer_ = create_wall_timer(
            250ms,
            [this]() { tick(); });

        RCLCPP_INFO(
            get_logger(),
            "ACTION_SERVER_READY");
    }

private:
    void tick()
    {
        if (!active_) {
            return;
        }

        auto result =
            std::make_shared<Action::Result>();

        // Check cancellation before starting another step.
        if (active_->is_canceling()) {
            result->completed_steps = completed_;
            result->message = "Task canceled";

            active_->canceled(result);

            finish("CANCELED");
            return;
        }

        // Simulate completion of one processing step.
        ++completed_;

        const auto total =
            active_->get_goal()->steps;

        auto feedback =
            std::make_shared<Action::Feedback>();

        feedback->completed_steps = completed_;

        feedback->progress =
            100.0f * completed_ / total;

        active_->publish_feedback(feedback);

        result->completed_steps = completed_;

        // Fault injection: simulate a perception failure.
        if (abort_at_step_ > 0 &&
            completed_ == abort_at_step_) {

            result->message =
                "Simulated perception failure";

            active_->abort(result);

            finish("ABORTED");
            return;
        }

        if (completed_ >= total) {
            result->message =
                "Simulated location completed";

            active_->succeed(result);

            finish("SUCCEEDED");
        }
    }

    void finish(const char * state)
    {
        RCLCPP_INFO(
            get_logger(),
            "TASK_TERMINAL=%s COMPLETED=%d",
            state, completed_);

        active_.reset();
        busy_ = false;
    }

    rclcpp_action::Server<Action>::SharedPtr server_;
    rclcpp::TimerBase::SharedPtr timer_;

    std::shared_ptr<GoalHandle> active_;

    bool busy_{false};

    std::int32_t completed_{0};

    std::int64_t abort_at_step_{0};
};

int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);

    try {
        auto node = std::make_shared<LocateServer>();

        // Single-threaded callback execution.
        rclcpp::spin(node);

    } catch (const std::exception & error) {
        RCLCPP_ERROR(
            rclcpp::get_logger("l3_action_server"),
            "%s", error.what());

        rclcpp::shutdown();
        return 1;
    }

    rclcpp::shutdown();
    return 0;
}
