
#include <chrono>
#include <memory>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
#include "rcl_interfaces/msg/set_parameters_result.hpp"

int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);

    auto node =
        rclcpp::Node::make_shared("l3_talker_param");

    // 业务配置：需要发布的字符串
    const auto text_snapshot =
        node->declare_parameter<std::string>(
            "message_text", "RGBD ready");

    // 实验开关：false = A, true = B
    const auto read_each_tick =
        node->declare_parameter<bool>(
            "read_each_tick", false);

    node->declare_parameter<bool>(
    "publish_enabled", true);


    // EXP010: validate startup parameter
    if (text_snapshot.empty()) {
        RCLCPP_ERROR(
            node->get_logger(),
            "message_text must not be empty");

        rclcpp::shutdown();
        return 1;
    }

    // EXP010: validate runtime parameter changes
    auto parameter_callback_handle =
        node->add_on_set_parameters_callback(
            [](const std::vector<rclcpp::Parameter> & params) {
                rcl_interfaces::msg::SetParametersResult result;
                result.successful = true;

                for (const auto & param : params) {
                    if (param.get_name() != "message_text") {
                        continue;
                    }

                    if (param.get_type() !=
                        rclcpp::ParameterType::PARAMETER_STRING ||
                        param.as_string().empty()) {

                        result.successful = false;
                        result.reason =
                            "message_text must be a non-empty string";
                        return result;
                    }
                }

                return result;
            });

    auto publisher =
        node->create_publisher<std_msgs::msg::String>(
            "/l3/param_chatter", 10);

auto timer = node->create_wall_timer(
    std::chrono::milliseconds(200),
    [node, publisher, text_snapshot, read_each_tick]() {

        // EXP008：运行时发布门禁
        const bool enabled =
            node->get_parameter("publish_enabled").as_bool();

        if (!enabled) {
            return;
        }

        std_msgs::msg::String msg;

            if (read_each_tick) {
                // 方案 B：每次回调读取当前参数
                msg.data = node->get_parameter(
                    "message_text").as_string();
            } else {
                // 方案 A：只使用启动时保存的副本
                msg.data = text_snapshot;
            }

            publisher->publish(msg);
        });

    RCLCPP_INFO(
        node->get_logger(),
        "Parameter experiment started. read_each_tick=%s",
        read_each_tick ? "true" : "false");

    rclcpp::spin(node);
    rclcpp::shutdown();

    return 0;
}
