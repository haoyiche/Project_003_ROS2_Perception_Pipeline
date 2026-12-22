#include <Eigen/Geometry>

#include <rclcpp/rclcpp.hpp>
#include <tf2/exceptions.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_listener.hpp>

#include <l3_interfaces/msg/localization_diagnostic.hpp>

#include <cmath>
#include <limits>
#include <memory>
#include <stdexcept>

using Msg = l3_interfaces::msg::LocalizationDiagnostic;

class CoordinateTransformerCpp : public rclcpp::Node
{
public:
    CoordinateTransformerCpp()
        : Node("coordinate_transformer_cpp"),
          buffer_(get_clock()),
          listener_(buffer_, this, false)
    {
        publisher_ = create_publisher<Msg>(
            "/l3/localization_diagnostic_base", 5
        );

        subscription_ = create_subscription<Msg>(
            "/l3/localization_diagnostic", 5,
            [this](Msg::ConstSharedPtr msg)
            {
                on_diagnostic(*msg);
            }
        );

        RCLCPP_INFO(
            get_logger(),
            "CPP_COORDINATE_TRANSFORMER_READY"
        );
    }

private:
    void on_diagnostic(const Msg& msg)
    {
        Msg result = msg;

        const double nan =
            std::numeric_limits<double>::quiet_NaN();

        result.publishable = false;
        result.has_diagnostic_centroid = false;

        result.diagnostic_centroid_m.x = nan;
        result.diagnostic_centroid_m.y = nan;
        result.diagnostic_centroid_m.z = nan;

        const auto& p = msg.diagnostic_centroid_m;

        const Eigen::Vector3d point(p.x, p.y, p.z);

        auto reject = [&](const char* status,
                          const char* reason)
        {
            result.status = status;
            result.reason = reason;
        };

        if (
            msg.publishable ||
            msg.header.frame_id != "camera_optical_frame" ||
            (msg.header.stamp.sec == 0 &&
             msg.header.stamp.nanosec == 0)
        )
        {
            reject(
                "INPUT_REJECTED",
                "INVALID_DIAGNOSTIC_HEADER"
            );
        }
        else if (!msg.has_diagnostic_centroid)
        {
            if (
                msg.status == "DIAGNOSTIC_ONLY" ||
                !(std::isnan(p.x) &&
                  std::isnan(p.y) &&
                  std::isnan(p.z))
            )
            {
                reject(
                    "INPUT_REJECTED",
                    "INVALID_DIAGNOSTIC"
                );
            }

            // Otherwise propagate upstream rejection.
        }
        else if (
            msg.status != "DIAGNOSTIC_ONLY" ||
            msg.valid_point_count == 0 ||
            !point.allFinite()
        )
        {
            reject(
                "INPUT_REJECTED",
                "INVALID_DIAGNOSTIC"
            );
        }
        else
        {
            try
            {
                // Exact acquisition timestamp.
                // No timeout wait, no latest fallback.

                const auto tf = buffer_.lookupTransform(
                    "base_link",
                    msg.header.frame_id,
                    rclcpp::Time(msg.header.stamp)
                );

                const auto& r = tf.transform.rotation;
                const auto& d = tf.transform.translation;

                // Eigen constructor: w, x, y, z.
                const Eigen::Quaterniond q(
                    r.w, r.x, r.y, r.z
                );

                const Eigen::Vector3d t(
                    d.x, d.y, d.z
                );

                if (
                    !q.coeffs().allFinite() ||
                    !std::isfinite(q.norm()) ||
                    q.norm() < 1e-12 ||
                    !t.allFinite()
                )
                {
                    throw std::invalid_argument(
                        "INVALID_TRANSFORM"
                    );
                }

                const Eigen::Matrix3d R =
                    q.normalized().toRotationMatrix();

                const Eigen::Vector3d converted =
                    R * point + t;

                if (!converted.allFinite())
                {
                    throw std::invalid_argument(
                        "NONFINITE_TRANSFORM_RESULT"
                    );
                }

                result.diagnostic_centroid_m.x =
                    converted.x();

                result.diagnostic_centroid_m.y =
                    converted.y();

                result.diagnostic_centroid_m.z =
                    converted.z();

                result.header.frame_id = "base_link";
                result.has_diagnostic_centroid = true;
            }
            catch (const tf2::ExtrapolationException&)
            {
                reject(
                    "TF_UNAVAILABLE",
                    "ExtrapolationException"
                );
            }
            catch (const tf2::LookupException&)
            {
                reject(
                    "TF_UNAVAILABLE",
                    "LookupException"
                );
            }
            catch (const tf2::ConnectivityException&)
            {
                reject(
                    "TF_UNAVAILABLE",
                    "ConnectivityException"
                );
            }
            catch (const tf2::TransformException&)
            {
                reject(
                    "TF_UNAVAILABLE",
                    "TransformException"
                );
            }
            catch (const std::exception& e)
            {
                reject(
                    "TF_PROCESSING_ERROR",
                    "ValueError"
                );

                RCLCPP_ERROR(
                    get_logger(), "%s", e.what()
                );
            }
        }

        publisher_->publish(result);
    }

    // Buffer must outlive its listener.
    tf2_ros::Buffer buffer_;
    tf2_ros::TransformListener listener_;

    rclcpp::Publisher<Msg>::SharedPtr publisher_;
    rclcpp::Subscription<Msg>::SharedPtr subscription_;
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);

    rclcpp::spin(
        std::make_shared<CoordinateTransformerCpp>()
    );

    rclcpp::shutdown();

    return 0;
}
