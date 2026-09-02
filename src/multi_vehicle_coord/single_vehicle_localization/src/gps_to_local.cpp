#include <algorithm>
#include <cmath>
#include <memory>

#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>

#include "single_vehicle_localization/gps_conversion.hpp"

namespace single_vehicle_localization
{

class GpsToLocal final : public rclcpp::Node
{
public:
  GpsToLocal()
  : Node("gps_to_local")
  {
    latitude_reference_ = declare_parameter("latitude_ref", 39.9088);
    longitude_reference_ = declare_parameter("longitude_ref", 116.3975);
    enu_to_map_yaw_deg_ = declare_parameter("enu_to_map_yaw_deg", 0.0);
    gps_noise_stddev_ = declare_parameter("gps_noise_stddev", 2.0);
    publisher_ = create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
      "/gps/local_pose", 10);
    subscription_ = create_subscription<sensor_msgs::msg::NavSatFix>(
      "/gps/fix", rclcpp::SensorDataQoS(),
      std::bind(&GpsToLocal::on_fix, this, std::placeholders::_1));
  }

private:
  void on_fix(const sensor_msgs::msg::NavSatFix::SharedPtr message)
  {
    if (message->status.status < sensor_msgs::msg::NavSatStatus::STATUS_FIX) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "忽略无效北斗/GPS定位观测");
      return;
    }
    const auto point = gps_to_map(
      message->latitude, message->longitude,
      latitude_reference_, longitude_reference_, enu_to_map_yaw_deg_);
    if (!point.valid) {
      return;
    }
    const double sigma = std::max(0.05, std::abs(gps_noise_stddev_));
    geometry_msgs::msg::PoseWithCovarianceStamped output;
    output.header = message->header;
    output.header.frame_id = "map";
    output.pose.pose.position.x = point.x;
    output.pose.pose.position.y = point.y;
    output.pose.pose.orientation.w = 1.0;
    output.pose.covariance[0] = sigma * sigma;
    output.pose.covariance[7] = sigma * sigma;
    output.pose.covariance[14] = 1e6;
    output.pose.covariance[21] = 1e6;
    output.pose.covariance[28] = 1e6;
    output.pose.covariance[35] = 1e6;
    publisher_->publish(output);
  }

  double latitude_reference_{39.9088};
  double longitude_reference_{116.3975};
  double enu_to_map_yaw_deg_{0.0};
  double gps_noise_stddev_{2.0};
  rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr publisher_;
  rclcpp::Subscription<sensor_msgs::msg::NavSatFix>::SharedPtr subscription_;
};

}  // namespace single_vehicle_localization

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<single_vehicle_localization::GpsToLocal>());
  rclcpp::shutdown();
  return 0;
}
