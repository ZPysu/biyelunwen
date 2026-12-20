#include <algorithm>
#include <cmath>
#include <memory>

#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>

#include "single_vehicle_localization/gps_conversion.hpp"

// ============================================================================
// 文件：gps_to_local.cpp
// 功能：GPS 经纬度 → map 局部坐标转换节点。
//
// 输入：/gps/fix（sensor_msgs/NavSatFix，北斗/GPS 原始观测）
// 输出：/gps/local_pose（geometry_msgs/PoseWithCovarianceStamped，map 系）
//
// 转换采用以参考经纬度为原点的局部等距圆柱投影（见 gps_conversion.hpp），
// 并通过 enu_to_map_yaw_deg 将东北天（ENU）方向旋转到 map 坐标系。
// 输出的协方差只填充 x/y 两轴（sigma^2），其余分量置大值 1e6，
// 表示本观测不提供航向、速度、高度等信息。
// ============================================================================

namespace single_vehicle_localization
{

class GpsToLocal final : public rclcpp::Node
{
public:
  GpsToLocal()
  : Node("gps_to_local")
  {
    // 参考原点（默认北京天安门附近，仿真中与 world 的经纬度保持一致）
    latitude_reference_ = declare_parameter("latitude_ref", 39.9088);
    longitude_reference_ = declare_parameter("longitude_ref", 116.3975);
    // ENU → map 的旋转角（度）
    enu_to_map_yaw_deg_ = declare_parameter("enu_to_map_yaw_deg", 0.0);
    // GPS 噪声标准差（m），用于填充观测协方差
    gps_noise_stddev_ = declare_parameter("gps_noise_stddev", 2.0);
    publisher_ = create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
      "gps/local_pose", 10);
    subscription_ = create_subscription<sensor_msgs::msg::NavSatFix>(
      "gps/fix", rclcpp::SensorDataQoS(),
      std::bind(&GpsToLocal::on_fix, this, std::placeholders::_1));
  }

private:
  /// /gps/fix 回调：状态有效时转换为 map 系位姿并发布。
  void on_fix(const sensor_msgs::msg::NavSatFix::SharedPtr message)
  {
    // STATUS_FIX 以下视为无效定位（如无星、仅星历），限频告警后丢弃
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
    // 标准差下限保护 0.05m，避免零协方差导致滤波器过度信任 GPS
    const double sigma = std::max(0.05, std::abs(gps_noise_stddev_));
    geometry_msgs::msg::PoseWithCovarianceStamped output;
    output.header = message->header;
    output.header.frame_id = "map";
    output.pose.pose.position.x = point.x;
    output.pose.pose.position.y = point.y;
    // 单位四元数：GPS 不提供航向
    output.pose.pose.orientation.w = 1.0;
    // 6x6 行优先协方差：索引 0=xx，7=yy，其余方向置 1e6 表示不可用
    output.pose.covariance[0] = sigma * sigma;
    output.pose.covariance[7] = sigma * sigma;
    output.pose.covariance[14] = 1e6;
    output.pose.covariance[21] = 1e6;
    output.pose.covariance[28] = 1e6;
    output.pose.covariance[35] = 1e6;
    publisher_->publish(output);
  }

  double latitude_reference_{39.9088};   ///< 参考纬度（度）
  double longitude_reference_{116.3975}; ///< 参考经度（度）
  double enu_to_map_yaw_deg_{0.0};       ///< ENU→map 旋转角（度）
  double gps_noise_stddev_{2.0};         ///< GPS 噪声标准差（m）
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