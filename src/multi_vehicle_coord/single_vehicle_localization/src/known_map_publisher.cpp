#include <fstream>
#include <memory>
#include <string>

#include <nav_msgs/msg/occupancy_grid.hpp>
#include <rclcpp/rclcpp.hpp>

namespace single_vehicle_localization
{

class KnownMapPublisher final : public rclcpp::Node
{
public:
  KnownMapPublisher()
  : Node("known_map_publisher")
  {
    map_file_ = declare_parameter<std::string>("map_file", "");
    // 分辨率/原点/阈值必须与地图同名 .yaml 保持一致，由 launch 从该 yaml 读取后传入。
    map_resolution_ = declare_parameter("map_resolution", 0.05);
    map_origin_x_ = declare_parameter("map_origin_x", -10.0);
    map_origin_y_ = declare_parameter("map_origin_y", -10.0);
    occupied_thresh_ = declare_parameter("occupied_thresh", 0.65);
    free_thresh_ = declare_parameter("free_thresh", 0.196);
    negate_ = declare_parameter("negate", 0);
    publisher_ = create_publisher<nav_msgs::msg::OccupancyGrid>(
      "/map", rclcpp::QoS(1).reliable().transient_local());
    timer_ = create_wall_timer(
      std::chrono::seconds(1), std::bind(&KnownMapPublisher::publish_map, this));
  }

private:
  bool read_token(std::ifstream & stream, std::string & token)
  {
    while (stream >> token) {
      if (!token.empty() && token.front() == '#') {
        std::string ignored;
        std::getline(stream, ignored);
        continue;
      }
      return true;
    }
    return false;
  }

  // PGM 灰度 → 占据值：与 map_server 语义一致，占据/空闲/未知三值。
  int occupancy_value(int pixel_value) const
  {
    const double gray = negate_ != 0 ? pixel_value : 255.0 - pixel_value;
    const double probability = gray / 255.0;
    if (probability > occupied_thresh_) {return 100;}
    if (probability < free_thresh_) {return 0;}
    return -1;
  }

  void publish_map()
  {
    if (published_) {return;}
    std::ifstream stream(map_file_);
    if (!stream) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000, "无法读取地图文件：%s", map_file_.c_str());
      return;
    }
    std::string token;
    if (!read_token(stream, token) || token != "P2") {
      RCLCPP_ERROR(get_logger(), "当前地图发布器要求 ASCII P2 PGM 格式");
      return;
    }
    std::string width_text, height_text, maximum_text;
    if (!read_token(stream, width_text) || !read_token(stream, height_text) ||
      !read_token(stream, maximum_text))
    {
      RCLCPP_ERROR(get_logger(), "地图文件头部不完整：%s", map_file_.c_str());
      return;
    }
    int width = 0, height = 0, maximum = 0;
    try {
      width = std::stoi(width_text);
      height = std::stoi(height_text);
      maximum = std::stoi(maximum_text);
    } catch (const std::exception &) {
      RCLCPP_ERROR(get_logger(), "地图文件头部含非法数字：%s", map_file_.c_str());
      return;
    }
    if (width <= 0 || height <= 0 || maximum != 255) {
      RCLCPP_ERROR(get_logger(), "地图文件头部非法（要求 maxval=255）：%s", map_file_.c_str());
      return;
    }

    nav_msgs::msg::OccupancyGrid output;
    output.header.frame_id = "map";
    output.info.resolution = map_resolution_;
    output.info.width = static_cast<std::uint32_t>(width);
    output.info.height = static_cast<std::uint32_t>(height);
    output.info.origin.position.x = map_origin_x_;
    output.info.origin.position.y = map_origin_y_;
    output.info.origin.orientation.w = 1.0;
    output.data.resize(static_cast<std::size_t>(width) * static_cast<std::size_t>(height));
    for (int image_row = 0; image_row < height; ++image_row) {
      for (int column = 0; column < width; ++column) {
        if (!read_token(stream, token) || token.find_first_not_of("0123456789") != std::string::npos) {
          RCLCPP_ERROR(get_logger(), "地图文件像素数据不完整或非法：%s", map_file_.c_str());
          return;
        }
        // PGM 首行对应地图最高 y，因此写入 OccupancyGrid 时翻转纵轴。
        const int map_row = height - 1 - image_row;
        output.data[static_cast<std::size_t>(map_row) * width + column] = occupancy_value(std::stoi(token));
      }
    }
    output.header.stamp = now();
    publisher_->publish(output);
    published_ = true;
  }

  std::string map_file_;
  double map_resolution_{0.05};
  double map_origin_x_{-10.0};
  double map_origin_y_{-10.0};
  double occupied_thresh_{0.65};
  double free_thresh_{0.196};
  int negate_{0};
  bool published_{false};
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace single_vehicle_localization

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<single_vehicle_localization::KnownMapPublisher>());
  rclcpp::shutdown();
  return 0;
}
