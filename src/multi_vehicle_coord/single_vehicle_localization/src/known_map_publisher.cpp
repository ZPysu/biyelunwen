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
      return;
    }
    const int width = std::stoi(width_text);
    const int height = std::stoi(height_text);
    const int maximum = std::stoi(maximum_text);
    if (width <= 0 || height <= 0 || maximum <= 0) {return;}

    nav_msgs::msg::OccupancyGrid output;
    output.header.frame_id = "map";
    output.info.resolution = 0.05;
    output.info.width = static_cast<std::uint32_t>(width);
    output.info.height = static_cast<std::uint32_t>(height);
    output.info.origin.position.x = -10.0;
    output.info.origin.position.y = -10.0;
    output.info.origin.orientation.w = 1.0;
    output.data.resize(static_cast<std::size_t>(width * height));
    for (int image_row = 0; image_row < height; ++image_row) {
      for (int column = 0; column < width; ++column) {
        if (!read_token(stream, token)) {return;}
        const int value = std::stoi(token);
        // PGM 首行对应地图最高 y，因此写入 OccupancyGrid 时翻转纵轴。
        const int map_row = height - 1 - image_row;
        output.data[static_cast<std::size_t>(map_row * width + column)] =
          value < 64 ? 100 : (value > 220 ? 0 : -1);
      }
    }
    output.header.stamp = now();
    publisher_->publish(output);
    published_ = true;
  }

  std::string map_file_;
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
