cmake_minimum_required(VERSION 3.8)
project(pure_pursuit_controller)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(veh_model_description REQUIRED)
include_directories(${veh_model_description_INCLUDE_DIRS})
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

add_executable(pure_pursuit_node src/pure_pursuit_node.cpp)
target_include_directories(pure_pursuit_node PRIVATE include)
ament_target_dependencies(
  pure_pursuit_node
  std_msgs
  geometry_msgs
  nav_msgs
  rclcpp
  tf2_geometry_msgs
  tf2_ros)

install(TARGETS pure_pursuit_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY launch rviz DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/demo_path_publisher.py DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(launch_testing_ament_cmake REQUIRED)
  ament_add_gtest(pure_pursuit_core_test test/test_pure_pursuit_core.cpp)
  target_include_directories(pure_pursuit_core_test PRIVATE include)
  add_launch_test(test/test_pure_pursuit_runtime.py TIMEOUT 120)
endif()

ament_package()
