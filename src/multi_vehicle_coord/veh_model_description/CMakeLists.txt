cmake_minimum_required(VERSION 3.8)
project(veh_model_description)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)

add_executable(ackermann_cmd_adapter src/ackermann_cmd_adapter.cpp)
target_include_directories(ackermann_cmd_adapter PRIVATE include)
ament_target_dependencies(ackermann_cmd_adapter rclcpp geometry_msgs)
install(TARGETS ackermann_cmd_adapter DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(ackermann_math_test test/test_ackermann_math.cpp)
  target_include_directories(ackermann_math_test PRIVATE include)
  find_package(ament_lint_auto REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)
  find_package(launch_testing_ament_cmake REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  foreach(stage rest straight turn stop)
    add_launch_test(
      test/test_ackermann_runtime.py
      TARGET ackermann_${stage}
      TIMEOUT 120)
    set_tests_properties(
      ackermann_${stage} PROPERTIES ENVIRONMENT "ACKERMANN_STAGE=${stage}")
  endforeach()
  add_launch_test(
    test/test_sensor_runtime.py
    TARGET sensor_runtime
    TIMEOUT 120)
  ament_lint_auto_find_test_dependencies()
  ament_add_pytest_test(model_configuration test/test_model_configuration.py)
endif()

install(DIRECTORY launch urdf world
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS scripts/xacro_no_xmldecl.sh
  DESTINATION share/${PROJECT_NAME}
)

ament_package()



