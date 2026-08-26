cmake_minimum_required(VERSION 3.8)
project(vehicle_state)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(can_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(vehicle_state_msgs REQUIRED)
set(dependent_packages rclcpp std_msgs vehicle_state_msgs can_msgs)

# Node implementations, without main(), so tests can link against them
include_directories("include/vehicle_state")
add_library(can_parser_lib STATIC
  src/can_parser.cc
  src/can_spoofer.cc
  src/scenarios.cc
)
ament_target_dependencies(can_parser_lib ${dependent_packages})

# Add all dependencies to the exec
add_executable(vehicle_state_node src/vehicle_state.cc)
ament_target_dependencies(vehicle_state_node ${dependent_packages})
target_link_libraries(vehicle_state_node can_parser_lib)

add_executable(can_spoofer_node src/can_spoofer_node.cc)
ament_target_dependencies(can_spoofer_node ${dependent_packages})
target_link_libraries(can_spoofer_node can_parser_lib)

# Install exec
install(TARGETS vehicle_state_node can_spoofer_node DESTINATION lib/${PROJECT_NAME})

# Install launch files
install(DIRECTORY
  launch
  DESTINATION share/${PROJECT_NAME}/
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)
  # Own DDS domain, so anything else publishing /from_can_bus on this machine
  # cannot reach the test.
  ament_add_gtest(test_can_decode test/test_can_decode.cc
    SKIP_LINKING_MAIN_LIBRARIES
    ENV ROS_DOMAIN_ID=97 ROS_LOCALHOST_ONLY=1
  )
  ament_target_dependencies(test_can_decode ${dependent_packages})
  target_link_libraries(test_can_decode can_parser_lib)
endif()

ament_package()

