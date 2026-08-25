cmake_minimum_required(VERSION 3.8)
project(inmoov_cognition)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

find_package(rclcpp REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(inmoov_msgs REQUIRED)

add_executable(action_sequence_node src/action_sequence_node.cpp)
ament_target_dependencies(action_sequence_node rclcpp moveit_ros_planning_interface inmoov_msgs)

install(TARGETS action_sequence_node
  DESTINATION lib/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/action_sequence_node.py
  scripts/inmoov_api.py
  scripts/example_llm_control.py
  scripts/inmoov_llm_client.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
