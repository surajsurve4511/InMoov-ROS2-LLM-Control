cmake_minimum_required(VERSION 3.8)
project(universal_robot_calibrator)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(urdf REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(moveit_core REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)

add_executable(calibrator_backend src/calibrator_backend.cpp)
target_include_directories(calibrator_backend PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_compile_features(calibrator_backend PUBLIC c_std_99 cxx_std_17)  # Require C++17

ament_target_dependencies(
  calibrator_backend
  "rclcpp"
  "urdf"
  "sensor_msgs"
)

add_executable(auto_calibrator src/auto_calibrator.cpp)
target_compile_features(auto_calibrator PUBLIC c_std_99 cxx_std_17)
ament_target_dependencies(
  auto_calibrator
  "rclcpp"
  "moveit_core"
  "moveit_ros_planning_interface"
)

install(TARGETS calibrator_backend auto_calibrator
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY include/
  DESTINATION include)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
