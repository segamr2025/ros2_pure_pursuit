cmake_minimum_required(VERSION 3.5)
project(turtlebot3_pure_pursuit)

# Default to C99
if(NOT CMAKE_C_STANDARD)
  set(CMAKE_C_STANDARD 99)
endif()

# Default to C++14
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(nav_msgs REQUIRED)  # Ensure this line is present
find_package(geometry_msgs REQUIRED)
find_package(tf2_msgs REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

include_directories(
  include
  ${ament_INCLUDE_DIRS}
  )
include_directories(${EIGEN3_INCLUDE_DIR})

# Add your executable
add_executable(record_path src/record_path.cpp)

add_executable(pure_pursuit src/pure_pursuit.cpp src/path.cpp)


# Link libraries to the executable
target_link_libraries(record_path
  rclcpp::rclcpp
  tf2_ros::tf2_ros
)

ament_target_dependencies(record_path rclcpp std_msgs tf2_ros nav_msgs)

# Link libraries to the executable
target_link_libraries(pure_pursuit
  rclcpp::rclcpp
  tf2_ros::tf2_ros
  tf2::tf2
  tf2_geometry_msgs::tf2_geometry_msgs
)

ament_target_dependencies(pure_pursuit 
  rclcpp 
  std_msgs 
  tf2_ros 
  nav_msgs 
  sensor_msgs
  rclcpp
  geometry_msgs
  tf2
  tf2_geometry_msgs
)

# Install the executable
install(TARGETS
  record_path
  pure_pursuit
  DESTINATION lib/${PROJECT_NAME}
)

# Testing dependencies
if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

# Install launch files.
install(DIRECTORY
  launch
  DESTINATION share/${PROJECT_NAME}/
)

ament_package()
