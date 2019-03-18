cmake_minimum_required(VERSION 3.5)

project(kobuki_ros)

# Default to C++14
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(kobuki_driver REQUIRED)
find_package(kobuki_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(tf2 REQUIRED)

include_directories(include)

add_executable(kobuki_ros src/kobuki_ros.cpp src/odometry.cpp src/slot_callbacks.cpp src/subscriber_callbacks.cpp)
ament_target_dependencies(kobuki_ros
  "rclcpp"
  "kobuki_driver"
  "kobuki_msgs"
  "std_msgs"
  "geometry_msgs"
  "nav_msgs"
  "tf2_ros"
  "sensor_msgs"
  "builtin_interfaces"
  "tf2"
  )
# Note that this setting must come after the call to
# ament_target_dependencies() to avoid including a ROS1 tf2 installation that
# might be on the system.
target_include_directories(kobuki_ros PRIVATE ${kobuki_driver_INCLUDE_DIRS})

target_link_libraries(
  kobuki_ros
    ${rclcpp_LIBRARIES}
    ${rmw_implementation_LIBRARIES}
    ${kobuki_driver_LIBRARIES}
    ${kobuki_msgs_LIBRARIES}
    ${std_msgs_LIBRARIES}
    ${geometry_msgs_LIBRARIES}
    ${nav_msgs_LIBRARIES}
    ${tf2_ros_LIBRARIES}
    ${sensor_msgs_LIBRARIES}
    ${builtin_interfaces_LIBRARIES}
    ${tf2_LIBRARIES}
    ecl_geometry::ecl_geometry
    ecl_threads::ecl_threads
    ecl_devices::ecl_devices
    ecl_mobile_robot::ecl_mobile_robot
)


install(TARGETS
  kobuki_ros
  DESTINATION lib/${PROJECT_NAME})

ament_package()
