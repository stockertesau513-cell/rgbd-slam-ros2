cmake_minimum_required(VERSION 3.16)

project(rgbd_replay)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(OpenCV REQUIRED)

add_executable(rgbd_replay_node
    src/rgbd_replay_node.cpp
)

ament_target_dependencies(rgbd_replay_node
    rclcpp
    sensor_msgs
    std_msgs
    cv_bridge
)

target_include_directories(rgbd_replay_node PRIVATE
    ${OpenCV_INCLUDE_DIRS}
)

target_link_libraries(rgbd_replay_node
    ${OpenCV_LIBS}
)

install(TARGETS rgbd_replay_node
    DESTINATION lib/${PROJECT_NAME}
)

add_executable(rgbd_monitor src/rgbd_monitor.cpp)

ament_target_dependencies(rgbd_monitor rclcpp sensor_msgs)

install(TARGETS rgbd_monitor DESTINATION lib/${PROJECT_NAME})

ament_package()
