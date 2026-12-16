cmake_minimum_required(VERSION 3.16)

project(RGBD_SLAM)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

add_executable(associate associate.cpp)

find_package(OpenCV REQUIRED)

add_executable(generate_pointcloud generate_pointcloud.cpp)

target_include_directories(generate_pointcloud PRIVATE
    ${OpenCV_INCLUDE_DIRS}
)

target_link_libraries(generate_pointcloud
    ${OpenCV_LIBS}
)
