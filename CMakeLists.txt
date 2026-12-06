cmake_minimum_required(VERSION 3.8)
project(norlab_icp_mapper_ros)

set(CMAKE_BUILD_TYPE "Release")

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(libpointmatcher REQUIRED)
find_package(norlab_icp_mapper REQUIRED)
find_package(GTSAM REQUIRED)
find_package(TBB REQUIRED)

include_directories(
    ${norlab_icp_mapper_INCLUDE_DIRS}
)

add_executable(mapper_node src/mapper_node.cpp src/NodeParameters.cpp)

ament_target_dependencies(mapper_node
    rclcpp
    std_msgs
    sensor_msgs
    geometry_msgs
    nav_msgs
)
target_link_libraries(mapper_node
    ${norlab_icp_mapper_LIBRARIES}
    gtsam
    TBB::tbb
)

install(TARGETS mapper_node
    DESTINATION lib/${PROJECT_NAME}
)

ament_package()
