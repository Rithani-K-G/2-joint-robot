
cmake_minimum_required(VERSION 3.8)
project(ethercat_bridge)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(moveit_msgs REQUIRED)

add_executable(ethercat_bridge_node
    src/ethercat_bridge_node.cpp
)

target_include_directories(ethercat_bridge_node PUBLIC
    include
)

ament_target_dependencies(ethercat_bridge_node
    rclcpp
    std_msgs
)

ament_target_dependencies(ethercat_bridge_node
    rclcpp
    std_msgs
    moveit_msgs
)

install(TARGETS
    ethercat_bridge_node
    DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
    DESTINATION include
)

ament_package()
