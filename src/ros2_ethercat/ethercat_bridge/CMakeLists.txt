
cmake_minimum_required(VERSION 3.8)
project(ethercat_bridge)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(moveit_msgs REQUIRED)

find_path(SOEM_INCLUDE_DIR
    NAMES soem/soem.h
    PATHS /usr/local/include /usr/include
    REQUIRED
)

find_library(SOEM_LIBRARY
    NAMES soem
    PATHS /usr/local/lib /usr/lib
    REQUIRED
)

add_executable(ethercat_bridge_node
    src/ethercat_bridge_node.cpp
)

target_include_directories(ethercat_bridge_node PUBLIC
    include
    ${SOEM_INCLUDE_DIR}
)

ament_target_dependencies(ethercat_bridge_node
    rclcpp
    moveit_msgs
)

target_link_libraries(ethercat_bridge_node
    ${SOEM_LIBRARY}
)

install(TARGETS
    ethercat_bridge_node
    DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
    DESTINATION include
)

ament_package()
