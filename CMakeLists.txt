cmake_minimum_required(VERSION 3.8)
project(color_point_cloud)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(OpenCV REQUIRED)
find_package(Eigen3 REQUIRED)

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(yaml-cpp REQUIRED)

include_directories(include
    ${OpenCV_INCLUDE_DIRS}
    ${EIGEN3_INCLUDE_DIRS}
)

add_executable(color_point_cloud
        src/color_point_cloud_node.cpp
        src/ColorPointCloud.cpp)

ament_target_dependencies(color_point_cloud
        ament_index_cpp
        rclcpp
        sensor_msgs
        geometry_msgs
        cv_bridge
        tf2_ros
        tf2_eigen
)

target_link_libraries(color_point_cloud
        ${OpenCV_LIBRARIES}
        ${EIGEN3_LIBRARIES}
)

add_executable(camera_info_override_node
        src/camera_info_override_node.cpp)

ament_target_dependencies(camera_info_override_node
        ament_index_cpp
        rclcpp
        sensor_msgs
)

target_link_libraries(camera_info_override_node
        yaml-cpp
)

install(DIRECTORY
        launch
        config
        DESTINATION share/${PROJECT_NAME}/
)

install(TARGETS
        color_point_cloud
        camera_info_override_node
        DESTINATION lib/${PROJECT_NAME})

ament_package()
