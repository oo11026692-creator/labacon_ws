cmake_minimum_required(VERSION 3.10)
project(cone_perception_cpp)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(yolo_msg REQUIRED)
find_package(vision_msgs REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(PCL REQUIRED COMPONENTS common search segmentation)
find_package(pcl_conversions REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc)

include_directories(
  include
  ${EIGEN3_INCLUDE_DIR}
  ${PCL_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS}
)

link_directories(${PCL_LIBRARY_DIRS})
add_definitions(${PCL_DEFINITIONS})

add_executable(lidar_cone_cluster_node_cpp src/lidar_cone_cluster_node.cpp)
ament_target_dependencies(lidar_cone_cluster_node_cpp
  rclcpp sensor_msgs geometry_msgs visualization_msgs tf2 tf2_ros tf2_geometry_msgs
  Eigen3 PCL pcl_conversions
)

target_link_libraries(lidar_cone_cluster_node_cpp
  ${PCL_LIBRARIES}
  yaml-cpp
)

add_executable(cone_fusion_cpp_node src/cone_fusion_node.cpp)
ament_target_dependencies(cone_fusion_cpp_node
  rclcpp sensor_msgs geometry_msgs visualization_msgs tf2 tf2_ros tf2_geometry_msgs yolo_msg vision_msgs
  Eigen3 cv_bridge
)

target_link_libraries(cone_fusion_cpp_node
  yaml-cpp
  ${OpenCV_LIBRARIES}
)

install(TARGETS
  lidar_cone_cluster_node_cpp
  cone_fusion_cpp_node
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
