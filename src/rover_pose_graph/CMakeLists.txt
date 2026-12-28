cmake_minimum_required(VERSION 3.16)
project(rover_pose_graph)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)  # GTSAM is an order of magnitude slower without it
endif()
add_compile_options(-Wall -Wextra)

find_package(ament_cmake REQUIRED)
find_package(GTSAM REQUIRED)
set(DEPS rclcpp nav_msgs geometry_msgs sensor_msgs std_msgs visualization_msgs tf2_ros)
foreach(d ${DEPS})
  find_package(${d} REQUIRED)
endforeach()

add_library(pose_graph_core STATIC src/pose_graph.cpp)
target_include_directories(pose_graph_core PUBLIC include)
target_link_libraries(pose_graph_core PUBLIC gtsam)

add_executable(pose_graph_node src/pose_graph_node.cpp)
target_link_libraries(pose_graph_node pose_graph_core)
ament_target_dependencies(pose_graph_node ${DEPS})

install(TARGETS pose_graph_node DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/sim_rover.py DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_pose_graph test/test_pose_graph.cpp)
  target_link_libraries(test_pose_graph pose_graph_core)
endif()

ament_package()
